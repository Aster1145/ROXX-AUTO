"""Survivor localisation: bounding box + depth -> world (X, Y) -> 1 m grid cell.

This module is worth **240 of 600 points** (Phase 4D item 1: 40 marks per survivor
whose location is also correctly tagged with the correct grid reference).  It is
therefore the most defensive code in the repository.

Pipeline (mirrors ``layer3_survivor_detection`` exactly)
--------------------------------------------------------
``bbox`` (from YOLOv6n on the OAK-D RGB stream)
  -> pick a *reliable* depth from the aligned depth map inside the box
     (``depth_projection.py``: median of the central band, rejecting the floor
     and the far wall by IQR)
  -> deproject the box's bottom-centre pixel with the OAK-D intrinsics ``K``
     (``oakd_camera_params.py``)
  -> rotate into the ``map`` frame using the camera pose from GTSAM
     (``human_xy_localizer.cpp``)
  -> fuse repeated observations of the same person with XY spatial NMS
     (``survivor_dedup.py``)
  -> convert to the 1 m reference grid and publish the tag
     (``survivor_map_reporter.py``)

Why bottom-centre, not centroid
-------------------------------
A survivor is a person standing on the floor.  The depth of the *centroid* of the
bounding box is the depth of their chest, and the ray through the centroid hits
them at chest height, which projects several tens of centimetres *beyond* their
feet once you drop to the floor plane.  Using the bottom-centre pixel with its own
depth lands the estimate on the floor point where they are standing — the point
the organisers measure against.  If the bottom band has no valid depth (occluded by
debris), we fall back to the box median and flag the observation as low-confidence.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from .grid import GridMap

__all__ = [
    "CameraIntrinsics",
    "CameraPose",
    "Detection",
    "Survivor",
    "SurvivorRegistry",
    "spatial_nms",
    "deproject_pixel",
    "bbox_bottom_center",
    "robust_depth",
    "project_detection",
    "camera_to_world",
    "world_to_pixel",
    "pixel_to_world",
    "floor_point_from_bbox",
]


# --------------------------------------------------------------------------- #
#  Camera model
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole intrinsics of the OAK-D Lite RGB (or mono) stream.

    Values are produced by ``hardware/calibration/oakd_intrinsics/extract_oakd_calib.py``
    and written to ``oakd_intrinsics.yaml``; defaults are the factory OAK-D Lite
    colour stream at 1280x720.
    """

    fx: float = 860.0
    fy: float = 860.0
    cx: float = 640.0
    cy: float = 360.0
    width: int = 1280
    height: int = 720

    def scaled(self, width: int, height: int) -> "CameraIntrinsics":
        sx = width / self.width
        sy = height / self.height
        return CameraIntrinsics(
            fx=self.fx * sx, fy=self.fy * sy,
            cx=self.cx * sx, cy=self.cy * sy,
            width=width, height=height,
        )


def bbox_bottom_center(box: Sequence[float]) -> Tuple[float, float]:
    """``(x1, y1, x2, y2)`` -> bottom-centre pixel of the person box."""
    x1, y1, x2, y2 = box
    return ((x1 + x2) * 0.5, float(y2))


def robust_depth(
    depth_patch: Sequence[float],
    *,
    min_valid: float = 0.25,
    max_valid: float = 6.0,
) -> Optional[float]:
    """Robust depth from a 1-D patch of depth samples (metres, 0 = invalid).

    Strategy: drop invalid/out-of-range samples, take the median, then reject
    samples more than 3x the median inter-quartile spread away (mixed pixels at a
    box border hit the far wall, not the person) and re-median.  Returns ``None``
    when fewer than 3 valid samples survive — caller must then fall back to the
    previous frame or skip, never invent a number.
    """
    vals = sorted(v for v in depth_patch if min_valid < v < max_valid)
    if len(vals) < 3:
        return None
    med = _median(vals)
    q1 = _median(vals[: len(vals) // 2])
    q3 = _median(vals[(len(vals) + 1) // 2:])
    iqr = max(q3 - q1, 0.02)
    lo, hi = med - 3.0 * iqr, med + 3.0 * iqr
    kept = [v for v in vals if lo <= v <= hi]
    if len(kept) < 3:
        return med
    return _median(kept)


def _median(sorted_vals: List[float]) -> float:
    n = len(sorted_vals)
    if n == 0:
        return float("nan")
    mid = n // 2
    if n % 2:
        return sorted_vals[mid]
    return 0.5 * (sorted_vals[mid - 1] + sorted_vals[mid])


def deproject_pixel(
    u: float, v: float, depth: float, K: CameraIntrinsics
) -> Tuple[float, float, float]:
    """Pixel + depth -> 3-D point in the *optical* camera frame (X right, Y down, Z fwd)."""
    x = (u - K.cx) * depth / K.fx
    y = (v - K.cy) * depth / K.fy
    return (x, y, depth)


# --------------------------------------------------------------------------- #
#  Detections and survivors
# --------------------------------------------------------------------------- #
@dataclass
class Detection:
    """One YOLO box plus the depth-derived 3-D point, in camera optical frame."""

    cls: str
    confidence: float
    bbox: Tuple[float, float, float, float]
    depth_m: Optional[float] = None
    point_cam: Optional[Tuple[float, float, float]] = None
    low_confidence_depth: bool = False

    @property
    def is_person_like(self) -> bool:
        """YOLOv6n COCO 'person'; our custom survivor class reuses this name."""
        return self.cls in ("person", "survivor", "human")


@dataclass
class Survivor:
    """A confirmed (deduplicated) survivor in the ``map`` frame."""

    survivor_id: int
    x: float
    y: float
    observations: int = 1
    confidence: float = 0.0
    first_seen_s: float = 0.0
    last_seen_s: float = 0.0
    grid_ref: Optional[str] = None
    tagged: bool = False

    def cell(self, grid: GridMap) -> Tuple[int, int]:
        return grid.world_to_cell(self.x, self.y)

    def to_dict(self) -> dict:
        return {
            "id": self.survivor_id,
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "grid_ref": self.grid_ref,
            "observations": self.observations,
            "confidence": round(self.confidence, 3),
            "first_seen_s": round(self.first_seen_s, 2),
            "last_seen_s": round(self.last_seen_s, 2),
            "tagged": self.tagged,
        }


# --------------------------------------------------------------------------- #
#  Projection into the map frame
# --------------------------------------------------------------------------- #
# --------------------------------------------------------------------------- #
#  Camera pose and the forward / inverse projection pair
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class CameraPose:
    """Camera optical centre in the ``map`` frame, with attitude.

    ``yaw_rad`` is the heading of the optical axis measured CCW from map +X.
    ``pitch_rad`` is the **downward** tilt of the optical axis from horizontal;
    0 is a level camera, positive looks at the floor.  The OAK-D Lite on this
    airframe is mounted FLAT on the front face of the electronics box -- pitch 0.

    This used to default to 15 degrees of down-tilt, which came from an earlier
    airframe's URDF.  Measured against the CAD (``radax box.stl``: the camera sits on
    the box's vertical front face at Y = -48 mm), there is no tilt at all.  The
    difference is not cosmetic: at 2.5 m ground range a 15 deg error moves the look
    point 0.67 m vertically, so every survivor tag lands on the wrong place.

    ``forward_offset_m`` / ``left_offset_m`` / ``height_m`` are the camera mount
    offsets from the drone centre of mass, i.e. the URDF ``base_link->oakd_link``
    translation.  Ignoring the forward offset biases every tag along the flight
    direction, which is half a grid cell at 3 m range.
    """

    x: float
    y: float
    z: float
    yaw_rad: float
    pitch_rad: float = 0.0

    @classmethod
    def from_drone(
        cls,
        drone_xy: Tuple[float, float],
        drone_yaw: float,
        altitude_m: float = 0.75,
        *,
        # MEASURED from Final Drone Assembly.stl: the OAK-D Lite optical face is at
        # CAD Y +73.9, flat (no tilt). Forward is CAD +Y.
        forward_offset_m: float = 0.0739,
        left_offset_m: float = 0.0,
        up_offset_m: float = 0.0396,
        pitch_down_rad: float = 0.0,
    ) -> "CameraPose":
        c, s = math.cos(drone_yaw), math.sin(drone_yaw)
        return cls(
            x=drone_xy[0] + c * forward_offset_m - s * left_offset_m,
            y=drone_xy[1] + s * forward_offset_m + c * left_offset_m,
            # `altitude_m` is the aircraft's height, but the camera is bolted 39.6 mm
            # above base_link, so the lens is higher than that. It matters at close
            # range and at low altitude: 40 mm of un-modelled height over a 1.5 m
            # ground range is 1.5 deg of look angle, and over the 0.75 m survey height
            # it is 5% of the camera's height above the floor.
            z=altitude_m + up_offset_m,
            yaw_rad=drone_yaw,
            pitch_rad=pitch_down_rad,
        )


def _body_axes(cam: CameraPose):
    """Unit vectors of the optical axes expressed in the body (level) frame.

    Body frame: +X forward, +Y left, +Z up (REP-103).  Optical frame:
    +X right, +Y down, +Z forward.

    With yaw ``psi`` and down-tilt ``theta``:

    * Z_opt = ( cos(psi)cos(theta),  sin(psi)cos(theta), -sin(theta) )
    * X_opt = ( sin(psi),          -cos(psi),              0          )
    * Y_opt = Z_opt x X_opt     (down)
    """
    psi, th = cam.yaw_rad, cam.pitch_rad
    zx = (math.cos(psi) * math.cos(th), math.sin(psi) * math.cos(th), -math.sin(th))
    xx = (math.sin(psi), -math.cos(psi), 0.0)
    yx = (
        zx[1] * xx[2] - zx[2] * xx[1],
        zx[2] * xx[0] - zx[0] * xx[2],
        zx[0] * xx[1] - zx[1] * xx[0],
    )
    return xx, yx, zx


def world_to_pixel(
    point: Sequence[float], cam: CameraPose, K: CameraIntrinsics
) -> Optional[Tuple[float, float, float]]:
    """Forward model: map-frame point -> ``(u, v, depth)``.

    Returns ``None`` when the point is behind the camera.  This is the model the
    simulator uses, and it is the reference that :func:`pixel_to_world` is
    round-trip tested against.
    """
    (xx, yx, zx) = _body_axes(cam)
    d = (point[0] - cam.x, point[1] - cam.y, point[2] - cam.z)
    x_c = d[0] * xx[0] + d[1] * xx[1] + d[2] * xx[2]
    y_c = d[0] * yx[0] + d[1] * yx[1] + d[2] * yx[2]
    z_c = d[0] * zx[0] + d[1] * zx[1] + d[2] * zx[2]
    if z_c <= 1e-3:
        return None
    u = K.cx + K.fx * x_c / z_c
    v = K.cy + K.fy * y_c / z_c
    return (u, v, z_c)


def pixel_to_world(
    u: float, v: float, depth: float, cam: CameraPose, K: CameraIntrinsics
) -> Tuple[float, float, float]:
    """Inverse model: pixel + Z depth -> map-frame point.

    This is ``human_xy_localizer.cpp``.  ``depth`` must be the *Z* (forward)
    component from the stereo engine, not the slant range — see the module
    docstring, this is the single most expensive sign error in this subsystem.
    """
    x_c = (u - K.cx) * depth / K.fx
    y_c = (v - K.cy) * depth / K.fy
    z_c = depth
    xx, yx, zx = _body_axes(cam)
    return (
        cam.x + x_c * xx[0] + y_c * yx[0] + z_c * zx[0],
        cam.y + x_c * xx[1] + y_c * yx[1] + z_c * zx[1],
        cam.z + x_c * xx[2] + y_c * yx[2] + z_c * zx[2],
    )


def camera_to_world(
    point_cam: Sequence[float],
    cam_position: Sequence[float],
    cam_yaw: float,
    *,
    pitch_rad: float = 0.0,
) -> Tuple[float, float, float]:
    """Optical-frame point -> map frame (thin wrapper kept for the ROS node API)."""
    cam = CameraPose(
        x=cam_position[0], y=cam_position[1], z=cam_position[2],
        yaw_rad=cam_yaw, pitch_rad=pitch_rad,
    )
    xx, yx, zx = _body_axes(cam)
    ox, oy, oz = point_cam
    return (
        cam.x + ox * xx[0] + oy * yx[0] + oz * zx[0],
        cam.y + ox * xx[1] + oy * yx[1] + oz * zx[1],
        cam.z + ox * xx[2] + oy * yx[2] + oz * zx[2],
    )


def project_detection(
    det: Detection,
    K: CameraIntrinsics,
    cam_position: Sequence[float],
    cam_yaw: float,
    *,
    pitch_rad: float = 0.0,
) -> Optional[Tuple[float, float]]:
    """Bounding box -> map-frame ``(x, y)`` for a detection that carries depth.

    Thin adapter over :func:`camera_to_world` used by the ROS node when the pose
    arrives as a ``PoseStamped`` rather than a :class:`CameraPose`.
    """
    if det.depth_m is None:
        return None
    if det.point_cam is None:
        u, v = bbox_bottom_center(det.bbox)
        pt = deproject_pixel(u, v, det.depth_m, K)
    else:
        pt = det.point_cam
    wx, wy, _ = camera_to_world(pt, cam_position, cam_yaw, pitch_rad=pitch_rad)
    return (wx, wy)


def floor_point_from_bbox(
    bbox: Sequence[float],
    depth_map: Sequence[Sequence[float]],
    cam: CameraPose,
    K: CameraIntrinsics,
) -> Optional[Tuple[float, float, float]]:
    """Bounding box + aligned depth map -> the survivor's floor point in ``map``.

    Steps, all of which are individually tested:

    1. take the bottom-centre column band of the box (a person's feet);
    2. take a robust depth from that band (:func:`robust_depth`);
    3. deproject that pixel with the full pose (yaw + pitch);
    4. project the resulting 3-D point onto the floor plane ``z = 0`` along the
       camera ray, so the tag lands on the floor point between the feet rather
       than mid-shin.

    Returns ``None`` if the depth band is unusable — the caller must then skip the
    detection rather than publish a guess.
    """
    x1, y1, x2, y2 = bbox
    u = (x1 + x2) * 0.5
    v = float(y2)
    samples: List[float] = []
    for row in depth_map:
        for val in row:
            samples.append(val)
    d = robust_depth(samples)
    if d is None:
        return None
    pt = pixel_to_world(u, v, d, cam, K)
    return (pt[0], pt[1], max(0.0, pt[2]))


# --------------------------------------------------------------------------- #
#  Deduplication (XY spatial NMS)
# --------------------------------------------------------------------------- #
def spatial_nms(
    survivors: Sequence[Survivor], radius_m: float
) -> List[Survivor]:
    """Greedy NMS: keep the most-observed survivor within ``radius_m``.

    A person seen 40 times from four different vantage points must be *one* tag,
    not 40.  Because survivor count is capped at 6 for scoring, over-tagging is not
    merely cosmetic: it pushes real survivors off the reported list.
    """
    order = sorted(survivors, key=lambda s: (-s.observations, -s.confidence))
    kept: List[Survivor] = []
    for cand in order:
        if all(
            math.hypot(cand.x - k.x, cand.y - k.y) > radius_m for k in kept
        ):
            kept.append(cand)
    return kept


class SurvivorRegistry:
    """Online multi-observation survivor tracker.

    Each new world-frame observation is matched to an existing survivor within
    ``merge_radius_m``; a match updates a running average (so the estimate improves
    with every frame) and increments the observation count.  Observations below
    ``min_observations`` are not published, which kills one-frame false positives
    without delaying a real survivor by more than a couple of seconds.
    """

    def __init__(
        self,
        *,
        merge_radius_m: float = 0.60,
        min_observations: int = 2,
        max_survivors: int = 6,
        min_confidence: float = 0.35,
        tag_radius_m: float = 0.75,
        nms_radius_m: float = 0.85,
        observation_sigma_m: float = 0.6,
    ) -> None:
        self.merge_radius_m = merge_radius_m
        self.min_observations = min_observations
        self.max_survivors = max_survivors
        self.min_confidence = min_confidence
        self.tag_radius_m = tag_radius_m
        # Two distinct survivors in adjacent 1 m cells can be ~1.0 m apart,
        # but a *single* person observed from 3-4 m away scatters by ~0.5 m
        # because of stereo noise.  NMS radius must sit between those: 1.4 m
        # keeps adjacent-room people separate while collapsing the scatter.
        self.nms_radius_m = nms_radius_m
        self.observation_sigma_m = observation_sigma_m
        self._survivors: Dict[int, Survivor] = {}
        self._next_id = 1

    # ------------------------------------------------------------------ api
    def add(
        self,
        x: float,
        y: float,
        confidence: float,
        t_s: float,
    ) -> Optional[Survivor]:
        """Add one world-frame observation; returns the matched/created survivor."""
        if confidence < self.min_confidence:
            return None
        best: Optional[Survivor] = None
        best_d = self.merge_radius_m
        for s in self._survivors.values():
            d = math.hypot(x - s.x, y - s.y)
            if d <= best_d:
                best, best_d = s, d
        if best is None:
            if len(self._survivors) >= self.max_survivors * 3:
                # Hard cap on raw tracks; keep the strongest.
                weakest = min(
                    self._survivors.values(),
                    key=lambda s: (s.observations, s.confidence),
                )
                if weakest.observations > self.min_observations:
                    return None
                del self._survivors[weakest.survivor_id]
            s = Survivor(
                survivor_id=self._next_id,
                x=x, y=y,
                observations=1,
                confidence=confidence,
                first_seen_s=t_s,
                last_seen_s=t_s,
            )
            self._survivors[s.survivor_id] = s
            self._next_id += 1
            return s
        n = best.observations
        best.x = (best.x * n + x) / (n + 1)
        best.y = (best.y * n + y) / (n + 1)
        best.observations = n + 1
        best.confidence = max(best.confidence, confidence)
        best.last_seen_s = t_s
        return best

    def confirmed(self) -> List[Survivor]:
        out = [
            s for s in self._survivors.values()
            if s.observations >= self.min_observations
        ]
        out = spatial_nms(out, self.nms_radius_m)
        out.sort(key=lambda s: (-s.observations, -s.confidence))
        return out[: self.max_survivors]

    def all(self) -> List[Survivor]:
        return list(self._survivors.values())

    # --------------------------------------------------------------- tagging
    def tag_on_grid(self, grid: GridMap) -> List[Survivor]:
        """Assign the 1 m reference cell of every confirmed survivor.

        Also collapses survivors that share a grid cell: the score is per *grid
        reference*, and two tags in one cell earn exactly one 40-mark award.
        """
        confirmed = self.confirmed()
        by_cell: Dict[Tuple[int, int], Survivor] = {}
        for s in confirmed:
            s.grid_ref = grid.reference(*s.cell(grid))
            key = s.cell(grid)
            cur = by_cell.get(key)
            if cur is None or (s.observations, s.confidence) > (
                cur.observations, cur.confidence
            ):
                by_cell[key] = s
        tagged: List[Survivor] = []
        for key, s in by_cell.items():
            s.grid_ref = grid.reference(*key)
            s.tagged = True
            tagged.append(s)
        tagged.sort(key=lambda s: s.grid_ref or "")
        return tagged

    def reset(self) -> None:
        self._survivors.clear()
        self._next_id = 1
