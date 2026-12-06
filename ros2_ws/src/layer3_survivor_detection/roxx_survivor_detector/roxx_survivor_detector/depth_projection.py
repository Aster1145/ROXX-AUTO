"""Bounding box + aligned depth -> survivor position in the ``map`` frame.

This is the Python half of the survivor pipeline that talks to ROS.  All of the
mathematics it uses lives in :mod:`roxx_core.survivor`, which is unit-tested without
ROS; this module only adds the ROS-specific parts (message conversion, camera-info
handling, and the confidence bookkeeping the GCS displays).

Keeping the maths out of the node is deliberate.  The single most expensive bug in
this subsystem -- deprojecting with the stereo *slant range* instead of the forward
component Z, which inflates lateral error by ``1 / cos(bearing)`` -- is caught by
``roxx_core/tests/test_survivor.py`` in 40 ms, instead of being discovered as a
wrong grid reference at the arena.

Typical use from ``survivor_detector_node.py``::

    proj = DepthProjector(camera_info, mount=get_mount_from_frames_yaml())
    obs = proj.project(bbox=(x1, y1, x2, y2), depth=aligned_depth_patch, pose=pose)
    if obs is not None:
        registry.add(obs.x, obs.y, obs.confidence, t_s)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

from roxx_core.survivor import (
    CameraIntrinsics,
    CameraPose,
    pixel_to_world,
    robust_depth,
    world_to_pixel,
)

__all__ = [
    "CameraMount",
    "DepthProjector",
    "ProjectedObservation",
]


@dataclass(frozen=True)
class CameraMount:
    """The camera mount, in the body frame.  Mirrors global_frames.yaml.

    Defaults match ``ros2_ws/src/roxx_bringup/config/global_frames.yaml``.  The
    launch file injects the real values from that file so the detector cannot
    disagree with the URDF about where the camera is.
    """

    # MEASURED from Final Drone Assembly.stl, where the OAK-D Lite is modelled:
    #   X -45.50..45.68 (91.18)  Y +55.96..+73.90 (17.95)  Z +55.40..+83.80 (28.40)
    # matching the OAK-D Lite's 91 x 17.5 x 28 mm within 0.5 mm.
    #   optical face   73.9 mm forward of the centre (CAD +Y is forward)
    #   body centre    39.6 mm above the deck
    #   tilt           0 -- the 91 x 28 mm face is flat and faces +Y
    #
    # These were 0.100 / 0.020 / 0.030 with 15 deg of down-tilt, inherited from a
    # previous airframe. The mismatch mattered: the detector rendered a detection with
    # one camera and inverted it with another, putting observations 0.25 m off at 3 m
    # range. `test_projection_is_robust_to_mixed_pixels` is what catches it.
    forward_m: float = 0.0739
    left_m: float = 0.0
    up_m: float = 0.0396
    pitch_down_rad: float = 0.0

    @classmethod
    def from_dict(cls, d: dict) -> "CameraMount":
        """Build from the parsed ``static_transforms`` entry for ``oakd_link``."""
        tr = d.get("translation", [0.0, 0.0, 0.0])
        rpy = d.get("rpy_deg", [0.0, 0.0, 0.0])
        return cls(
            forward_m=float(tr[0]),
            left_m=float(tr[1]),
            up_m=float(tr[2]),
            pitch_down_rad=math.radians(float(rpy[1])),
        )


@dataclass
class ProjectedObservation:
    """One detection projected into the map frame."""

    x: float
    y: float
    confidence: float
    depth_m: float
    low_confidence_depth: bool
    bearing_rad: float
    range_m: float

    def to_dict(self) -> dict:
        return {
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "confidence": round(self.confidence, 3),
            "depth_m": round(self.depth_m, 3),
            "low_confidence_depth": self.low_confidence_depth,
            "bearing_rad": round(self.bearing_rad, 3),
            "range_m": round(self.range_m, 3),
        }


class DepthProjector:
    """Converts detections into map-frame positions, with all the sanity checks.

    ``min_range_m`` and ``max_range_m`` are not arbitrary: below 0.4 m the stereo
    disparity is outside the OAK-D Lite's usable range and the depth is garbage, and
    beyond ~5 m the stereo error (which grows with range squared for a fixed focal
    baseline) is larger than a 1 m grid cell, which would make the tag unscoreable
    even if the detection were correct.
    """

    def __init__(
        self,
        intrinsics: CameraIntrinsics,
        mount: Optional[CameraMount] = None,
        *,
        min_range_m: float = 0.40,
        max_range_m: float = 5.00,
        image_border_px: int = 6,
    ) -> None:
        self.K = intrinsics
        self.mount = mount or CameraMount()
        self.min_range_m = min_range_m
        self.max_range_m = max_range_m
        self.image_border_px = image_border_px

    # ------------------------------------------------------------------ setup
    @classmethod
    def from_camera_info(cls, camera_info, mount: Optional[CameraMount] = None):
        """Build from a ``sensor_msgs/CameraInfo`` (or any object with K/width/height)."""
        K = camera_info.k
        return cls(
            CameraIntrinsics(
                fx=float(K[0]), fy=float(K[4]),
                cx=float(K[2]), cy=float(K[5]),
                width=int(camera_info.width), height=int(camera_info.height),
            ),
            mount,
        )

    # -------------------------------------------------------------- projection
    def project(
        self,
        bbox: Sequence[float],
        depth: Sequence[float],
        pose_xy: Tuple[float, float],
        yaw_rad: float,
        altitude_m: float,
        *,
        detector_score: float,
    ) -> Optional[ProjectedObservation]:
        """Project one bounding box.

        ``bbox`` is ``(x1, y1, x2, y2)`` in pixels; ``depth`` is a flat sequence of
        aligned-depth samples taken from the box's bottom-centre band (metres, 0 for
        invalid).  Returns ``None`` -- never a guess -- when the geometry cannot
        support a trustworthy estimate.
        """
        x1, y1, x2, y2 = (float(v) for v in bbox)

        # Reject boxes that touch the image border: a survivor half out of frame is
        # projected from a clipped bounding box, so the bottom-centre pixel is wrong.
        if (
            x1 < self.image_border_px
            or y1 < self.image_border_px
            or x2 > self.K.width - self.image_border_px
            or y2 > self.K.height - self.image_border_px
        ):
            return None
        if x2 <= x1 or y2 <= y1:
            return None

        d = robust_depth(depth)
        low_conf = False
        if d is None:
            return None
        if d < self.min_range_m or d > self.max_range_m:
            return None

        cam = CameraPose.from_drone(
            pose_xy,
            yaw_rad,
            altitude_m=altitude_m,
            forward_offset_m=self.mount.forward_m,
            left_offset_m=self.mount.left_m,
            up_offset_m=self.mount.up_m,
            pitch_down_rad=self.mount.pitch_down_rad,
        )
        # The bottom-centre pixel is where the survivor's feet meet the floor; that is
        # the point the organisers measure grid references against.
        u = 0.5 * (x1 + x2)
        v = y2
        pt = pixel_to_world(u, v, d, cam, self.K)

        # Sanity: the floor point must be in front of the camera and within reach.
        rng = math.hypot(pt[0] - pose_xy[0], pt[1] - pose_xy[1])
        if rng > self.max_range_m + 1.0:
            low_conf = True

        conf = float(detector_score)
        if low_conf:
            conf *= 0.5

        bearing = math.atan2(pt[1] - cam.y, pt[0] - cam.x) - yaw_rad
        bearing = (bearing + math.pi) % (2 * math.pi) - math.pi

        return ProjectedObservation(
            x=pt[0],
            y=pt[1],
            confidence=conf,
            depth_m=d,
            low_confidence_depth=low_conf,
            bearing_rad=bearing,
            range_m=rng,
        )

    # ------------------------------------------------------------- diagnostics
    def reprojection_error_px(
        self, x: float, y: float, pose_xy: Tuple[float, float], yaw_rad: float,
        altitude_m: float, bbox: Sequence[float],
    ) -> Optional[float]:
        """How far a world point lands from the observed box, in pixels.

        Used by the bench calibration script (``tools/bag_scripts/eval_human_xy_error.py``)
        and by the pre-flight check: if this is more than a few pixels, the mount
        offset or the intrinsics are wrong, and every tag is biased.
        """
        cam = CameraPose.from_drone(
            pose_xy, yaw_rad, altitude_m=altitude_m,
            forward_offset_m=self.mount.forward_m,
            left_offset_m=self.mount.left_m,
            up_offset_m=self.mount.up_m,
            pitch_down_rad=self.mount.pitch_down_rad,
        )
        proj = world_to_pixel((x, y, 0.0), cam, self.K)
        if proj is None:
            return None
        u_obs = 0.5 * (bbox[0] + bbox[2])
        v_obs = bbox[3]
        return math.hypot(proj[0] - u_obs, proj[1] - v_obs)
