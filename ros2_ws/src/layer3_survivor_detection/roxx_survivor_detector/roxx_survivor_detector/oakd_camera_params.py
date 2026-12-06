"""OAK-D Lite camera parameters and the K matrix the detector must use.

Having one place that knows the intrinsics matters because three separate consumers
depend on exactly the same numbers:

  * depth_projection.py      -> deproject a bounding box into the map frame
  * human_xy_localizer.cpp   -> the same maths in C++ for the GTSAM landmark path
  * tools/bag_scripts/eval_human_xy_error.py -> score the reconstruction offline

If the detector and the post-flight evaluator disagree about fx by even 2 %, every
survivor tag is biased by 2 % of its range -- 6 cm at 3 m, which is invisible on
the map and decisive on a 1 m grid near a cell boundary.

The values below are the OAK-D Lite factory calibration for the RGB stream, read back
from the device at start-up and then frozen for the mission.  `extract_oakd_calib.py`
in hardware/calibration/oakd_intrinsics writes the same numbers to
``oakd_intrinsics.yaml`` so the bench and the airframe cannot drift apart.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence

__all__ = ["OakdLiteParams", "DEFAULT_PARAMS", "params_from_camera_info", "params_from_rows"]


@dataclass(frozen=True)
class OakdLiteParams:
    """Pinhole intrinsics plus the stereo baseline."""

    fx: float = 440.0
    fy: float = 440.0
    cx: float = 320.0
    cy: float = 240.0
    width: int = 640
    height: int = 480
    # Stereo baseline of the OAK-D Lite, metres. Drives depth error at range:
    #   sigma_Z ~= Z^2 * sigma_d / (f * B)
    # With f = 440 px, B = 0.075 m, sigma_d = 0.25 px:
    #   sigma_Z(1 m) = 0.76 cm, sigma_Z(3 m) = 6.8 cm, sigma_Z(5 m) = 19 cm
    # That last number is why max_range_m in the projector is 5 m: beyond it the
    # depth error exceeds a tenth of a 1 m cell.
    baseline_m: float = 0.075
    disparity_sigma_px: float = 0.25
    distortion_model: str = "none"     # OAK-D Lite RGB is rectified in-sensor

    # -------------------------------------------------------------- helpers
    def k_matrix(self) -> list:
        """Row-major 3x3 K, ready for cv2 / numpy / a CameraInfo message."""
        return [self.fx, 0.0, self.cx,
                0.0, self.fy, self.cy,
                0.0, 0.0, 1.0]

    def depth_sigma(self, z_m: float) -> float:
        """1-sigma stereo depth error at range ``z_m``, metres."""
        return (z_m * z_m * self.disparity_sigma_px) / (self.fx * self.baseline_m)

    def scaled(self, width: int, height: int) -> "OakdLiteParams":
        """The same camera at a different stream resolution."""
        sx = width / self.width
        sy = height / self.height
        return OakdLiteParams(
            fx=self.fx * sx, fy=self.fy * sy,
            cx=self.cx * sx, cy=self.cy * sy,
            width=width, height=height,
            baseline_m=self.baseline_m,
            disparity_sigma_px=self.disparity_sigma_px,
        )

    def to_intrinsics(self):
        """Adapt to roxx_core.survivor.CameraIntrinsics (the tested implementation)."""
        from roxx_core.survivor import CameraIntrinsics
        return CameraIntrinsics(
            fx=self.fx, fy=self.fy, cx=self.cx, cy=self.cy,
            width=self.width, height=self.height,
        )


DEFAULT_PARAMS = OakdLiteParams()


def params_from_camera_info(msg) -> OakdLiteParams:
    """Build from a sensor_msgs/CameraInfo.  Trusts the device over the constants."""
    k = list(msg.k)
    return OakdLiteParams(
        fx=float(k[0]), fy=float(k[4]),
        cx=float(k[2]), cy=float(k[5]),
        width=int(msg.width), height=int(msg.height),
        baseline_m=float(msg.p[3]) if hasattr(msg, "p") and len(msg.p) >= 4 else 0.075,
    )


def params_from_rows(rows: Sequence[Sequence[float]], **kwargs) -> OakdLiteParams:
    """Build from a nested [[fx,0,cx],[0,fy,cy],[0,0,1]] list (the YAML form)."""
    return OakdLiteParams(
        fx=float(rows[0][0]), fy=float(rows[1][1]),
        cx=float(rows[0][2]), cy=float(rows[1][2]),
        **kwargs,
    )
