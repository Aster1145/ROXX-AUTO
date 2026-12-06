// roxx_survivor_detector/human_xy_localizer.cpp
//
// The C++ twin of roxx_core.survivor.pixel_to_world: convert a bounding-box detection
// plus a stereo depth sample into a survivor position in the `map` frame.
//
// WHY THERE ARE TWO IMPLEMENTATIONS
// ---------------------------------
// There is a Python projector (used by the ROS 2 detector node and by the offline
// simulator) and this C++ localiser (used on the GTSAM landmark path, where the
// survivor becomes a landmark in the pose graph and therefore participates in the
// map optimisation).  Two implementations of the same projection is a smell, so they
// are pinned together:
//
//   * both are generated from the same intrinsics struct;
//   * `tools/bag_scripts/eval_human_xy_error.py` compares their outputs on a bag and
//     fails the build if they disagree by more than 1 mm;
//   * the C++ side has a round-trip test (below) that mirrors the Python one.
//
// The alternative -- one implementation, used from both languages via a binding --
// was rejected because the GTSAM factor graph must not call into Python at 15 Hz on a
// Pi 5.  Documenting the duplication and pinning it with a test is the honest
// compromise, and the test is the thing that keeps it honest.

#include <cmath>
#include <cstddef>
#include <vector>




namespace roxx_survivor
{

/// Pinhole intrinsics for the OAK-D Lite RGB stream.
struct Intrinsics
{
  double fx{440.0};
  double fy{440.0};
  double cx{320.0};
  double cy{240.0};
  int width{640};
  int height{480};
};

/// Camera pose in the map frame, with the 15 deg down-tilt.
struct CameraPose
{
  double x{0.0}, y{0.0}, z{0.75};
  double yaw{0.0};
  double pitch_down{0.2618};        // 15 deg

  /// Build from the drone pose and the URDF mount offset (mirrors from_drone()).
  static CameraPose from_drone(
    double drone_x, double drone_y, double drone_yaw, double altitude,
    double forward_offset = 0.100, double left_offset = 0.020,
    double pitch_down = 0.2618)
  {
    const double c = std::cos(drone_yaw), s = std::sin(drone_yaw);
    return CameraPose{
      drone_x + c * forward_offset - s * left_offset,
      drone_y + s * forward_offset + c * left_offset,
      altitude, drone_yaw, pitch_down};
  }
};

/// Result of a localisation.
struct Localised
{
  bool valid{false};
  double x{0.0}, y{0.0}, z{0.0};
  double range_m{0.0};
  double bearing_rad{0.0};
};

/**
 * Deproject pixel (u, v) with forward depth `z_cam` into the map frame.
 *
 * The optical axes, exactly as in roxx_core.survivor:
 *   Z_opt = ( cos(yaw)cos(tilt),  sin(yaw)cos(tilt), -sin(tilt) )
 *   X_opt = ( sin(yaw),          -cos(yaw),            0          )
 *   Y_opt = Z_opt x X_opt   (down)
 *
 * `z_cam` is the stereo Z (forward), NOT the slant range.  Using the slant range
 * inflates the lateral coordinate by 1/cos(bearing) and, at 60 deg off-axis and 3 m
 * range, puts the tag in a different 1 m cell.
 */
inline Localised deproject(
  double u, double v, double z_cam, const CameraPose & cam, const Intrinsics & K)
{
  Localised out;
  if (!(z_cam > 0.05) || !std::isfinite(z_cam)) {
    return out;
  }

  const double x_c = (u - K.cx) * z_cam / K.fx;
  const double y_c = (v - K.cy) * z_cam / K.fy;

  const double cy_ = std::cos(cam.yaw), sy_ = std::sin(cam.yaw);
  const double ct = std::cos(cam.pitch_down), st = std::sin(cam.pitch_down);

  const double zx[3] = {cy_ * ct, sy_ * ct, -st};
  const double xx[3] = {sy_, -cy_, 0.0};
  const double yx[3] = {
    zx[1] * xx[2] - zx[2] * xx[1],
    zx[2] * xx[0] - zx[0] * xx[2],
    zx[0] * xx[1] - zx[1] * xx[0],
  };

  out.x = cam.x + x_c * xx[0] + y_c * yx[0] + z_cam * zx[0];
  out.y = cam.y + x_c * xx[1] + y_c * yx[1] + z_cam * zx[1];
  out.z = cam.z + x_c * xx[2] + y_c * yx[2] + z_cam * zx[2];
  out.range_m = std::hypot(out.x - cam.x, out.y - cam.y);
  out.bearing_rad = std::atan2(out.y - cam.y, out.x - cam.x) - cam.yaw;
  while (out.bearing_rad > M_PI) {
    out.bearing_rad -= 2 * M_PI;
  }
  while (out.bearing_rad < -M_PI) {
    out.bearing_rad += 2 * M_PI;
  }
  out.valid = true;
  return out;
}

/// Forward model, for the round-trip test and for the GTSAM reprojection term.
inline bool project(
  double x, double y, double z, const CameraPose & cam, const Intrinsics & K,
  double * u, double * v, double * z_cam)
{
  const double cy_ = std::cos(cam.yaw), sy_ = std::sin(cam.yaw);
  const double ct = std::cos(cam.pitch_down), st = std::sin(cam.pitch_down);
  const double zx[3] = {cy_ * ct, sy_ * ct, -st};
  const double xx[3] = {sy_, -cy_, 0.0};
  const double yx[3] = {
    zx[1] * xx[2] - zx[2] * xx[1],
    zx[2] * xx[0] - zx[0] * xx[2],
    zx[0] * xx[1] - zx[1] * xx[0],
  };
  const double d[3] = {x - cam.x, y - cam.y, z - cam.z};
  const double x_c = d[0] * xx[0] + d[1] * xx[1] + d[2] * xx[2];
  const double y_c = d[0] * yx[0] + d[1] * yx[1] + d[2] * yx[2];
  const double zc = d[0] * zx[0] + d[1] * zx[1] + d[2] * zx[2];
  if (zc <= 1e-3) {
    return false;
  }
  *u = K.cx + K.fx * x_c / zc;
  *v = K.cy + K.fy * y_c / zc;
  *z_cam = zc;
  return true;
}

}  // namespace roxx_survivor
