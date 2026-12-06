// roxx_marker_detector/marker_pose.hpp
//
// Turns an ArUco corner set into a pose, and decides whether that pose is good enough
// to be *believed*.
//
// WHY THE POSE IS NOT JUST solvePnP
// --------------------------------
// A 4-point PnP solve on a planar marker has two well-known failure modes, and both show
// up constantly on a 0.6 m pad seen from a drone in a sports hall:
//
// 1. **Planar ambiguity (the "flip").** For a planar target there are two poses with
//    almost identical reprojection error, mirrored about the marker plane. At low
//    elevation the flip is a real risk, and a flipped pose reports the marker as being
//    *behind* the camera or upside down. The cure is not a better solver: it is to prefer
//    the solution whose normal points up and whose elevation matches the barometer/ToF
//    altitude. This file does that explicitly, which is why it takes the altitude as an
//    input.
//
// 2. **Sub-pixel corner error grows as 1/size.** At 4 m the marker's 24 cm outer square
//    subtends 26 px, so a 0.2 px corner error is an angular error of 0.0077 rad and a
//    position error of ~3 cm. At 0.5 m the same corner error is 2 mm. So the reported
//    `position_sigma_m` below is not decoration: it is the number the NBV and the origin
//    anchor use to decide whether to act on this observation at all.
//
// REPROJECTION ERROR AS THE GATE
// ------------------------------
// The single most useful health signal is the RMS reprojection error of the four corners.
// A good solve on a clean marker is 0.3-0.8 px. A bad one (occluded corner, motion blur,
// a specular glint on the laminate) is 2-6 px. The confidence published with the pose is
// derived from it directly, so a downstream consumer cannot accidentally use a pose that
// the solver itself did not believe.

#ifndef ROXX_MARKER__MARKER_POSE_HPP_
#define ROXX_MARKER__MARKER_POSE_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace roxx_marker
{

/// A 2D point in image or marker space.
struct Vec2
{
  double x{0.0};
  double y{0.0};
};

/// Camera intrinsics for the OAK-D Lite RGB stream at 640x480.
struct Intrinsics
{
  double fx{440.0};
  double fy{440.0};
  double cx{320.0};
  double cy{240.0};
};

/// The nested marker geometry (see markers/README.md).
struct MarkerGeometry
{
  /// Outer square of the 6x6 marker, corner to corner.
  double outer_size_m{0.24};
  /// Inner 4x4 marker.
  double inner_size_m{0.10};
  /// Gap between the two, for the concentricity check.
  double gap_m{0.03};
};

/**
 * The pose of the marker in the camera's optical frame.
 *
 * Optical frame: +X right, +Y down, +Z forward. Note the sign conventions, because this
 * is where most ArUco code goes wrong: an ArUco corner order is (top-left, top-right,
 * bottom-right, bottom-left) in *image* coordinates, so +Y points down the image, which
 * means the marker's own +Y is *down* on the printed sheet unless the marker is flipped.
 */
struct MarkerPose
{
  bool valid{false};
  double x{0.0}, y{0.0}, z{0.0};        ///< marker centre, camera optical frame
  /// Range along the optical axis. This is the number the depth law uses, NOT the
  /// Euclidean distance: substituting the Euclidean distance for Z inflates the lateral
  /// term by 1/cos(bearing).
  double z_optical_m{0.0};
  /// Ground distance from the camera to the marker centre (horizontal component only).
  double ground_range_m{0.0};
  /// Bearing in the body frame (rotation about the body's down axis).
  double bearing_rad{0.0};
  /// RMS reprojection error over the four corners, in pixels.
  double reprojection_rms_px{0.0};
  /// 0..1, derived from the reprojection error and the marker's apparent size.
  double confidence{0.0};
  /// 0..1, the sub-pixel position uncertainty in metres (see the header comment).
  double position_sigma_m{0.0};
  /// Marker centre in image coordinates. Kept because the landing controller's outer
  /// loop runs on normalised pixel error while the marker is small enough that the PnP
  /// pose is noisier than the box centre.
  double px_centre{0.0}, py_centre{0.0};
};

/**
 * Reprojection error of a solve.
 *
 * `image_corners` are the observed corners (in the same order as the marker's model
 * corners); `pose` is the solve. This is the honest measure of "did the solve explain the
 * image", and it is what confidence is built from.
 */
inline double reprojection_rms(
  const std::array<Vec2, 4> & image_corners,
  const std::array<Vec2, 4> & model_corners,
  const Intrinsics & k, const double R[9], const double t[3])
{
  double sum_sq = 0.0;
  for (std::size_t i = 0; i < 4; ++i) {
    const double X = model_corners[i].x, Y = model_corners[i].y, Z = 0.0;
    const double cx = R[0] * X + R[1] * Y + R[2] * Z + t[0];
    const double cy = R[3] * X + R[4] * Y + R[5] * Z + t[1];
    const double cz = R[6] * X + R[7] * Y + R[8] * Z + t[2];
    if (cz <= 1e-6) {
      return 1e6;
    }
    const double u = k.cx + k.fx * cx / cz;
    const double v = k.cy + k.fy * cy / cz;
    const double du = u - image_corners[i].x;
    const double dv = v - image_corners[i].y;
    sum_sq += du * du + dv * dv;
  }
  return std::sqrt(sum_sq / 4.0);
}

/**
 * Confidence from the reprojection error and the marker's apparent size.
 *
 * Two independent reasons to distrust a pose, and they fail differently:
 *  - reprojection error: the solve does not explain the image (blur, occlusion, glare);
 *  - apparent size: the marker is too small in frame for the corners to be measured
 *    (a far marker can have a *low* reprojection error simply because four points fit
 *    anything when they are 8 px apart).
 *
 * Confidence is the product, so a far, clean marker scores low (correctly: its pose is
 * uncertain) and a near, blurry one scores low too.
 */
inline double pose_confidence(
  double reprojection_rms_px, double marker_size_px, double min_size_px = 18.0)
{
  // 1.0 at 0.4 px, 0.0 at 3.0 px, linear in log-ish space.
  const double err_term = std::clamp(
    (3.0 - reprojection_rms_px) / (3.0 - 0.4), 0.0, 1.0);
  // Size term: full credit once the outer square is 40 px across, zero below 12.
  const double size_term = std::clamp(
    (marker_size_px - min_size_px * 0.66) / (40.0 - min_size_px * 0.66), 0.0, 1.0);
  return std::clamp(err_term * size_term, 0.0, 1.0);
}

/**
 * Sub-pixel position uncertainty in the *ground plane*, from the marker's apparent size.
 *
 *     sigma_ground ≈ Z_ground * sigma_corner_px / marker_px
 *
 * which is "angular corner error times the range at which that angle subtends", and since
 * marker_px ≈ f * S / Z, it reduces to the familiar sigma = Z^2 sigma_corner / (f S).
 * At 3 m with a 24 cm marker (35 px) and 0.2 px corners this is 1.7 cm; at 1 m (106 px)
 * it is 1.9 mm. The quadratic improvement with proximity is the same law as the stereo
 * depth table in stereo_depth.hpp, and it is why the descent keeps correcting.
 *
 * The argument is `marker_px` (the measured size) rather than the marker's physical size,
 * because the measured size is what the detector actually has and it already folds in any
 * perspective foreshortening -- a marker seen at 60 degrees off-axis is smaller in the
 * image and its pose genuinely is less certain.
 */
inline double position_sigma_from_size(
  double z_ground_m, double marker_px, double sigma_corner_px = 0.20)
{
  if (marker_px <= 1.0 || z_ground_m <= 0.0) {
    return 10.0;                       // no usable measurement; do not pretend
  }
  return z_ground_m * sigma_corner_px / marker_px;
}

/**
 * Resolve the planar ambiguity.
 *
 * Given two candidate poses (the PnP solution and its plane-reflection) and the current
 * altitude, return the index of the plausible one. `-1` means neither is plausible, which
 * on a real flight means the marker is not the marker.
 *
 * The tests use a synthetic pair, but the rule is the physical one: the marker is on the
 * floor, the camera is above it looking down, so the marker normal must point *up* in the
 * body frame, and the ground range implied by the pose must be consistent with the
 * altitude and the camera's tilt.
 */
struct PoseCandidate
{
  double ground_range_m{0.0};
  /// Component of the marker's normal along the body's up axis (+1 = pointing up).
  double normal_up{0.0};
  double reprojection_rms_px{0.0};
};

inline int resolve_planar_ambiguity(
  const PoseCandidate & a, const PoseCandidate & b, double altitude_m,
  double min_normal_up = 0.55)
{
  const bool a_up = a.normal_up >= min_normal_up;
  const bool b_up = b.normal_up >= min_normal_up;

  // A pose whose ground range exceeds a plausible diagonal of the arena is wrong; the
  // marker is on the floor at most ~7.5 m from the centre.
  const bool a_plausible = a_up && a.ground_range_m < 8.0;
  const bool b_plausible = b_up && b.ground_range_m < 8.0;

  if (a_plausible && !b_plausible) {
    return 0;
  }
  if (b_plausible && !a_plausible) {
    return 1;
  }
  if (!a_plausible && !b_plausible) {
    return -1;
  }
  // Both plausible (marker seen almost straight down, where the two solutions coincide):
  // pick the one with the lower reprojection error, and if they are within noise, the
  // one whose ground range is closer to the altitude (a 45-degree look).
  if (std::abs(a.reprojection_rms_px - b.reprojection_rms_px) > 0.5) {
    return a.reprojection_rms_px < b.reprojection_rms_px ? 0 : 1;
  }
  return std::abs(a.ground_range_m - altitude_m) <
         std::abs(b.ground_range_m - altitude_m) ? 0 : 1;
}

/**
 * Is this observation good enough to anchor the world origin?
 *
 * This is the gate the `valid_for_origin_anchor` field of LandingTargetPose reflects, and
 * it is deliberately stricter than the gate for landing. Anchoring is irreversible for the
 * mission: every cell and every tag derives from it, so a 5 cm error here is a 5 cm
 * systematic error on all 240 survivor points.
 */
inline bool valid_for_origin_anchor(
  const MarkerPose & p, double max_range_m = 3.0,
  double min_confidence = 0.75, double max_sigma_m = 0.03)
{
  return p.valid && p.ground_range_m <= max_range_m &&
         p.confidence >= min_confidence && p.position_sigma_m <= max_sigma_m;
}

/**
 * Is this observation good enough to close the landing loop?
 *
 * Looser on range (the drone needs to start descending while it still has altitude to
 * correct in), tighter on the requirement that the *inner* marker was seen.
 */
inline bool valid_for_landing(
  const MarkerPose & p, bool inner_marker_seen, double min_confidence = 0.55)
{
  return p.valid && inner_marker_seen && p.confidence >= min_confidence;
}

}  // namespace roxx_marker

#endif  // ROXX_MARKER__MARKER_POSE_HPP_
