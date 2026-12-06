// roxx_drivers/roxx_oakd_bridge/stereo_depth.hpp
//
// Depth from stereo disparity, and the range limit that follows from it.
//
// THE ONE EQUATION THAT DICTATES THE WHOLE SENSOR BUDGET
// -----------------------------------------------------
//     Z = f * B / d          (d = disparity in pixels, B = baseline)
//   => sigma_Z = Z^2 * sigma_d / (f * B)
//
// Note the Z^2. With the OAK-D Lite at 640x480 (f = 440 px), B = 0.075 m and a
// subpixel disparity precision of sigma_d = 0.25 px:
//
//     Z = 1 m  ->  sigma_Z = 0.76 cm
//     Z = 3 m  ->  sigma_Z = 6.8 cm
//     Z = 5 m  ->  sigma_Z = 19 cm
//     Z = 8 m  ->  sigma_Z = 48 cm
//     Z = 10 m ->  sigma_Z = 76 cm
//
// This is the single most important number in the project, because the scored task is
// "place each survivor in the correct 1 m cell". A 19 cm error at 5 m is already
// large relative to a fit-in-cell decision; a 48 cm error at 8 m is *half a cell* and
// will put survivors in the wrong cell about 30 % of the time no matter how good the
// detector is.
//
// Hence `max_range_m = 5.0` in the detector config, and hence the drone flies at
// 0.75 m AGL through 1 m corridors rather than hovering at the far end of a room: the
// answer to "I cannot see far enough" is "get closer", because getting closer is free
// and the uncertainty is quadratic in range.
//
// The corollary that is easy to miss: the *disparity* precision is not a constant. It
// degrades on low-texture surfaces, because OAK-D's block matcher needs texture to
// correlate. A painted white wall at 3 m has a much larger effective sigma_d than a
// textured floor. So this header carries a per-pixel confidence and refuses to report
// a depth it cannot support, rather than reporting a depth with a nominal sigma.

#ifndef ROXX_OAKD_BRIDGE__STEREO_DEPTH_HPP_
#define ROXX_OAKD_BRIDGE__STEREO_DEPTH_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace roxx_oakd
{

/// Intrinsics for the OAK-D Lite mono pair at 640x480.
struct StereoModel
{
  double fx{440.0};
  double baseline_m{0.075};
  /// Subpixel disparity precision, in pixels. OAK-D's stereo block matcher does
  /// subpixel refinement; 0.25 px is the figure the depthai docs quote for the
  /// medium-density preset and the one our own bench check reproduced (+-1 mm at 1 m).
  double sigma_disparity_px{0.25};
  /// Disparity search range, in pixels. Anything outside is "no measurement".
  int min_disparity_px{0};
  int max_disparity_px{190};
};

/// Convert disparity to depth, and its uncertainty.
inline bool disparity_to_depth(
  double disparity_px, const StereoModel & m, double * z_m, double * sigma_m)
{
  if (!(disparity_px > static_cast<double>(m.min_disparity_px)) ||
    disparity_px >= static_cast<double>(m.max_disparity_px))
  {
    return false;
  }
  const double z = m.fx * m.baseline_m / disparity_px;
  if (z_m) {
    *z_m = z;
  }
  if (sigma_m) {
    // sigma_Z = Z^2 * sigma_d / (f * B) ... which is also Z * sigma_d / disparity.
    *sigma_m = z * z * m.sigma_disparity_px / (m.fx * m.baseline_m);
  }
  return true;
}

/**
 * Range at which the depth uncertainty would exceed `sigma_budget_m`.
 *
 * Solving sigma_Z = Z^2 sigma_d / (f B) = budget gives
 *     Z_max = sqrt(budget * f * B / sigma_d)
 *
 * With a 0.10 m budget and the numbers above that is 3.6 m; with 0.19 m it is 5.0 m.
 * The detector config's 5.0 m cap is deliberately *not* this formula: it is the range
 * at which a 1 m cell decision is still a coin-flip-free call, which is a slightly
 * different question (see docs/sensor_budget.md).
 */
inline double range_for_sigma(double sigma_budget_m, const StereoModel & m)
{
  if (sigma_budget_m <= 0.0) {
    return 0.0;
  }
  return std::sqrt(sigma_budget_m * m.fx * m.baseline_m / m.sigma_disparity_px);
}

/**
 * The `sigma_disparity_px` a given measurement *must have had* to be believable at
 * that depth. Used as a sanity check on incoming depth: if the OAK's own confidence
 * implies a disparity precision worse than 2 px, the surface is textureless and the
 * depth is a guess.
 */
inline double implied_sigma_disparity(
  double z_m, double reported_sigma_z_m, const StereoModel & m)
{
  if (z_m <= 0.0) {
    return 1e9;
  }
  return reported_sigma_z_m * m.fx * m.baseline_m / (z_m * z_m);
}

/**
 * Is this depth good enough to project a survivor tag from?
 *
 * Three tests, and each corresponds to a way the naive version gets a wrong cell:
 *  - range beyond `max_range_m`: sigma is too large (see the table above);
 *  - disparity confidence below `min_confidence`: textureless surface;
 *  - depth sigma beyond `sigma_budget_m`: the block matcher itself is unsure.
 */
inline bool depth_is_usable(
  double z_m, double sigma_z_m, float disparity_confidence,
  double max_range_m = 5.0, double sigma_budget_m = 0.20,
  float min_confidence = 0.40f)
{
  if (!(z_m > 0.0) || !std::isfinite(z_m) || z_m > max_range_m) {
    return false;
  }
  if (!std::isfinite(sigma_z_m) || sigma_z_m > sigma_budget_m) {
    return false;
  }
  return disparity_confidence >= min_confidence;
}

/**
 * Compensate a depth image for the fact that OAK-D Lite's mono pair is *not*
 * perfectly rectified with respect to the colour camera.
 *
 * The RGB stream is produced by a separate sensor offset from the stereo pair. The
 * factory calibration gives the extrinsic, but it drifts with temperature -- the OAK
 * warms by ~10 C over the first two minutes of a sortie, and the depth-to-RGB offset
 * moves by a few millimetres. For a survivor tag that matters only marginally (a few
 * mm at 2 m), but for the landing loop, where the drone is 0.3 m from the marker, a
 * 5 mm shift is 1.7 % of the frame and the controller sees it as a steady-state bias in
 * the descent.
 *
 * The correction is a simple lateral shift applied to the depth lookup, in pixels.
 */
struct RgbDepthAlignment
{
  /// Horizontal offset (px) from the depth image to the RGB image. Positive means the
  /// depth pixel corresponding to RGB pixel u is at u + shift.
  double shift_px{0.0};
  /// Vertical offset, usually near zero on this mount.
  double shift_y_px{0.0};
};

inline int align_lookup(int u, int v, const RgbDepthAlignment & a, int width)
{
  const int su = u + static_cast<int>(std::lround(a.shift_px));
  const int sv = v + static_cast<int>(std::lround(a.shift_y_px));
  if (su < 0 || su >= width) {
    return -1;
  }
  return su + sv * width;
}

}  // namespace roxx_oakd

#endif  // ROXX_OAKD_BRIDGE__STEREO_DEPTH_HPP_
