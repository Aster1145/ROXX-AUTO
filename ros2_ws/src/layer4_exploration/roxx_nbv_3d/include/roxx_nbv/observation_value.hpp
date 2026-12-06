// roxx_nbv_3d/observation_value.hpp
//
// Next-best-view scoring for the survivor search: which candidate hover pose would
// most improve our knowledge of the survivors we have not yet tagged?
//
// WHY THIS EXISTS WHEN FRONTIER EXPLORATION ALREADY COVERS THE ARENA
// ------------------------------------------------------------------
// Frontier exploration answers "where is there map I do not have".  It does **not**
// answer "where is a person I cannot yet see well enough to tag".  Those are different
// questions with different answers, and the difference is worth 40 points per survivor:
//
//   * A survivor lying behind a desk is *inside* an already-explored room.  The frontier
//     is gone; the map is complete; the drone flies home.  A person who was never
//     resolvable from the corridor is worth 0.
//   * A survivor at 4.5 m is detected but at 17 cm of depth sigma, which is a cell
//     coin-flip. Flying 2 m closer turns that into 5 cm and a certain tag.
//   * A survivor at the room's dark corner is only visible from one bearing. The scan
//     that saw them was taken from the doorway; a different bearing may reveal a second
//     one behind them.
//
// So NBV runs alongside the frontier planner and competes for the drone's attention.
// It is deliberately *cheap* and *conservative*: it only ever proposes poses that are
// (a) already inside known-free space, (b) within a short detour of the planned path,
// and (c) expected to yield a strictly better observation than the current one.  A
// cleverer NBV that proposes long detours loses more in flight time than it gains.
//
// THE SCORE
// ---------
// For a candidate pose p and a survivor candidate s with current belief (mu, sigma):
//
//   info_gain(s, p) = (sigma_before^2 - sigma_after^2(p)) / sigma_before^2
//
// where sigma_after is the projection uncertainty at the range and bearing from p,
// computed from the same Z^2 stereo law the detector uses.  Concretely:
//
//   sigma_after^2 = sigma_depth^2(Z) + sigma_lateral^2(Z, bearing) + sigma_pose^2
//
// and the candidate pose's *cost* is the detour distance, so
//
//   value(p) = sum_s info_gain(s, p) * confidence(s) / (1 + detour(p))
//
// The `1 +` matters: it makes value fall as 1/detour rather than linearly, so a pose
// 30 cm away with a small gain can still beat a pose 6 m away with a big one.  The
// alternative (dividing by detour) produces the classic NBV pathology of crossing the
// arena for a 5 % improvement.

#ifndef ROXX_NBV__OBSERVATION_VALUE_HPP_
#define ROXX_NBV__OBSERVATION_VALUE_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace roxx_nbv
{

/// Wrap an angle into (-pi, pi].
///
/// One helper, used everywhere, because ad-hoc `while (a > M_PI) a -= 2*M_PI;` loops
/// leave the boundary value at +pi instead of -pi depending on which side they approach
/// from, and an angle-dependent decision (are you in my field of view?) then flips
/// inconsistently for a target directly behind the drone.
inline double wrap_angle(double a)
{
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a < 0.0) {
    a += 2.0 * M_PI;
  }
  return a - M_PI;
}

/// A point in the map plane.
struct Point2
{
  double x{0.0};
  double y{0.0};
};

/// What we currently believe about a possible survivor.
struct SurvivorBelief
{
  Point2 position;
  /// Position uncertainty from the last observation (metres).
  double sigma_m{0.5};
  /// Detector confidence at the last observation.
  double confidence{0.5};
  /// True once the tag has been published. Tagged survivors are not worth revisiting:
  /// the rubric does not reward a second tag, and the reporter never withdraws one.
  bool tagged{false};
};

/// Sensor model for scoring, kept in one place so the detector and the NBV cannot
/// disagree about the depth uncertainty they are both reasoning about.
struct SensorModel
{
  double fx{440.0};
  double baseline_m{0.075};
  double sigma_disparity_px{0.25};
  /// Uncertainty from the localisation solution itself. Even a perfect observation
  /// inherited this, and it is the floor on sigma_after.
  double sigma_pose_m{0.06};
  /// Beyond this, no observation is worth anything (see stereo_depth.hpp).
  double max_useful_range_m{5.0};
  /// The detector needs the survivor to subtend this much of the frame, i.e. be within
  /// this range, to reach its 0.95 recall. Roughly 3 m for a 1.7 m person at fx 440.
  double max_detect_range_m{3.5};
  /// Half-angle of the camera's useful field of view. Outside it the candidate is not
  /// in frame at all, regardless of range.
  double half_fov_rad{0.55};
  /// Hover altitude used for the height term.
  double survey_altitude_m{0.75};
};

/// Per-axis uncertainty of a projection at a given range and bearing.
struct ProjectionSigma
{
  double depth_m{0.0};
  double lateral_m{0.0};
  double total_m{0.0};
};

/// The stereo/geometry law, in one function.
inline ProjectionSigma projection_sigma(
  double range_m, double bearing_rad, const SensorModel & m)
{
  ProjectionSigma s;
  const double z = std::max(0.15, range_m);
  // Depth: sigma_Z = Z^2 sigma_d / (f B).
  s.depth_m = z * z * m.sigma_disparity_px / (m.fx * m.baseline_m);
  // Lateral: a pixel error of sigma_px at range Z maps to Z * sigma_px / f. The
  // detector's box centre is good to ~2 px, and the error grows with the tangent of
  // the bearing (the box foreshortens as the survivor moves off-axis).
  const double sigma_px = 2.0;
  s.lateral_m = z * sigma_px / m.fx * (1.0 + std::tan(std::min(1.4, std::abs(
      bearing_rad))));
  const double var = s.depth_m * s.depth_m + s.lateral_m * s.lateral_m +
    m.sigma_pose_m * m.sigma_pose_m;
  s.total_m = std::sqrt(var);
  return s;
}

/// Is `target` inside the camera frustum of a drone at `from` looking at `heading`?
inline bool in_view(
  const Point2 & from, double heading, const Point2 & target, const SensorModel & m,
  double * range_out = nullptr, double * bearing_out = nullptr)
{
  const double dx = target.x - from.x;
  const double dy = target.y - from.y;
  const double range = std::hypot(dx, dy);
  const double bearing = wrap_angle(std::atan2(dy, dx) - heading);
  if (range_out) {
    *range_out = range;
  }
  if (bearing_out) {
    *bearing_out = bearing;
  }
  return range > 0.30 && range <= m.max_useful_range_m && std::abs(bearing) <= m.half_fov_rad;
}

/**
 * Expected information gain for one survivor from one candidate viewpoint.
 *
 * Returns 0 when the survivor would not be in view, would be too far for the detector
 * to reach 0.95 recall, or is already tagged.
 *
 * The gain is capped at 1.0 and floored at 0, so a candidate that is already very well
 * observed cannot produce an unbounded score (which would otherwise dominate the sum
 * and make the drone revisit the one survivor it already tagged perfectly).
 */
inline double information_gain(
  const Point2 & from, double heading, const SurvivorBelief & s, const SensorModel & m)
{
  if (s.tagged) {
    return 0.0;
  }
  double range = 0.0, bearing = 0.0;
  if (!in_view(from, heading, s.position, m, &range, &bearing)) {
    return 0.0;
  }
  if (range > m.max_detect_range_m) {
    // Visible but not resolvable: the detector would return a box whose centre is
    // good to ~10 px, which is not a tag.
    return 0.0;
  }
  const auto after = projection_sigma(range, bearing, m);
  const double before_var = s.sigma_m * s.sigma_m;
  if (before_var <= 1e-9) {
    return 0.0;
  }
  const double after_var = after.total_m * after.total_m;
  const double gain = (before_var - after_var) / before_var;
  return std::clamp(gain, 0.0, 1.0);
}

/// A candidate hover pose.
struct CandidateView
{
  Point2 position;
  double heading{0.0};
  /// Extra path length relative to the pose the drone is already flying to.
  double detour_m{0.0};
};

struct ScoredView
{
  CandidateView view;
  double value{0.0};
  int survivors_improved{0};
  bool feasible{false};
  const char * rejected_because{""};
};

/**
 * Score every candidate and return the best, or a default with `feasible == false`.
 *
 * `min_value` exists so the caller can decide "no detour is worth it" without having to
 * interpret a small number. It defaults to 0.15, i.e. the best candidate must improve
 * the summed squared uncertainty of the untagged survivors by 15 % for its detour.
 */
inline ScoredView best_view(
  const std::vector<CandidateView> & candidates,
  const std::vector<SurvivorBelief> & survivors,
  const SensorModel & m,
  double min_value = 0.15)
{
  ScoredView best;
  best.feasible = false;
  best.rejected_because = "no candidates";

  for (const auto & c : candidates) {
    double gain = 0.0;
    int improved = 0;
    for (const auto & s : survivors) {
      const double g = information_gain(c.position, c.heading, s, m);
      if (g > 0.0) {
        gain += g * std::clamp(s.confidence, 0.0, 1.0);
        if (g > 0.25) {
          ++improved;
        }
      }
    }
    // 1/(1 + detour) rather than 1/detour: a 30 cm nudge with a small gain must be
    // able to beat a 6 m detour with a large one, and 1/d would make that impossible.
    const double value = gain / (1.0 + std::max(0.0, c.detour_m));
    if (!best.feasible || value > best.value) {
      best.view = c;
      best.value = value;
      best.survivors_improved = improved;
      best.feasible = true;
      best.rejected_because = "";
    }
  }

  if (best.feasible && best.value <= 0.0) {
    // Literally nothing to gain anywhere: no amount of flying improves any survivor.
    // This must be infeasible even when the caller passes min_value = 0, otherwise
    // "fly a detour that cannot help" becomes a legal answer.
    best.feasible = false;
    best.rejected_because = "no candidate offers any gain";
  } else if (best.feasible && best.value < min_value) {
    // Keep the view (it is the best of a bad set) but tell the caller not to fly it.
    best.feasible = false;
    best.rejected_because = "best candidate below min_value";
  }
  return best;
}

/**
 * Generate candidate viewpoints around a survivor: a ring at `radius_m`, every
 * `n_angles` positions, each looking at the survivor.
 *
 * A ring rather than a sphere because the drone is at a fixed survey altitude and the
 * survivor is on the floor: the only degree of freedom that changes the *observation* is
 * the bearing, and bearing changes what the stereo pair can resolve (a survivor straight
 * ahead has zero disparity-gradient ambiguity; one at 60 deg off-axis has a foreshortened
 * box and a much worse lateral sigma).
 */
inline std::vector<CandidateView> ring_views(
  const SurvivorBelief & s, const Point2 & current_goal, double radius_m = 2.0,
  int n_angles = 8)
{
  std::vector<CandidateView> out;
  for (int i = 0; i < n_angles; ++i) {
    const double a = 2.0 * M_PI * static_cast<double>(i) /
      static_cast<double>(n_angles);
    CandidateView c;
    c.position = Point2{
      s.position.x + radius_m * std::cos(a),
      s.position.y + radius_m * std::sin(a)};
    // Look at the survivor.
    c.heading = std::atan2(
      s.position.y - c.position.y, s.position.x - c.position.x);
    c.detour_m = std::hypot(
      c.position.x - current_goal.x, c.position.y - current_goal.y);
    out.push_back(c);
  }
  return out;
}

}  // namespace roxx_nbv

#endif  // ROXX_NBV__OBSERVATION_VALUE_HPP_
