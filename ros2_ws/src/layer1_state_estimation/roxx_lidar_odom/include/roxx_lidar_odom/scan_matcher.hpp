// roxx_lidar_odom/scan_matcher.hpp
//
// 2D LIDAR scan matching (correlative / branch-and-bound free variant) used as a
// *drift-rate* measurement for the state fusion, not as a primary odometry source.
//
// WHY LIDAR ODOM AT ALL
// ---------------------
// The blueprint calls for it, but the reason it earns its CPU is specific to this
// arena: VIO drifts slowly and *smoothly*, and the EKF's innovation gate cannot see a
// slow smooth drift (every innovation looks fine because the prediction is already
// wrong in the same direction).  A scan matcher against the accumulated local map has
// an independent error mode -- walls are where the walls are -- so when it disagrees
// with VIO by more than a couple of centimetres per metre, something is genuinely
// wrong and the trust gate should drop.
//
// WHAT IT IS NOT
// --------------
// It is not the pose source.  RPLIDAR A1M8 spins at 5.5 Hz with ~1 deg angular
// resolution, which at 6 m is 10 cm of arc between adjacent beams: matching two of
// those scans gives you ~3-5 cm of position accuracy at best, worse in a corridor
// where every beam hits the same two parallel walls (the corridor is *degenerate* in
// the across-axis, so a scan matcher simply cannot observe lateral motion there).
// Cartographer does the heavy lifting; this node produces a *quality signal* and a
// dead-reckoning fallback for the 200 ms when VIO is having a bad time.
//
// The degeneracy point is not academic: in a 1 m corridor with parallel walls, the
// Hessian of the correlative score is nearly singular across the corridor axis.  So
// the matcher returns a per-axis observability estimate, and the fusion node refuses
// to use the across-axis component when it is small.  Most implementations silently
// return a confident wrong answer here; this one says "I cannot see that direction".

#ifndef ROXX_LIDAR_ODOM__SCAN_MATCHER_HPP_
#define ROXX_LIDAR_ODOM__SCAN_MATCHER_HPP_

#include <cmath>
#include <cstddef>
#include <vector>

namespace roxx_lidar_odom
{

/// A 2D rigid transform.
struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  Pose2 compose(const Pose2 & other) const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return Pose2{
      x + c * other.x - s * other.y,
      y + s * other.x + c * other.y,
      normalize_angle(yaw + other.yaw)};
  }

  Pose2 inverse() const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return Pose2{-c * x - s * y, s * x - c * y, normalize_angle(-yaw)};
  }

  static double normalize_angle(double a)
  {
    while (a > M_PI) {
      a -= 2.0 * M_PI;
    }
    while (a < -M_PI) {
      a += 2.0 * M_PI;
    }
    return a;
  }
};

/// A 2D point in the LIDAR frame, in metres.
struct Point2
{
  double x{0.0};
  double y{0.0};
};

/**
 * Occupancy grid used as the matching target, kept deliberately tiny.
 *
 * 0.05 m cells over a 12 x 12 m window is 57 600 cells = 57 KB of int8.  That fits in
 * L2 and the whole correlation search runs in ~4 ms on a Pi 5 core, which is what
 * makes it viable at 5.5 Hz alongside everything else.
 */
class ScoreGrid
{
public:
  ScoreGrid(double origin_x, double origin_y, double resolution, int width, int height)
  : ox_(origin_x), oy_(origin_y), res_(resolution), w_(width), h_(height),
    cells_(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0)
  {
  }

  int width() const {return w_;}
  int height() const {return h_;}
  double resolution() const {return res_;}

  bool in_bounds(int cx, int cy) const
  {
    return cx >= 0 && cy >= 0 && cx < w_ && cy < h_;
  }

  int8_t at(int cx, int cy) const
  {
    return in_bounds(cx, cy) ? cells_[index(cx, cy)] : 0;
  }

  void set(int cx, int cy, int8_t v)
  {
    if (in_bounds(cx, cy)) {
      cells_[index(cx, cy)] = v;
    }
  }

  /// Burn a hit into the grid with a small blur, so the score has a gradient to follow
  /// instead of a cliff.  Without the blur the correlative search is piecewise constant
  /// and the optimiser has no idea which way to move.
  void add_hit(double x, double y, int8_t weight = 100);

  /// Bilinear-ish lookup in continuous coordinates (nearest neighbour is enough at
  /// 5 cm and avoids a division per point in the inner loop).
  int8_t sample(double x, double y) const
  {
    const int cx = static_cast<int>(std::floor((x - ox_) / res_));
    const int cy = static_cast<int>(std::floor((y - oy_) / res_));
    return at(cx, cy);
  }

  /// Number of non-zero cells (used by the test to prove the grid was populated).
  std::size_t occupied() const;

private:
  std::size_t index(int cx, int cy) const
  {
    return static_cast<std::size_t>(cy) * static_cast<std::size_t>(w_) +
           static_cast<std::size_t>(cx);
  }

  double ox_, oy_, res_;
  int w_, h_;
  std::vector<int8_t> cells_;
};

/// Result of one match.
struct MatchResult
{
  Pose2 pose;                 ///< best estimate of the current pose in the grid frame
  double score{0.0};          ///< mean cell score at the matched pose (0..100)
  double score_at_prior{0.0}; ///< same metric at the motion-model prior
  bool converged{false};
  /// Per-axis observability, 0..1.  ~1 means the score surface has a clear minimum in
  /// that direction; ~0 means the corridor is degenerate and this axis is unobserved.
  double obs_x{1.0}, obs_y{1.0}, obs_yaw{1.0};
};

/// Tuning, all in metres / radians / cells.
struct MatchParams
{
  double lin_search_m{0.30};     ///< half-width of the position search window
  double ang_search_rad{0.10};   ///< ~5.7 deg, twice the 5.5 Hz scan-to-scan rotation
  double lin_step_m{0.02};       ///< 2 cm: half a cell, so no minimum is skipped
  double ang_step_rad{0.0087};   ///< 0.5 deg, half the LIDAR's angular resolution
  int refine_iters{6};           ///< coordinate-descent refinements after the coarse pass
  double min_valid_fraction{0.60};  ///< reject a scan if fewer points land on the map
  double observability_threshold{0.35};  ///< below this the axis is treated as blind
};

/**
 * Match `scan` (in the LIDAR frame) against `grid`, starting from `prior`.
 *
 * A two-stage search: a coarse exhaustive correlative sweep over the window, then
 * coordinate descent on a shrinking step.  This is the standard "real-time
 * correlative scan matching" structure (Olson 2009) without the multi-resolution
 * pyramid, which is unnecessary because the prior is already within a few
 * centimetres at 5.5 Hz.
 */
MatchResult match(
  const std::vector<Point2> & scan,
  const ScoreGrid & grid,
  const Pose2 & prior,
  const MatchParams & params = MatchParams{});

/// Mean score of `scan` placed at `pose` in `grid`.  Exposed for tests and for the
/// observability estimate.
double score_at(
  const std::vector<Point2> & scan, const ScoreGrid & grid, const Pose2 & pose);

}  // namespace roxx_lidar_odom

#endif  // ROXX_LIDAR_ODOM__SCAN_MATCHER_HPP_
