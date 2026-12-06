// roxx_gtsam_align/anchor_estimator.hpp
//
// The rigid transform that binds `odom` to `map`, estimated from repeated ArUco
// observations.
//
// THE ONE RULE
// ------------
// `map -> odom` is owned by this file and by nothing else in the entire stack.  Every
// other node publishes in `odom` (or in `map` for things already expressed there).
// This is not tidiness, it is the reason the map does not tear:
//
//   * If Cartographer publishes map->odom *and* this node does, the two transforms
//     interleave on /tf with different values for the same (parent, child, stamp).
//     Consumers pick whichever arrived last, so the drone appears to jump between two
//     self-consistent worlds.  That looks exactly like a localisation failure and it
//     is impossible to debug from a log because both publishers are "right".
//
//   * Because the ArUco marker *is* map (0,0,0), the map->odom transform is exactly
//     the inverse of the marker's pose in odom.  Estimating it is a small, well-posed
//     problem, and doing it here means the anchor is a decision, not an emergent
//     property of five nodes agreeing.
//
// WHY NOT BAKE IT INTO GTSAM
// --------------------------
// The factor graph optimises *odom* (VIO + lidar + marker landmark) and produces the
// best odom trajectory.  The map<-odom offset is a separate, deliberately slow-varying
// quantity: it is the accumulated disagreement between "where the marker is" and
// "where the graph thinks the marker is".  Pinning it once at anchor time and then
// updating it only as a slowly-filtered correction is what keeps survivor tags stable
// to a few centimetres across a 20-minute sortie.

#ifndef ROXX_GTSAM_ALIGN__ANCHOR_ESTIMATOR_HPP_
#define ROXX_GTSAM_ALIGN__ANCHOR_ESTIMATOR_HPP_

#include <cmath>
#include <cstddef>
#include <vector>

namespace roxx_gtsam_align
{

/// A 2D rigid transform, same convention as the rest of the stack.
struct Rigid2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  static double wrap(double a)
  {
    while (a > M_PI) {
      a -= 2.0 * M_PI;
    }
    while (a < -M_PI) {
      a += 2.0 * M_PI;
    }
    return a;
  }

  Rigid2 inverse() const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return Rigid2{-c * x - s * y, s * x - c * y, wrap(-yaw)};
  }

  Rigid2 compose(const Rigid2 & o) const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return Rigid2{
      x + c * o.x - s * o.y,
      y + s * o.x + c * o.y,
      wrap(yaw + o.yaw)};
  }
};

/**
 * Running estimate of map->odom.
 *
 * Two modes, and the difference matters:
 *
 * `locked`     -- the anchor has been set and the estimate is frozen apart from a tiny
 *                 low-pass correction. Used for the whole scored mission. A tag placed
 *                 at t=3 min must land in the same cell as a tag placed at t=3 s.
 *
 * `converging` -- collecting observations before the anchor is set. Robust: it rejects
 *                 a marker pose that disagrees with the running median by more than
 *                 `reject_m`, because a single bad PnP solve (one corner of the marker
 *                 occluded by a chair leg) otherwise biases the anchor by centimetres
 *                 that never wash out.
 */
class AnchorEstimator
{
public:
  struct Params
  {
    /// Observations needed before the anchor may be locked.
    std::size_t min_observations{5};
    /// Reject an observation further than this from the running estimate.
    double reject_m{0.25};
    double reject_rad{0.10};
    /// After locking, blend this fraction of each new observation. 1/50 per
    /// observation at 1 Hz is a 50 s time constant: slow enough that a tag published
    /// ten seconds ago cannot contradict one published now, fast enough to chase real
    /// drift.
    double lock_gain{0.02};
    /// Never move a locked anchor by more than this in total. Past it, stop trusting
    /// the marker (it is more likely the detector broke than the world moved) and let
    /// the trust gate handle it.
    double max_lock_correction_m{0.35};
    double max_lock_correction_rad{0.15};
  };

  AnchorEstimator() = default;
  explicit AnchorEstimator(const Params & p) : p_(p) {}

  /**
   * Feed one marker observation: the marker's pose *as measured in the odom frame*.
   *
   * Since the marker is map (0,0,0), map->odom = inverse(marker_in_odom).
   *
   * Returns true if the observation was accepted, false if rejected as an outlier.
   */
  bool observe(const Rigid2 & marker_in_odom)
  {
    const Rigid2 candidate = marker_in_odom.inverse();

    if (count_ == 0) {
      estimate_ = candidate;
      ++count_;
      sum_x_ = candidate.x;
      sum_y_ = candidate.y;
      return true;
    }

    // Outlier gate relative to the current estimate. Deliberately generous while
    // converging (the first few observations can legitimately disagree) and tight
    // after locking.
    const double tol_m = locked_ ? p_.reject_m * 2.0 : p_.reject_m;
    const double tol_r = locked_ ? p_.reject_rad * 2.0 : p_.reject_rad;
    const double dx = candidate.x - estimate_.x;
    const double dy = candidate.y - estimate_.y;
    const double dr = Rigid2::wrap(candidate.yaw - estimate_.yaw);
    if (std::hypot(dx, dy) > tol_m || std::abs(dr) > tol_r) {
      ++rejected_;
      return false;
    }

    ++count_;
    if (!locked_) {
      // Plain running mean: with <= a handful of observations before the anchor,
      // there is no reason to be clever, and a mean is auditable.
      const double n = static_cast<double>(count_);
      estimate_.x += dx / n;
      estimate_.y += dy / n;
      estimate_.yaw = Rigid2::wrap(estimate_.yaw + dr / n);
      sum_x_ = estimate_.x;
      sum_y_ = estimate_.y;
    } else {
      // Locked: bounded low-pass correction.
      const double corr_x = p_.lock_gain * dx;
      const double corr_y = p_.lock_gain * dy;
      const double corr_r = p_.lock_gain * dr;

      const double proposed_x = estimate_.x + corr_x;
      const double proposed_y = estimate_.y + corr_y;
      const double dist_from_lock = std::hypot(
        proposed_x - locked_x_, proposed_y - locked_y_);
      if (dist_from_lock > p_.max_lock_correction_m) {
        ++clamped_;
        return false;
      }
      estimate_.x = proposed_x;
      estimate_.y = proposed_y;
      estimate_.yaw = Rigid2::wrap(estimate_.yaw + corr_r);
    }
    return true;
  }

  /// Lock the current estimate as the mission anchor. Idempotent: a second call is a
  /// no-op, because re-anchoring mid-mission invalidates every published cell.
  bool lock()
  {
    if (locked_) {
      return false;
    }
    if (count_ < p_.min_observations) {
      return false;
    }
    locked_ = true;
    locked_x_ = estimate_.x;
    locked_y_ = estimate_.y;
    locked_yaw_ = estimate_.yaw;
    return true;
  }

  bool locked() const {return locked_;}
  std::size_t observations() const {return count_;}
  std::size_t rejected() const {return rejected_;}
  std::size_t clamped() const {return clamped_;}
  const Rigid2 & estimate() const {return estimate_;}
  const Params & params() const {return p_;}

  /// Distance the locked anchor has been allowed to move since locking.
  double lock_drift_m() const
  {
    return locked_ ? std::hypot(estimate_.x - locked_x_, estimate_.y - locked_y_) : 0.0;
  }

private:
  Params p_{};
  Rigid2 estimate_{};
  bool locked_{false};
  double locked_x_{0.0}, locked_y_{0.0}, locked_yaw_{0.0};
  double sum_x_{0.0}, sum_y_{0.0};
  std::size_t count_{0};
  std::size_t rejected_{0};
  std::size_t clamped_{0};
};

}  // namespace roxx_gtsam_align

#endif  // ROXX_GTSAM_ALIGN__ANCHOR_ESTIMATOR_HPP_
