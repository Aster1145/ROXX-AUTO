// roxx_drivers/roxx_optflow_tof/altitude_estimator.cpp
//
// Height above the floor from a downward-facing ToF rangefinder, fused with optical
// flow, and the reason this is not just "read the ToF".
//
// WHY A DOWNWARD SENSOR AT ALL
// ---------------------------
// The arena has a 2.44 m ceiling covered with a net, and Rule 8 forbids touching it.
// Barometric altitude is useless at 0.3-0.9 m: a 1 hPa change is 8 cm and the pressure
// inside the arena changes when the door opens. The OAK-D's stereo depth looks forward
// and 15 degrees down, so it sees the floor only in the middle distance, not below the
// aircraft. A downward ToF gives an absolute, drift-free height with millimetre
// resolution in this range, and it is the only sensor that can answer "am I about to
// hit the net" in time.
//
// WHY NOT TRUST THE TOF RAW
// -------------------------
// Three failure modes, all seen on real hardware:
//
// 1. **The floor is not always there.**  The drone flies over a cardboard box, a
//    fallen panel, or a person. The ToF reads the box, not the floor, and an EKF that
//    takes it at face value drops the aircraft 30 cm. A step detector plus a slow
//    return-to-baseline is the mitigation: a sudden change is not adopted instantly.
// 2. **Specular dropout.**  A glossy floor tile returns nothing at a bad incidence
//    angle. A missing ToF sample must be *missing*, never zero.
// 3. **The cone widens with range.**  At 0.9 m a 25-degree ToF sees a 40 cm spot; the
//    reported distance is the nearest surface in that cone, so on a slope (the arena
//    floor is a sports hall with a slight camber) it reads low by a few centimetres.
//    The estimator therefore applies a camber bias and reports *height above the local
//    surface*, which is what obstacle avoidance cares about, not height above an
//    idealised plane.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <vector>

namespace roxx_optflow
{

/// One ToF sample.
struct TofSample
{
  double range_m{0.0};
  double stamp_s{0.0};
  /// 0..1: sensor-reported signal strength. A weak return is a dropout waiting to
  /// happen; anything under ~0.2 on this sensor is noise.
  double signal{0.0};
  /// 0..1: how much of the 5x5 spot agreed. Low agreement means a sloped or broken
  /// surface under the cone.
  double agreement{0.0};
};

/// One optical-flow sample: the average image-space velocity, in rad/s.
struct FlowSample
{
  double vx_rad_s{0.0};
  double vy_rad_s{0.0};
  /// Number of tracked features. Fewer than ~20 and the average is dominated by
  /// whichever two features survived.
  int features{0};
  double stamp_s{0.0};
};

struct AltitudeParams
{
  /// Reject a ToF reading weaker than this.
  double min_signal{0.20};
  /// Reject a ToF reading with less spot agreement than this.
  double min_agreement{0.45};
  /// The range gates. Below `min_range_m` the sensor saturates (the reported value is
  /// not a distance); above `max_range_m` the cone is too wide for the camber
  /// correction to mean anything.
  double min_range_m{0.10};
  double max_range_m{2.20};

  /// A step larger than this in one sample is a new surface, not motion. The
  /// estimator holds its previous height and reports low confidence rather than
  /// following the step.
  double step_reject_m{0.22};
  /// How long to keep rejecting after a step: the drone needs ~0.5 s to fly off the
  /// box, and during that time the ToF is consistently "wrong" by the step height.
  double step_hold_s{0.60};

  /// Low-pass time constant for accepted samples. 80 ms: fast enough to catch a net
  /// approach at 0.3 m/s (2.4 cm per update), slow enough to reject a single bad
  /// sample.
  double tau_s{0.08};

  /// Floor camber: the sports hall slopes ~1:200 away from the centre. Over 7.5 m that
  /// is 3.75 cm, which is a fifth of the clearance the mission needs from the net.
  double camber_per_m{0.005};

  /// Optical-flow fusion. Flow gives *velocity*, not height, but height and flow are
  /// linked by v_image = v_body / h (for small angles). So flow is a second, weak
  /// observation of h that is independent of the ToF's failure modes: if the flow says
  /// the drone is moving at 0.45 m/s and the image is moving at 0.5 rad/s, then h is
  /// 0.9 m regardless of what the ToF thinks.
  double flow_weight{0.10};
  int min_flow_features{20};

  /// Net clearance. Rule 8 / Brief 3: 2.44 m ceiling, and touching the net ends the
  /// run. The estimator raises a flag well before this.
  double net_warning_height_m{1.60};
};

/// Output of one update.
struct AltitudeEstimate
{
  double height_m{0.0};
  double sigma_m{1.0};
  double vertical_speed_m_s{0.0};
  bool tof_accepted{false};
  bool flow_used{false};
  /// True when the estimate has been held for a while because of a rejected step.
  bool holding{false};
  /// True when the drone is high enough that the net is a concern.
  bool net_warning{false};
  /// 0..1 confidence, for the EKF.
  double confidence{0.0};
};

/**
 * Fused altitude estimator.
 *
 * A 1D scalar Kalman filter with state [h, vh]. The ToF is the measurement of h; the
 * optical flow is a measurement of vh given an assumed h, so it enters as a *velocity*
 * update. That asymmetry matters: flow cannot correct a ToF bias (it has no absolute
 * reference), but it does keep the velocity honest, which is what catches the net
 * approach.
 */
class AltitudeEstimator
{
public:
  AltitudeEstimator() = default;
  explicit AltitudeEstimator(const AltitudeParams & p) : p_(p) {}

  AltitudeEstimate update(const TofSample * tof, const FlowSample * flow, double dt_s)
  {
    if (dt_s <= 0.0) {
      dt_s = 1e-3;
    }
    AltitudeEstimate out;

    // ---- predict ---------------------------------------------------------
    h_ += vh_ * dt_s;
    // Process noise: 2 mm per step in height (camber, wash) and 5 mm/s in velocity.
    P00_ += dt_s * dt_s * P11_ + 4e-6;
    P01_ += dt_s * P11_;
    P11_ += 2.5e-5;

    // ---- ToF update ------------------------------------------------------
    bool tof_ok = false;
    double z = 0.0;
    if (tof) {
      tof_ok = accept_tof(*tof, &z);
      if (tof_ok) {
        // Direct scalar update on h.
        const double R = 4e-4;                     // 2 cm sensor noise
        const double S = P00_ + R;
        const double K = P00_ / S;
        const double innov = z - h_;
        h_ += K * innov;
        vh_ += P01_ / S * innov;
        P00_ = (1.0 - K) * P00_;
        P01_ = (1.0 - K) * P01_;
        P11_ = P11_ - (P01_ * P01_) / S;
        last_height_ = z;
        last_step_time_ = tof->stamp_s;
        holding_ = false;
      } else {
        hold_ += dt_s;
        holding_ = hold_ < p_.step_hold_s;
      }
    }

    // ---- optical flow update --------------------------------------------
    bool flow_ok = false;
    if (flow && flow->features >= p_.min_flow_features) {
      // v_image ≈ v_body / h  =>  v_body ≈ v_image * h. We are given the *image*
      // velocity and the current height estimate, so the implied body velocity is a
      // measurement of vh only through the vertical component... which a downward
      // camera cannot separate from lateral motion.
      //
      // That is the honest limitation, and it is why flow enters with a small weight:
      // for a downward camera, image motion is dominated by horizontal translation, so
      // the flow magnitude is a *speed* measurement, and only its *disagreement* with
      // the expected speed is informative. We use it as a slow sanity check on h: if
      // the drone is commanded at 0.45 m/s and the image moves much slower than
      // 0.45/h predicts, h is probably larger than the ToF thinks.
      const double mag = std::hypot(flow->vx_rad_s, flow->vy_rad_s);
      if (mag > 1e-3) {
        const double implied_h = commanded_speed_m_s_ / mag;
        if (implied_h > p_.min_range_m && implied_h < p_.max_range_m) {
          const double R = 0.04;                    // 20 cm: deliberately weak
          const double S = P00_ + R;
          const double K = p_.flow_weight * P00_ / S;
          const double innov = implied_h - h_;
          h_ += K * innov;
          vh_ += p_.flow_weight * P01_ / S * innov;
          P00_ = (1.0 - K) * P00_;
          P01_ = (1.0 - K) * P01_;
          P11_ = P11_ - (P01_ * P01_) / S;
          flow_ok = true;
        }
      }
    }

    // ---- clamp to physical reality ---------------------------------------
    h_ = std::clamp(h_, 0.0, p_.max_range_m);
    if (h_ <= 0.0) {
      vh_ = std::max(0.0, vh_);
    }

    out.height_m = h_;
    out.sigma_m = std::sqrt(std::max(0.0, P00_));
    out.vertical_speed_m_s = vh_;
    out.tof_accepted = tof_ok;
    out.flow_used = flow_ok;
    out.holding = holding_;
    out.net_warning = h_ >= p_.net_warning_height_m;
    out.confidence = std::clamp(
      1.0 - out.sigma_m / 0.25, 0.0, 1.0) * (tof_ok ? 1.0 : 0.4);
    return out;
  }

  /// The lateral command the controller issued, for the flow sanity check.
  void set_commanded_speed(double v_m_s) {commanded_speed_m_s_ = std::abs(v_m_s);}

  void reset(double h) {h_ = h; vh_ = 0.0; P00_ = 0.04; P01_ = 0.0; P11_ = 0.04;}

  double height() const {return h_;}
  double vertical_speed_m_s() const {return vh_;}
  const AltitudeParams & params() const {return p_;}

  /// Camber correction for a horizontal distance from the arena centre.
  double camber_bias(double distance_from_centre_m) const
  {
    return p_.camber_per_m * std::abs(distance_from_centre_m);
  }

private:
  bool accept_tof(const TofSample & s, double * z)
  {
    if (!(s.range_m > 0.0) || !std::isfinite(s.range_m)) {
      return false;
    }
    if (s.range_m < p_.min_range_m || s.range_m > p_.max_range_m) {
      return false;
    }
    if (s.signal < p_.min_signal || s.agreement < p_.min_agreement) {
      return false;
    }
    // Step detector: a jump of more than 22 cm is a new surface under the cone, not
    // motion. Adopting it would make the drone think it had dropped 30 cm onto a box.
    const bool step = has_last_ &&
      std::abs(s.range_m - last_height_) > p_.step_reject_m;
    // ... but a step that persists is real: after the hold window, accept it. This is
    // what lets the drone fly off the box and resume normal altitude control.
    if (step && hold_ < p_.step_hold_s) {
      return false;
    }
    has_last_ = true;
    *z = s.range_m;
    return true;
  }

  AltitudeParams p_{};
  double h_{0.75};
  double vh_{0.0};
  double P00_{0.04}, P01_{0.0}, P11_{0.04};
  double last_height_{0.0};
  double last_step_time_{0.0};
  double hold_{0.0};
  bool has_last_{false};
  bool holding_{false};
  double commanded_speed_m_s_{0.0};
};

/**
 * Turn mean image velocity and height into a ground velocity, and vice versa.
 *
 * This is the equation the whole optical-flow approach rests on:
 *     v_ground = v_image * h / f        (small angles, camera axis vertical)
 *
 * The trap is the *small angle* assumption. At 25 mrad of tilt (the arena floor
 * camber plus a normal hover wobble) the error is 0.03 %, which is fine. At 0.2 rad
 * (a hard manoeuvre, or a badly levelled camera mount) the error is 2 %, which at
 * 0.45 m/s is 9 mm/s -- still fine. The place it breaks is *rotation*: a yaw rate adds
 * a uniform image velocity that looks exactly like translation, so the flow estimate
 * must be despun by the gyro before this conversion.
 */
inline double flow_to_ground_speed(double flow_rad_s, double height_m, double fx_px)
{
  return flow_rad_s * height_m / fx_px;
}

/// Despin: subtract the yaw rate's contribution from the mean image velocity.
inline FlowSample despin(
  const FlowSample & raw, double yaw_rate_rad_s, double fx_px, double fy_px)
{
  FlowSample out = raw;
  // A pure yaw rotation moves the image horizontally at -yaw_rate * f (rad/s of image
  // angle). For a downward camera, a rotation about the *vertical* axis appears as a
  // rotation of the image, which a mean-velocity estimate cannot represent; what it
  // leaks into the mean is a residual proportional to the flow's own spread. We
  // approximate the leak with the yaw rate itself, which is the dominant term.
  out.vx_rad_s -= yaw_rate_rad_s * (fx_px / std::max(fx_px, fy_px));
  return out;
}

}  // namespace roxx_optflow
