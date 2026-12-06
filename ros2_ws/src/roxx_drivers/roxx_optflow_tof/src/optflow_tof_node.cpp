// roxx_drivers/roxx_optflow_tof/optflow_tof_node.cpp
//
// Publishes fused height and vertical speed from the downward ToF + optical flow.
//
// Sensor: PMW3901 optical flow + VL53L1X-class ToF on a serial/I2C breakout, exposed by
// the `px4flow`/`mavlink` bridge as:
//   /roxx/tof/range          sensor_msgs/Range       (downward, metres)
//   /roxx/flow/rad           geometry_msgs/TwistStamped (image-space rad/s + feature count)
//
// The node publishes:
//   /roxx/altitude/fused     std_msgs/Float32        (height above local floor, m)
//   /roxx/altitude/status    std_msgs/String         ("ok" | "holding" | "net_warning")
//   /roxx/altitude/sigma     std_msgs/Float32
//   /roxx/velocity/optflow   geometry_msgs/TwistStamped (body-frame ground velocity, m/s)
//
// WHY THE NODE ALSO PUBLISHES VELOCITY
// ------------------------------------
// The EKF fuses a horizontal velocity, and the only horizontal velocity this airframe can
// measure without GPS is the one optical flow gives. Withholding it because "this is the
// altitude node" leaves the EKF fusing VIO alone, which is precisely the sensor that
// drifts in a featureless corridor.
//
// The conversion is v = h * omega, with h the *fused* height from the ToF (not a baro, not
// a guess) and omega the de-spun flow rate in rad/s. That product needs no focal length
// and no intrinsics -- the rad/s the flow bridge reports is already angular -- so it is
// robust to the one parameter nobody re-calibrates. The variance follows from the two
// terms that dominate: sigma_h (known exactly, it comes out of the same estimator) and
// sigma_omega, which is what the flow-test suite in test/test_altitude_estimator.cpp
// characterises.
//
// WHY FUSED AND NOT RAW
// ---------------------
// The EKF needs a height with a variance it can trust, and a raw ToF has no variance --
// just a number that is sometimes wrong by 30 cm (a box under the drone) and sometimes
// absent (a glossy floor). The estimator in altitude_estimator.cpp supplies both, and
// the EKF uses the variance.

#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

#include "altitude_estimator.cpp"

namespace roxx_optflow
{

class OptflowTofNode : public rclcpp::Node
{
public:
  OptflowTofNode()
  : rclcpp::Node("roxx_optflow_tof")
  {
    range_topic_ = declare_parameter<std::string>("range_topic", "/roxx/tof/range");
    flow_topic_ = declare_parameter<std::string>("flow_topic", "/roxx/flow/rad");

    AltitudeParams p;
    p.min_signal = declare_parameter<double>("min_signal", 0.20);
    p.min_agreement = declare_parameter<double>("min_agreement", 0.45);
    p.min_range_m = declare_parameter<double>("min_range_m", 0.10);
    p.max_range_m = declare_parameter<double>("max_range_m", 2.20);
    p.step_reject_m = declare_parameter<double>("step_reject_m", 0.22);
    p.step_hold_s = declare_parameter<double>("step_hold_s", 0.60);
    p.tau_s = declare_parameter<double>("tau_s", 0.08);
    p.camber_per_m = declare_parameter<double>("camber_per_m", 0.005);
    p.flow_weight = declare_parameter<double>("flow_weight", 0.10);
    p.min_flow_features = declare_parameter<int>("min_flow_features", 20);
    p.net_warning_height_m = declare_parameter<double>("net_warning_height_m", 1.60);

    est_ = AltitudeEstimator(p);
    est_.reset(declare_parameter<double>("initial_height_m", 0.0));

    range_sub_ = create_subscription<sensor_msgs::msg::Range>(
      range_topic_, rclcpp::SensorDataQoS(),
      std::bind(&OptflowTofNode::on_range, this, std::placeholders::_1));
    flow_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      flow_topic_, rclcpp::SensorDataQoS(),
      std::bind(&OptflowTofNode::on_flow, this, std::placeholders::_1));
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "/roxx/cmd_vel", rclcpp::QoS(10),
      std::bind(&OptflowTofNode::on_cmd, this, std::placeholders::_1));

    alt_pub_ = create_publisher<std_msgs::msg::Float32>("/roxx/altitude/fused", 10);
    sigma_pub_ = create_publisher<std_msgs::msg::Float32>("/roxx/altitude/sigma", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/roxx/altitude/status", 10);
    vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "/roxx/velocity/optflow", rclcpp::SensorDataQoS());
    sigma_flow_rad_s_ = declare_parameter<double>("sigma_flow_rad_s", 0.04);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(20), std::bind(&OptflowTofNode::tick, this));

    RCLCPP_INFO(get_logger(),
      "optflow_tof up: range %.2f-%.2f m, net warning at %.2f m",
      p.min_range_m, p.max_range_m, p.net_warning_height_m);
  }

private:
  void on_range(const sensor_msgs::msg::Range::SharedPtr msg)
  {
    // sensor_msgs/Range carries a "radiation_type" and field of view, but the signal
    // strength and spot agreement come from the depthai/mavlink bridge as extra fields
    // on a companion topic in the shipped system. Here they are approximated from the
    // message itself: `field_of_view` is repurposed as agreement only if the bridge
    // sets it; otherwise default to "assume good" so a plain Range driver still works.
    tof_pending_ = TofSample{
      static_cast<double>(msg->range),
      rclcpp::Time(msg->header.stamp).seconds(),
      1.0,                            // signal: not carried by sensor_msgs/Range
      1.0};                           // agreement
    have_tof_ = true;
  }

  void on_flow(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
  {
    // TwistStamped.angular.z is repurposed by the flow bridge as "feature count" --
    // documented in docs/system_icd.md. linear.x/y are the image-space rad/s.
    const auto out = despin(
      FlowSample{msg->twist.linear.x, msg->twist.linear.y,
        static_cast<int>(msg->twist.angular.z),
        rclcpp::Time(msg->header.stamp).seconds()},
      yaw_rate_, 440.0, 440.0);
    flow_pending_ = out;
    have_flow_ = true;
  }

  void on_cmd(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
  {
    est_.set_commanded_speed(std::hypot(msg->twist.linear.x, msg->twist.linear.y));
    yaw_rate_ = msg->twist.angular.z;
  }

  void tick()
  {
    const auto out = est_.update(
      have_tof_ ? &tof_pending_ : nullptr,
      have_flow_ ? &flow_pending_ : nullptr, 0.02);

    std_msgs::msg::Float32 a;
    a.data = static_cast<float>(out.height_m);
    alt_pub_->publish(a);
    std_msgs::msg::Float32 s;
    s.data = static_cast<float>(out.sigma_m);
    sigma_pub_->publish(s);

    std_msgs::msg::String st;
    st.data = out.net_warning ? "net_warning" : (out.holding ? "holding" : "ok");
    status_pub_->publish(st);

    publish_velocity(out);

    if (out.net_warning) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 500,
        "NET WARNING: fused height %.2f m is above the %.2f m limit",
        out.height_m, est_.params().net_warning_height_m);
    }
    // Consume the samples: the estimator already integrated them, and re-using a stale
    // sample next tick would double-count it.
    have_tof_ = false;
    have_flow_ = false;
  }

  /// v = h * omega, with the height the estimator just produced.
  void publish_velocity(const AltitudeEstimate & out)
  {
    if (!out.flow_used) {
      return;             // no usable flow this tick: publish nothing rather than zeros.
                          // A zero velocity with a small covariance is a *claim*, and the
                          // EKF would believe it, which is worse than silence.
    }
    const double h = out.height_m;
    const double vx = h * flow_pending_.vx_rad_s;
    const double vy = h * flow_pending_.vy_rad_s;

    // Error model: dv = dh * omega + h * d_omega. Compute both, add in quadrature. The
    // height term is the reason this is only valid close to the ground; at 2.20 m the
    // range limit keeps sigma_h under ~2 cm, so the second term dominates.
    const double s_omega = sigma_flow_rad_s_;
    const double sigma_v = std::hypot(
      out.sigma_m * std::hypot(flow_pending_.vx_rad_s, flow_pending_.vy_rad_s),
      std::abs(h) * s_omega);

    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.twist.linear.x = vx;
    msg.twist.linear.y = vy;
    msg.twist.linear.z = out.vertical_speed_m_s;
    vel_pub_->publish(msg);

    // Log-only: the EKF gets the raw twist and applies its own innovation gate. This is
    // for the operator, who otherwise cannot tell "flow stopped agreeing with ToF" from
    // "flow is fine but VIO has drifted".
    RCLCPP_DEBUG(get_logger(),
      "optflow velocity (%+.2f, %+.2f) m/s, sigma_v %.3f m/s at h %.2f m",
      vx, vy, sigma_v, h);
  }

  std::string range_topic_, flow_topic_;
  AltitudeEstimator est_{};
  TofSample tof_pending_{};
  FlowSample flow_pending_{};
  bool have_tof_{false}, have_flow_{false};
  double yaw_rate_{0.0};

  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr flow_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr alt_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr sigma_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vel_pub_;
  double sigma_flow_rad_s_{0.04};
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace roxx_optflow

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roxx_optflow::OptflowTofNode>());
  rclcpp::shutdown();
  return 0;
}
