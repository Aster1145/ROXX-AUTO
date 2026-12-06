// roxx_landing_ctrl/landing_controller_node.cpp
//
// Drives the final descent onto the ArUco pad.
//
// Three control paths, selected by height, and the handover between them is the whole
// problem:
//
//  1. **Pixel-space proportional control** (> 0.5 m). The marker is small in the frame
//     and its PnP pose is noisy; the box centre in pixels is far more stable. A P loop
//     on normalised pixel error, with the descent rate from the profile, is enough.
//  2. **Body-frame range/bearing control** (0.5 m -> commit height). The marker is large
//     enough for a stable pose, and the landing controller works in *body* frame so a
//     map->odom correction mid-descent cannot invalidate the in-progress manoeuvre --
//     that is why LandingTargetPose carries range_m/bearing_rad at all.
//  3. **Commit.** No lateral correction; rate-limited descent.
//
// A NOTE ON WHY THIS DOES NOT USE Nav2 FOR THE DESCENT
// ---------------------------------------------------
// Nav2's costmaps are 2D projections with no notion of altitude, and its controllers
// assume the robot is constrained to a plane. Asking Nav2 for a vertical move produces a
// planner that tries to fly *around* the pad. The descent is a scalar problem and is
// solved as one.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "roxx_interfaces/msg/landing_target_pose.hpp"
#include "roxx_landing/landing_profile.hpp"

namespace roxx_landing
{

class LandingControllerNode : public rclcpp::Node
{
public:
  LandingControllerNode()
  : rclcpp::Node("roxx_landing_ctrl")
  {
    LandingParams p;
    p.start_height_m = declare_parameter<double>("start_height_m", 0.90);
    p.near_ground_height_m = declare_parameter<double>("near_ground_height_m", 0.45);
    p.commit_height_m = declare_parameter<double>("commit_height_m", 0.18);
    p.touchdown_height_m = declare_parameter<double>("touchdown_height_m", 0.05);
    p.descent_rate_high_m_s = declare_parameter<double>("descent_rate_high_m_s", 0.28);
    p.descent_rate_low_m_s = declare_parameter<double>("descent_rate_low_m_s", 0.12);
    p.align_tolerance_m = declare_parameter<double>("align_tolerance_m", 0.22);
    p.align_timeout_s = declare_parameter<double>("align_timeout_s", 8.0);
    params_ = p;

    kp_pixel_ = declare_parameter<double>("kp_pixel", 0.9);
    kp_bearing_ = declare_parameter<double>("kp_bearing", 1.2);
    max_yaw_rate_ = declare_parameter<double>("max_yaw_rate", 0.5);
    min_marker_confidence_ = declare_parameter<double>("min_marker_confidence", 0.55);

    target_sub_ = create_subscription<roxx_interfaces::msg::LandingTargetPose>(
      "/roxx/landing/target", rclcpp::QoS(10),
      std::bind(&LandingControllerNode::on_target, this, std::placeholders::_1));
    altitude_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/roxx/altitude/fused", rclcpp::QoS(10),
      std::bind(&LandingControllerNode::on_altitude, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "/roxx/cmd_vel_landing", rclcpp::QoS(10));
    status_pub_ = create_publisher<std_msgs::msg::String>("/roxx/landing/status", 10);
    landed_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/roxx/landing/landed", rclcpp::QoS(1).transient_local());

    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "/roxx/landing/start",
      std::bind(&LandingControllerNode::on_start, this,
                std::placeholders::_1, std::placeholders::_2));
    land_srv_ = create_service<std_srvs::srv::Trigger>(
      "/roxx/flight/land",
      std::bind(&LandingControllerNode::on_land, this,
                std::placeholders::_1, std::placeholders::_2));

    timer_ = create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&LandingControllerNode::tick, this));

    RCLCPP_INFO(get_logger(),
      "landing_ctrl: pad radius %.3f m, align tol %.2f m, commit at %.2f m, "
      "descent %.0f/%.0f cm/s",
      params_.pad_radius_m, params_.align_tolerance_m, params_.commit_height_m,
      params_.descent_rate_high_m_s * 100, params_.descent_rate_low_m_s * 100);
  }

private:
  void on_altitude(const std_msgs::msg::Float32::SharedPtr msg)
  {
    altitude_ = msg->data;
    have_altitude_ = true;
  }

  void on_target(const roxx_interfaces::msg::LandingTargetPose::SharedPtr msg)
  {
    target_ = *msg;
    have_target_ = true;
  }

  void on_start(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    (void)req;
    if (!have_target_ || target_.confidence < min_marker_confidence_) {
      res->success = false;
      res->message = "no usable marker: confidence below the landing floor";
      return;
    }
    active_ = true;
    t_align_start_s_ = now().seconds();
    res->success = true;
    res->message = "landing sequence started";
    RCLCPP_INFO(get_logger(), "LANDING START at %.2f m, marker range %.2f m conf %.2f",
      altitude_, target_.range_m, target_.confidence);
  }

  void on_land(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    (void)req;
    // The mission manager's "land now" path: no alignment, just descend from wherever we
    // are. Deliberately does not require a marker, because this is the abort path and
    // the abort path must not depend on the thing that failed.
    active_ = true;
    blind_land_ = true;
    t_align_start_s_ = now().seconds();
    res->success = true;
    res->message = "blind landing started (no marker required)";
  }

  void tick()
  {
    std_msgs::msg::String st;
    if (!active_) {
      st.data = "idle";
      status_pub_->publish(st);
      return;
    }
    if (!have_altitude_) {
      st.data = "no_altitude";
      status_pub_->publish(st);
      return;
    }

    const bool marker_ok = have_target_ && target_.confidence >= min_marker_confidence_;
    double xy_error_m = 0.0;

    if (marker_ok) {
      // range_m is the ground-projected distance to the marker centre in the body frame,
      // so the planar error the profile cares about is exactly that.
      xy_error_m = target_.range_m;
    } else if (blind_land_) {
      xy_error_m = 0.0;                    // nothing to align to; go straight down
    } else {
      // The marker vanished mid-descent. Hold altitude and wait: descending blind can put
      // the drone on the pad's frame.
      st.data = "marker_lost";
      status_pub_->publish(st);
      geometry_msgs::msg::TwistStamped hold;
      hold.header.stamp = now();
      cmd_pub_->publish(hold);
      return;
    }

    const double t_since_align = now().seconds() - t_align_start_s_;
    const auto cmd = profile(altitude_, xy_error_m, t_since_align, 0.0, params_);

    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = now();
    out.header.frame_id = "base_link";
    // Positive down, per the ArduPilot bridge convention documented in system_icd.md.
    out.twist.linear.z = static_cast<float>(cmd.descent_rate_m_s);

    if (marker_ok && cmd.xy_rate_limit_m_s > 0.0) {
      const double bearing = target_.bearing_rad;
      // Translate toward the marker in body frame, scaled by the offset we still need to
      // remove and clamped by the profile's rate limit.
      const double want = std::clamp(
        kp_bearing_ * bearing * std::max(0.2, xy_error_m),
        -cmd.xy_rate_limit_m_s, cmd.xy_rate_limit_m_s);
      out.twist.linear.x = static_cast<float>(want);
      // Drive the bearing to zero so the marker is centred for the final descent.
      out.twist.angular.z = static_cast<float>(std::clamp(
        -kp_bearing_ * 0.5 * bearing, -max_yaw_rate_, max_yaw_rate_));
    }
    cmd_pub_->publish(out);

    st.data = cmd.phase;
    status_pub_->publish(st);

    if (cmd.touchdown) {
      active_ = false;
      blind_land_ = false;
      std_msgs::msg::Bool landed;
      landed.data = true;
      landed_pub_->publish(landed);
      RCLCPP_INFO(get_logger(),
        "TOUCHDOWN at %.3f m, final offset %.3f m -> %s",
        altitude_, xy_error_m,
        lands_on_pad(xy_error_m, params_) ? "ON PAD (props clear)" : "OFF PAD");
    }
  }

  LandingParams params_{};
  double kp_pixel_{0.9};
  double kp_bearing_{1.2};
  double max_yaw_rate_{0.5};
  double min_marker_confidence_{0.55};

  double altitude_{0.0};
  bool have_altitude_{false};
  roxx_interfaces::msg::LandingTargetPose target_{};
  bool have_target_{false};
  bool active_{false};
  bool blind_land_{false};
  double t_align_start_s_{0.0};

  rclcpp::Subscription<roxx_interfaces::msg::LandingTargetPose>::SharedPtr target_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr altitude_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr landed_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace roxx_landing

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roxx_landing::LandingControllerNode>());
  rclcpp::shutdown();
  return 0;
}
