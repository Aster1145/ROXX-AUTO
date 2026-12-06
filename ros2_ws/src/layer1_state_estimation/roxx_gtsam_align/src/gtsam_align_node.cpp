// roxx_gtsam_align/gtsam_align_node.cpp
//
// The single publisher of `map -> odom`.
//
// This node does three things and refuses to do a fourth:
//
//  * **Collect** ArUco observations (the marker's pose in `odom`) and feed them to
//    AnchorEstimator, which owns the map<-odom transform.
//  * **Lock** the anchor once, when the marker is first seen well, and then publish a
//    *static* map->odom for the rest of the mission (with a slow bounded correction,
//    republished at 1 Hz -- not as a constantly-changing transform).
//  * **Report** the anchor state on `/roxx/gtsam/anchor_status` so the grid extractor
//    knows when it may start freezing its origin.
//
// What it does *not* do: publish any other transform, and in particular it does not
// publish odom->base_link. That is the EKF's job (roxx_state_fusion), and duplicating
// it here is the classic way to get a drone that teleports between two self-consistent
// pose estimates.
//
// WHY A "STATIC" TRANSFORM THAT OCCASIONALLY UPDATES
// -------------------------------------------------
// tf2's static transform broadcast is for transforms that genuinely never change. The
// map->odom offset here *does* change, but by millimetres per second, and republishing
// it on /tf every 100 ms would (a) make every consumer's transform lookup chase a
// moving target and (b) put the whole pose graph's noise onto the map frame. So it is
// published as a normal, low-rate (1 Hz) /tf transform whose value barely moves, and
// consumers cache it via `lookupTransform(..., time_point_zero)` when they need
// stability. The naming "anchor" is the contract: treat it as fixed.

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "roxx_interfaces/msg/landing_target_pose.hpp"
#include "roxx_interfaces/srv/set_origin_anchor.hpp"
#include "roxx_gtsam_align/anchor_estimator.hpp"

namespace roxx_gtsam_align
{

class GtsamAlignNode : public rclcpp::Node
{
public:
  GtsamAlignNode()
  : rclcpp::Node("roxx_gtsam_align")
  {
    AnchorEstimator::Params p;
    p.min_observations = static_cast<std::size_t>(
      declare_parameter<int>("min_observations", 5));
    p.reject_m = declare_parameter<double>("reject_m", 0.25);
    p.reject_rad = declare_parameter<double>("reject_rad", 0.10);
    p.lock_gain = declare_parameter<double>("lock_gain", 0.02);
    p.max_lock_correction_m = declare_parameter<double>("max_lock_correction_m", 0.35);
    p.max_lock_correction_rad =
      declare_parameter<double>("max_lock_correction_rad", 0.15);
    est_ = AnchorEstimator(p);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    target_sub_ = create_subscription<roxx_interfaces::msg::LandingTargetPose>(
      "/roxx/landing/target", rclcpp::QoS(10),
      std::bind(&GtsamAlignNode::on_target, this, std::placeholders::_1));

    // The origin anchor in roxx_marker_detector decides *when* the world may be pinned
    // (it is the node that can see the marker up close and standing still). It then
    // publishes its conclusion here. This node remains the only writer of map->odom, so
    // the decision and the transform are separated on purpose: a decision can be
    // audited, a transform broadcast cannot.
    anchor_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/roxx/origin/anchor", rclcpp::QoS(1).transient_local(),
      std::bind(&GtsamAlignNode::on_anchor_decision, this, std::placeholders::_1));

    anchored_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/roxx/origin/anchored", rclcpp::QoS(1).transient_local());
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/roxx/gtsam/anchor_status", rclcpp::QoS(1).transient_local());

    srv_ = create_service<roxx_interfaces::srv::SetOriginAnchor>(
      "/roxx/origin/set",
      std::bind(&GtsamAlignNode::on_set, this, std::placeholders::_1,
                std::placeholders::_2));

    timer_ = create_wall_timer(
      std::chrono::milliseconds(1000),
      std::bind(&GtsamAlignNode::publish_transform, this));

    RCLCPP_INFO(get_logger(),
      "gtsam_align up: anchor locks after %zu observations, then bounded to %.2f m",
      est_.params().min_observations, est_.params().max_lock_correction_m);
  }

private:
  /// Adopt a locked anchor from the origin-anchor node.
  void on_anchor_decision(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (est_.locked()) {
      return;                      // already pinned; never move the origin mid-mission
    }
    // Feed it in as if it were a marker observation, then lock. This keeps a single
    // code path for "the anchor is the inverse of the marker pose in odom".
    Rigid2 marker_in_odom;
    marker_in_odom.x = -msg->pose.pose.position.x;
    marker_in_odom.y = -msg->pose.pose.position.y;
    const auto & q = msg->pose.pose.orientation;
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    marker_in_odom.yaw = -yaw;
    est_.observe(marker_in_odom);
    // Lock immediately: the anchor node has already applied its own (stricter) gates.
    if (est_.observations() >= 1 && est_.lock()) {
      RCLCPP_INFO(get_logger(),
        "map->odom pinned from /roxx/origin/anchor: (%.3f, %.3f, %.1f deg)",
        est_.estimate().x, est_.estimate().y, est_.estimate().yaw * 180.0 / M_PI);
      publish_transform();
    }
  }

  void on_target(const roxx_interfaces::msg::LandingTargetPose::SharedPtr msg)
  {
    // Only consume observations good enough to define (or correct) the world. A
    // foreshortened marker at 6 m has several centimetres of PnP error, and the anchor
    // its error would become is the systematic offset of every tag in the mission.
    if (!msg->valid_for_origin_anchor && !msg->valid_for_landing) {
      return;
    }
    if (!msg->header.frame_id.empty() && msg->header.frame_id != "odom") {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "LandingTargetPose arrived in frame '%s'; this node requires 'odom' "
        "(a 'map' pose here would be circular -- see the .msg definition)",
        msg->header.frame_id.c_str());
      return;
    }
    // The marker's pose in *odom*. The target publisher is responsible for having
    // applied odom->base_link and the camera extrinsic; this node only consumes the
    // result, so there is exactly one place where that chain can be wrong.
    Rigid2 marker_in_odom;
    marker_in_odom.x = msg->pose.position.x;
    marker_in_odom.y = msg->pose.position.y;
    const auto & q = msg->pose.orientation;
    marker_in_odom.yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

    const bool accepted = est_.observe(marker_in_odom);
    if (!accepted && !est_.locked()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "marker observation rejected as an outlier (%zu rejected so far)",
        est_.rejected());
    }

    if (!est_.locked() && est_.observations() >= est_.params().min_observations) {
      if (est_.lock()) {
        RCLCPP_INFO(get_logger(),
          "ANCHOR LOCKED from %zu observations: map->odom = (%.3f, %.3f, %.1f deg). "
          "map now has the ArUco marker at (0,0,0).",
          est_.observations(), est_.estimate().x, est_.estimate().y,
          est_.estimate().yaw * 180.0 / M_PI);
        std_msgs::msg::Bool b;
        b.data = true;
        anchored_pub_->publish(b);
        publish_transform();
        publish_status();
      }
    }
  }

  void publish_transform()
  {
    if (!est_.locked()) {
      publish_status();
      return;
    }
    const Rigid2 & t = est_.estimate();
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = "map";
    tf.child_frame_id = "odom";
    tf.transform.translation.x = t.x;
    tf.transform.translation.y = t.y;
    tf.transform.translation.z = 0.0;
    tf.transform.rotation.z = std::sin(t.yaw * 0.5);
    tf.transform.rotation.w = std::cos(t.yaw * 0.5);
    tf_broadcaster_->sendTransform(tf);
    publish_status();
  }

  void publish_status()
  {
    std_msgs::msg::String m;
    m.data = est_.locked() ?
      "locked" : (est_.observations() == 0 ? "waiting" : "converging");
    status_pub_->publish(m);
  }

  void on_set(
    const std::shared_ptr<roxx_interfaces::srv::SetOriginAnchor::Request> req,
    std::shared_ptr<roxx_interfaces::srv::SetOriginAnchor::Response> res)
  {
    if (est_.locked()) {
      res->success = false;
      res->message = "anchor already locked; the map origin is frozen for the mission";
      return;
    }
    if (est_.observations() < est_.params().min_observations) {
      res->success = false;
      res->message = "not enough marker observations yet (" +
        std::to_string(est_.observations()) + "/" +
        std::to_string(est_.params().min_observations) + ")";
      return;
    }
    res->success = est_.lock();
    if (res->success) {
      const Rigid2 & t = est_.estimate();
      res->applied_pose.position.x = t.x;
      res->applied_pose.position.y = t.y;
      res->applied_pose.orientation.z = std::sin(t.yaw * 0.5);
      res->applied_pose.orientation.w = std::cos(t.yaw * 0.5);
      res->message = "locked from '" + req->mode + "'";
    } else {
      res->message = "lock refused";
    }
  }

  AnchorEstimator est_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<roxx_interfaces::msg::LandingTargetPose>::SharedPtr target_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    anchor_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr anchored_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<roxx_interfaces::srv::SetOriginAnchor>::SharedPtr srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace roxx_gtsam_align

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roxx_gtsam_align::GtsamAlignNode>());
  rclcpp::shutdown();
  return 0;
}
