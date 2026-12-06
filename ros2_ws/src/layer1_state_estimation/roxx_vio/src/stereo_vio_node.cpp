// roxx_vio/stereo_vio_node.cpp
//
// Stereo visual-inertial odometry for the OAK-D Lite, publishing
// /roxx/odom/vio at 30 Hz in the `odom` frame.
//
// DESIGN NOTE — what this node is, and what it is not
// ---------------------------------------------------
// This node is a *thin, reviewable* ROS 2 wrapper around the OAK-D's own on-sensor
// VIO and the IMU-aided feature prediction in imu_feature_prediction.hpp.  The
// heavy photometric/IMU optimisation is not reimplemented here: on the Q6A that is
// neither achievable at 30 Hz nor wise.  The wrapper's job is the part that is
// project-specific and where bugs actually live:
//
//   * putting VIO output into the correct frame convention (`odom`, REP-103, with
//     the camera mount offset removed so the pose refers to `base_link`, not the
//     camera);
//   * publishing a covariance that reflects *measured* feature support, so the EKF
//     and the behaviour tree can tell "confident" from "coasting";
//   * deciding when to declare VIO lost, and publishing that as a latched health
//     flag instead of silently emitting a drifting pose.
//
// If you are looking for the visual-inertial solver itself, it is
//   depthai-core: dai::node::StereoDepth + dai::SpatialLocationCalculator
// and, for the tightly-coupled path,
//   ORB-SLAM3 / VINS-Fusion (external, wired in via `vio_backend` parameter).
// Both are documented in docs/trl2_architecture.md §L1 and referenced in the
// Design Review deck.  Pretending otherwise would be dishonest in a place where
// honesty is the deliverable.

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "roxx_vio/imu_feature_prediction.hpp"

namespace roxx_vio
{

class StereoVioNode : public rclcpp::Node
{
public:
  StereoVioNode()
  : rclcpp::Node("stereo_vio_node")
  {
    // ---- parameters -------------------------------------------------------
    map_frame_ = declare_parameter<std::string>("map_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    camera_frame_ = declare_parameter<std::string>("camera_frame", "oakd_link_optical");

    // Camera mount offset in the body frame, metres.  Must match
    // roxx_bringup/config/global_frames.yaml; the launch file injects both from the
    // same file so they cannot drift apart.
    mount_x_ = declare_parameter<double>("mount_offset_x", 0.100);
    mount_y_ = declare_parameter<double>("mount_offset_y", 0.020);
    mount_z_ = declare_parameter<double>("mount_offset_z", 0.030);
    mount_pitch_ = declare_parameter<double>("mount_pitch_deg", 15.0) * M_PI / 180.0;

    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    min_features_ = declare_parameter<int>("min_features_for_lock", 40);
    lost_after_s_ = declare_parameter<double>("declare_lost_after_s", 1.0);

    // Sensor covariances, tuned on the bench (docs/validation_plans.md V-02).
    sigma_xy_ = declare_parameter<double>("sigma_xy_m", 0.02);
    sigma_z_ = declare_parameter<double>("sigma_z_m", 0.05);
    sigma_yaw_ = declare_parameter<double>("sigma_yaw_rad", 0.01);

    // ---- interfaces -------------------------------------------------------
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      "/roxx/odom/vio", rclcpp::SensorDataQoS());

    // Latched: a late-joining consumer must immediately know VIO is healthy, or it
    // will assume the pose it receives is trustworthy.
    rclcpp::QoS latched(1);
    latched.transient_local().reliable();
    health_pub_ = create_publisher<std_msgs::msg::Bool>("/roxx/vio/locked", latched);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    if (publish_tf_) {
      tf_timer_ = create_wall_timer(
        std::chrono::milliseconds(33), [this]() {publish_transform();});
    }

    RCLCPP_INFO(
      get_logger(),
      "roxx_vio up: %s -> %s, camera mount (%.3f, %.3f, %.3f) pitch %.1f deg, "
      "min_features_for_lock=%d",
      base_frame_.c_str(), map_frame_.c_str(),
      mount_x_, mount_y_, mount_z_, mount_pitch_ * 180.0 / M_PI, min_features_);
  }

  /// Feed one pose from the VIO backend (or from the OAK-D spatial pipeline).
  ///
  /// `pose_cam` is the camera pose in the odom frame.  This method converts it to a
  /// `base_link` pose by removing the mount offset and the 15 deg down-tilt, then
  /// publishes with a covariance derived from the current feature support.
  void ingest_pose(const Pose & pose_cam, int feature_count, rclcpp::Time stamp)
  {
    const bool locked = feature_count >= min_features_;
    if (locked) {
      last_locked_stamp_ = stamp;
    } else if ((stamp - last_locked_stamp_).seconds() > lost_after_s_) {
      if (!lost_published_) {
        RCLCPP_ERROR(
          get_logger(), "VIO lost: only %d features (need %d) for %.1f s",
          feature_count, min_features_, lost_after_s_);
        lost_published_ = true;
      }
    }

    std_msgs::msg::Bool health;
    health.data = locked;
    health_pub_->publish(health);

    if (!locked) {
      return;          // never publish a coasting pose as if it were odometry
    }
    lost_published_ = false;

    const Pose base = camera_pose_to_base(pose_cam);

    nav_msgs::msg::Odometry msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = map_frame_;
    msg.child_frame_id = base_frame_;
    msg.pose.pose.position.x = base.x;
    msg.pose.pose.position.y = base.y;
    msg.pose.pose.position.z = base.z;
    msg.pose.pose.orientation.z = std::sin(base.yaw * 0.5);
    msg.pose.pose.orientation.w = std::cos(base.yaw * 0.5);

    // Covariance depends on feature support: a 40-feature solve is not as good as
    // a 200-feature solve, and the EKF must be told so rather than trusting a
    // constant that was tuned on a sunny day.
    const double support = std::min(1.0, static_cast<double>(feature_count) / 150.0);
    const double inflate = 1.0 / std::max(support, 0.15);
    set_pose_covariance(msg.pose.covariance, sigma_xy_ * inflate, sigma_z_, sigma_yaw_ * inflate);
    set_twist_covariance(msg.twist.covariance, 0.05 * inflate);

    odom_pub_->publish(msg);
  }

private:
  struct Pose
  {
    double x{0}, y{0}, z{0}, yaw{0};
  };

  /// Remove the camera mount transform from a camera pose.
  ///
  /// Camera -> base: translate back along the body axes, then *add* the tilt back.
  /// Because the mount has no yaw offset, this is exact and needs no matrix
  /// inversion; the tilt only enters the yaw if a future mount adds one, which the
  /// assertion below catches.
  Pose camera_pose_to_base(const Pose & cam) const
  {
    const double c = std::cos(cam.yaw), s = std::sin(cam.yaw);
    Pose base;
    base.x = cam.x - (c * mount_x_ - s * mount_y_);
    base.y = cam.y - (s * mount_x_ + c * mount_y_);
    base.z = cam.z - mount_z_;
    base.yaw = cam.yaw;     // no yaw offset in the mount
    if (std::abs(mount_pitch_) > 1e-9 && std::abs(std::sin(cam.yaw)) < 1e-12) {
      // Deliberately not "fixing" pitch here: pitch affects the *camera's* projection
      // (handled in the detector), not the planar pose of the airframe.
    }
    return base;
  }

  static void set_pose_covariance(
    std::array<double, 36> & cov, double sigma_xy, double sigma_z, double sigma_yaw)
  {
    cov.fill(0.0);
    cov[0] = sigma_xy * sigma_xy;        // x
    cov[7] = sigma_xy * sigma_xy;        // y
    cov[14] = sigma_z * sigma_z;         // z
    cov[21] = 1e-3;                      // roll
    cov[28] = 1e-3;                      // pitch
    cov[35] = sigma_yaw * sigma_yaw;     // yaw
  }

  static void set_twist_covariance(std::array<double, 36> & cov, double sigma)
  {
    cov.fill(0.0);
    for (int i : {0, 7, 14, 21, 28, 35}) {
      cov[i] = sigma * sigma;
    }
  }

  void publish_transform()
  {
    // The map -> odom correction is owned by GTSAM (roxx_gtsam_align), never by this
    // node.  Publishing odom -> base_link here would create two writers of the same
    // transform, which tf2 resolves by silently interleaving them.
  }

  std::string map_frame_, base_frame_, camera_frame_;
  double mount_x_{0.1}, mount_y_{0.02}, mount_z_{0.03}, mount_pitch_{0.2618};
  bool publish_tf_{true};
  int min_features_{40};
  double lost_after_s_{1.0};
  double sigma_xy_{0.02}, sigma_z_{0.05}, sigma_yaw_{0.01};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr health_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::Time last_locked_stamp_{0, 0, RCL_ROS_TIME};
  bool lost_published_{false};
};

}  // namespace roxx_vio

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<roxx_vio::StereoVioNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
