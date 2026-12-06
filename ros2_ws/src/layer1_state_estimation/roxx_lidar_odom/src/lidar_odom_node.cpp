// roxx_lidar_odom/lidar_odom_node.cpp
//
// Publishes a 2D scan-match pose and, more importantly, a *quality* signal that the
// state fusion uses as a second opinion on VIO health.
//
// THREE OUTPUTS, AND WHY EACH EXISTS
// ----------------------------------
// 1. `/roxx/lidar_odom/pose` (PoseWithCovarianceStamped, odom frame).
//    A slow, absolute-ish correction. Used by the EKF at low weight.
// 2. `/roxx/lidar_odom/quality` (Float32, 0..1).
//    How well the scan matched the accumulated local map. This is the signal that
//    actually matters: a sudden drop means the world changed (someone walked in) or
//    the pose is wrong. Either way the EKF should widen its gates and the mission
//    manager should not trust a tag placed in the next second.
// 3. `/roxx/lidar_odom/observability` (Float32MultiArray, [x, y, yaw]).
//    Which axes the current scan can actually see. In a 1 m corridor the across-axis
//    is blind, and publishing that lets the fusion drop the across-axis update
//    instead of absorbing a confident lie.

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "roxx_lidar_odom/scan_matcher.hpp"

using roxx_lidar_odom::MatchParams;
using roxx_lidar_odom::Point2;
using roxx_lidar_odom::Pose2;
using roxx_lidar_odom::ScoreGrid;

namespace roxx_lidar_odom
{

class LidarOdomNode : public rclcpp::Node
{
public:
  LidarOdomNode()
  : rclcpp::Node("roxx_lidar_odom")
  {
    map_extent_m_ = declare_parameter<double>("map_extent_m", 12.0);
    map_resolution_m_ = declare_parameter<double>("map_resolution_m", 0.05);
    min_range_m_ = declare_parameter<double>("min_range_m", 0.20);
    max_range_m_ = declare_parameter<double>("max_range_m", 8.0);
    max_scan_points_ = declare_parameter<int>("max_scan_points", 360);
    keyframe_translation_m_ = declare_parameter<double>("keyframe_translation_m", 0.10);
    keyframe_rotation_rad_ = declare_parameter<double>("keyframe_rotation_rad", 0.087);

    params_.lin_search_m = declare_parameter<double>("lin_search_m", 0.30);
    params_.ang_search_rad = declare_parameter<double>("ang_search_rad", 0.10);
    params_.observability_threshold =
      declare_parameter<double>("observability_threshold", 0.35);

    const int n = static_cast<int>(map_extent_m_ / map_resolution_m_);
    grid_ = std::make_unique<ScoreGrid>(
      -map_extent_m_ / 2.0, -map_extent_m_ / 2.0, map_resolution_m_, n, n);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/roxx/lidar/scan_filtered", rclcpp::SensorDataQoS(),
      std::bind(&LidarOdomNode::on_scan, this, std::placeholders::_1));

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/roxx/lidar_odom/pose", rclcpp::QoS(10));
    quality_pub_ = create_publisher<std_msgs::msg::Float32>(
      "/roxx/lidar_odom/quality", rclcpp::QoS(10));
    obs_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(
      "/roxx/lidar_odom/observability", rclcpp::QoS(10));
    map_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
      "/roxx/lidar_odom/map_points", rclcpp::QoS(1).transient_local());

    RCLCPP_INFO(get_logger(),
      "lidar_odom: %.1f m map at %.2f m, ranges %.2f-%.2f m, obs threshold %.2f",
      map_extent_m_, map_resolution_m_, min_range_m_, max_range_m_,
      params_.observability_threshold);
  }

private:
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    // ---- 1. polar -> cartesian, in the LIDAR frame -----------------------
    std::vector<Point2> pts;
    pts.reserve(scan->ranges.size());
    const std::size_t stride = std::max<std::size_t>(
      1, scan->ranges.size() / static_cast<std::size_t>(std::max(1, max_scan_points_)));
    for (std::size_t i = 0; i < scan->ranges.size(); i += stride) {
      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r < min_range_m_ || r > max_range_m_) {
        continue;
      }
      const double a = scan->angle_min +
        static_cast<double>(i) * scan->angle_increment;
      pts.push_back(Point2{r * std::cos(a), r * std::sin(a)});
    }
    if (pts.size() < 30) {
      // Not enough of a scan to say anything. Publishing a bad match here would
      // poison the EKF at exactly the moment it is least able to check.
      publish_quality(0.0f);
      return;
    }

    // ---- 2. prior from the motion model ---------------------------------
    // The prior is the last matched pose advanced by the *odometry delta*, not the
    // last pose held constant. Holding it constant makes the search window work
    // twice as hard at 5.5 Hz and 0.45 m/s.
    Pose2 prior = last_pose_;
    if (have_last_) {
      prior = predict_prior();
      // Shift the history so the *next* prior uses this pair of poses.
      prev_pose_ = last_pose_;
    }

    // ---- 3. match --------------------------------------------------------
    const auto res = match(pts, *grid_, prior, params_);

    if (!res.converged) {
      // Do not integrate the map, do not publish a pose. Report low quality so the
      // fusion widens its gates.
      publish_quality(static_cast<float>(std::min(1.0, res.score / 100.0) * 0.5));
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "scan did not converge (score %.1f at prior, best %.1f)", res.score_at_prior,
        res.score);
      last_pose_ = prior;
      return;
    }

    last_pose_ = res.pose;
    have_last_ = true;

    // ---- 4. integrate into the local map ---------------------------------
    // Only keyframes, and only if the pose is not in a degenerate direction, so the
    // map does not smear when the matcher is guessing across a corridor.
    const double moved = std::hypot(res.pose.x - last_kf_.x, res.pose.y - last_kf_.y);
    const double turned = std::abs(Pose2::normalize_angle(res.pose.yaw - last_kf_.yaw));
    const bool lateral_ok = res.obs_x > params_.observability_threshold ||
      res.obs_y > params_.observability_threshold;
    if (!have_kf_ ||
      (moved > keyframe_translation_m_ && lateral_ok) ||
      turned > keyframe_rotation_rad_)
    {
      integrate(pts, res.pose);
      last_kf_ = res.pose;
      have_kf_ = true;
    }

    // ---- 5. publish ------------------------------------------------------
    geometry_msgs::msg::PoseWithCovarianceStamped out;
    out.header.stamp = scan->header.stamp;
    out.header.frame_id = "odom";
    out.pose.pose.position.x = res.pose.x;
    out.pose.pose.position.y = res.pose.y;
    out.pose.pose.orientation.z = std::sin(res.pose.yaw * 0.5);
    out.pose.pose.orientation.w = std::cos(res.pose.yaw * 0.5);

    // Covariance is *derived from observability*, so a blind axis gets a huge
    // variance and the EKF consequently ignores it. This is the whole point of
    // computing observability at all.
    const double var_xy = 0.0025;                          // 5 cm nominal
    out.pose.covariance[0] = res.obs_x > params_.observability_threshold ?
      var_xy / std::max(0.1, res.obs_x) : 1.0;             // blind => 1 m sigma
    out.pose.covariance[7] = res.obs_y > params_.observability_threshold ?
      var_xy / std::max(0.1, res.obs_y) : 1.0;
    out.pose.covariance[35] = res.obs_yaw > params_.observability_threshold ?
      0.0004 / std::max(0.1, res.obs_yaw) : 0.25;
    pose_pub_->publish(out);

    publish_quality(static_cast<float>(std::min(1.0, res.score / 100.0)));

    std_msgs::msg::Float32MultiArray obs;
    obs.data = {
      static_cast<float>(res.obs_x), static_cast<float>(res.obs_y),
      static_cast<float>(res.obs_yaw)};
    obs_pub_->publish(obs);
  }

  Pose2 predict_prior()
  {
    // Constant-velocity in the scan frame: extrapolate one scan period using the
    // last *two* matched poses. At 5.5 Hz and 0.45 m/s that is 8 cm, well inside the
    // 30 cm search window even if the drone doubles its speed.
    return Pose2{
      last_pose_.x + (last_pose_.x - prev_pose_.x),
      last_pose_.y + (last_pose_.y - prev_pose_.y),
      Pose2::normalize_angle(last_pose_.yaw + (last_pose_.yaw - prev_pose_.yaw))};
  }

  void integrate(const std::vector<Point2> & pts, const Pose2 & pose)
  {
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    for (const auto & p : pts) {
      grid_->add_hit(pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y);
    }
    publish_map();
  }

  void publish_map()
  {
    // The map, for the GCS debug view. Not used for anything that scores.
    geometry_msgs::msg::PoseArray arr;
    arr.header.stamp = now();
    arr.header.frame_id = "odom";
    const double res = grid_->resolution();
    const int w = grid_->width(), h = grid_->height();
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        if (grid_->at(x, y) > 40) {
          geometry_msgs::msg::Pose p;
          p.position.x = (x + 0.5) * res - (w * res / 2.0);
          p.position.y = (y + 0.5) * res - (h * res / 2.0);
          p.orientation.w = 1.0;
          arr.poses.push_back(p);
        }
      }
    }
    map_pub_->publish(arr);
  }

  void publish_quality(float q)
  {
    std_msgs::msg::Float32 m;
    m.data = q;
    quality_pub_->publish(m);
  }

  double map_extent_m_{12.0}, map_resolution_m_{0.05};
  double min_range_m_{0.20}, max_range_m_{8.0};
  int max_scan_points_{360};
  double keyframe_translation_m_{0.10}, keyframe_rotation_rad_{0.087};

  MatchParams params_;
  std::unique_ptr<ScoreGrid> grid_;

  bool have_last_{false}, have_kf_{false};
  Pose2 last_pose_{}, prev_pose_{}, last_kf_{};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr quality_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr obs_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr map_pub_;
};

}  // namespace roxx_lidar_odom

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roxx_lidar_odom::LidarOdomNode>());
  rclcpp::shutdown();
  return 0;
}
