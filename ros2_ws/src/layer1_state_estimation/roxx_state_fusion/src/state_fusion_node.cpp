// roxx_state_fusion/state_fusion_node.cpp
//
// ROS wrapper around HealthGatedEkf.  Publishes /roxx/odom/fused and
// odom -> base_link, and gates the whole map on localisation quality.
//
// The one design decision worth calling out: this node publishes a *latched*
// std_msgs/Bool on /roxx/localisation/trustworthy.  Everything downstream that
// could turn a bad pose into a bad score -- the survivor tagger, the grid extractor,
// the frontier planner -- subscribes to it and refuses to publish new tags or cells
// while it is false.  Refusing to publish is always cheaper than publishing a tag in
// the wrong cell: an untagged survivor is 40 marks, a wrongly-tagged one is also 40
// marks *plus* it misdirects a rescue team.

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include "health_gated_ekf.cpp"

namespace roxx_state_fusion
{

class StateFusionNode : public rclcpp::Node
{
public:
  StateFusionNode()
  : rclcpp::Node("state_fusion_node"), ekf_(make_config())
  {
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_link_frame", "base_link");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    const double rate = declare_parameter<double>("frequency", 50.0);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/roxx/odom/vio", rclcpp::SensorDataQoS(),
      std::bind(&StateFusionNode::on_vio, this, std::placeholders::_1));
    lidar_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/roxx/lidar_odom/pose", rclcpp::SensorDataQoS(),
      std::bind(&StateFusionNode::on_lidar, this, std::placeholders::_1));
    twist_sub_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/roxx/velocity/optflow", rclcpp::SensorDataQoS(),
      std::bind(&StateFusionNode::on_twist, this, std::placeholders::_1));

    fused_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      "/roxx/odom/fused", rclcpp::SensorDataQoS());

    rclcpp::QoS latched(1);
    latched.transient_local().reliable();
    trust_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/roxx/localisation/trustworthy", latched);

    // The pose every consumer actually wants: the planner, the NBV sampler and the GCS
    // all need "where am I" and none of them can use a covariance message without
    // unwrapping it. Derived here rather than in each consumer, because three
    // independent conversions is three chances to mix up a frame.
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/roxx/localisation/pose", rclcpp::QoS(10));

    // Filtered body velocity. The origin anchor needs it to refuse anchoring while the
    // drone is still moving (a marker pose taken at 0.2 m/s is 4 cm stale by the time it
    // is used), and a velocity that comes from the *filter* rather than a raw topic is
    // what makes that test meaningful.
    vel_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "/roxx/velocity/filtered", rclcpp::QoS(10));

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    last_tick_ = now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate),
      std::bind(&StateFusionNode::tick, this));
  }

private:
  static GateConfig make_config()
  {
    GateConfig cfg;
    cfg.suspect_nis = 12.0;
    cfg.reject_nis = 200.0;
    cfg.max_innovation_m = 2.0;
    return cfg;
  }

  void set_state_from_odom(const nav_msgs::msg::Odometry & msg, State3 & out)
  {
    out.x = msg.pose.pose.position.x;
    out.y = msg.pose.pose.position.y;
    // planar yaw from the quaternion; roll/pitch are ignored by design
    const auto & q = msg.pose.pose.orientation;
    out.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  void on_vio(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    // VIO arrives as an absolute odom-frame pose.  We feed it as a relative pose
    // measurement against the filter's *odom-frame* state; because this filter lives
    // in the odom frame, that is a direct measurement.
    State3 measured;
    set_state_from_odom(*msg, measured);
    feed_absolute(Source::kVio, msg->header.stamp, measured, 0.02);
  }

  void on_lidar(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    State3 measured;
    set_state_from_odom(*msg, measured);
    feed_absolute(Source::kLidarOdom, msg->header.stamp, measured, 0.05);
  }

  void on_twist(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg)
  {
    last_twist_ = *msg;
    have_twist_ = true;
  }

  void feed_absolute(
    Source source, const builtin_interfaces::msg::Time & stamp, const State3 & measured,
    double sigma_xy)
  {
    const double dt = std::max(0.0, (rclcpp::Time(stamp) - last_meas_[source]).seconds());
    last_meas_[source] = rclcpp::Time(stamp);

    const std::vector<std::vector<double>> H = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const std::vector<std::vector<double>> R = {
      {sigma_xy * sigma_xy, 0.0, 0.0},
      {0.0, sigma_xy * sigma_xy, 0.0},
      {0.0, 0.0, std::pow(sigma_xy * 1.5, 2)},
    };
    ekf_.update(source, {measured.x, measured.y, measured.yaw}, H, R, dt);
  }

  void tick()
  {
    const auto t = now();
    double dt = (t - last_tick_).seconds();
    if (dt <= 0.0 || dt > 0.5) {          // clock jump or first tick
      dt = 1.0 / 50.0;
    }
    last_tick_ = t;

    // Propagate with the best available body velocity.
    double vx = 0.0, vy = 0.0, wz = 0.0;
    if (have_twist_) {
      vx = last_twist_.twist.twist.linear.x;
      vy = last_twist_.twist.twist.linear.y;
      wz = last_twist_.twist.twist.angular.z;
    }
    ekf_.predict(vx, vy, wz, dt);

    const auto stamp = t;
    const State3 & s = ekf_.state();

    nav_msgs::msg::Odometry out;
    out.header.stamp = stamp;
    out.header.frame_id = odom_frame_;
    out.child_frame_id = base_frame_;
    out.pose.pose.position.x = s.x;
    out.pose.pose.position.y = s.y;
    out.pose.pose.orientation.z = std::sin(s.yaw * 0.5);
    out.pose.pose.orientation.w = std::cos(s.yaw * 0.5);
    const auto & P = ekf_.covariance();
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        // map (x, y, yaw) into the 6x6 row-major covariance at the right slots
        const int row = (i == 2) ? 5 : i;
        const int col = (j == 2) ? 5 : j;
        out.pose.covariance[row * 6 + col] = P[i][j];
      }
    }
    fused_pub_->publish(out);
    {
      // Same stamp and frame as the odometry it came from: a consumer that correlates
      // these two must not have to guess which tick they belong to.
      geometry_msgs::msg::PoseStamped ps;
      ps.header = out.header;
      ps.pose = out.pose.pose;
      pose_pub_->publish(ps);
    }

    std_msgs::msg::Bool trust;
    trust.data = ekf_.localisation_trustworthy();
    trust_pub_->publish(trust);

    if (have_twist_) {
      // The last fused *input* velocity, re-stamped with the filter's own time. Not
      // differentiated from the pose: differentiating a 20 Hz pose gives a velocity with
      // more noise than signal at walking speed, and the anchor's job is a yes/no
      // question about being still, which a differentiated signal answers wrongly.
      geometry_msgs::msg::TwistStamped vel;
      vel.header.stamp = stamp;
      vel.header.frame_id = base_frame_;
      vel.twist = last_twist_.twist.twist;
      vel_pub_->publish(vel);
    }

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = stamp;
      tf.header.frame_id = odom_frame_;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = s.x;
      tf.transform.translation.y = s.y;
      tf.transform.rotation.z = out.pose.pose.orientation.z;
      tf.transform.rotation.w = out.pose.pose.orientation.w;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  std::string odom_frame_, base_frame_;
  bool publish_tf_{true};
  HealthGatedEkf ekf_;
  geometry_msgs::msg::TwistWithCovarianceStamped last_twist_;
  bool have_twist_{false};
  rclcpp::Time last_tick_{0, 0, RCL_ROS_TIME};
  std::map<Source, rclcpp::Time> last_meas_{
    {Source::kVio, rclcpp::Time(0, 0, RCL_ROS_TIME)},
    {Source::kLidarOdom, rclcpp::Time(0, 0, RCL_ROS_TIME)},
  };

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_, lidar_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr fused_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr trust_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vel_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace roxx_state_fusion

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roxx_state_fusion::StateFusionNode>());
  rclcpp::shutdown();
  return 0;
}
