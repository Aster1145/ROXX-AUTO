// roxx_nbv_3d/nbv_node.cpp
//
// Proposes "go look at that again from closer" goals for survivors that are detected but
// not confidently taggable.
//
// It runs at 1 Hz and only ever publishes a goal when the best candidate beats
// `min_value`, which in practice means the drone spends at most one short detour per
// survivor. The alternative -- chasing every low-confidence detection -- burns the
// 25-point speed bonus on a survivor that was going to be tagged anyway on the way past.

#include <cmath>
#include <memory>
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/bool.hpp"

#include "roxx_interfaces/msg/survivor_world_xy.hpp"
#include "roxx_interfaces/msg/frontier_target.hpp"
#include "roxx_nbv/observation_value.hpp"

namespace roxx_nbv
{

class NbvNode : public rclcpp::Node
{
public:
  NbvNode()
  : rclcpp::Node("roxx_nbv")
  {
    ring_radius_m_ = declare_parameter<double>("ring_radius_m", 1.6);
    ring_angles_ = declare_parameter<int>("ring_angles", 8);
    min_value_ = declare_parameter<double>("min_value", 0.20);
    replan_period_s_ = declare_parameter<double>("replan_period_s", 1.0);
    max_candidates_ = declare_parameter<int>("max_candidates", 24);

    model_.max_detect_range_m = declare_parameter<double>("max_detect_range_m", 3.5);
    model_.max_useful_range_m = declare_parameter<double>("max_useful_range_m", 5.0);
    model_.sigma_pose_m = declare_parameter<double>("sigma_pose_m", 0.06);

    survivor_sub_ = create_subscription<roxx_interfaces::msg::SurvivorWorldXY>(
      "/roxx/survivors/world", rclcpp::QoS(10),
      std::bind(&NbvNode::on_survivor, this, std::placeholders::_1));
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/roxx/localisation/pose", rclcpp::QoS(10),
      std::bind(&NbvNode::on_pose, this, std::placeholders::_1));
    frontier_sub_ = create_subscription<roxx_interfaces::msg::FrontierTarget>(
      "/roxx/exploration/next_frontier", rclcpp::QoS(10),
      std::bind(&NbvNode::on_frontier, this, std::placeholders::_1));

    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/roxx/nbv/goal", rclcpp::QoS(1).transient_local());
    active_pub_ = create_publisher<std_msgs::msg::Bool>("/roxx/nbv/active", 10);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(replan_period_s_),
      std::bind(&NbvNode::tick, this));
  }

private:
  void on_survivor(const roxx_interfaces::msg::SurvivorWorldXY::SharedPtr msg)
  {
    // Keyed by survivor_id: a person re-observed from a new bearing replaces their own
    // belief rather than being appended. Without this the NBV sees the same survivor
    // six times and concludes the room is crowded, then refuses every candidate because
    // "there is always someone else to look at".
    //
    // The belief's sigma is *derived from the observation count*, not reported by the
    // detector: SurvivorWorldXY carries `observations` and `confidence`, and the
    // position uncertainty follows from how many independent bearings have been merged
    // (roughly sigma_0 / sqrt(n)). That is the honest quantity for "would another look
    // help?" -- a survivor seen once is uncertain; one seen eight times is not.
    const double sigma = std::max(
      0.03, 0.55 / std::sqrt(static_cast<double>(std::max<uint16_t>(1, msg->observations))));

    for (auto & t : beliefs_) {
      if (t.id == msg->survivor_id) {
        t.belief.position = {msg->x, msg->y};
        t.belief.sigma_m = sigma;
        t.belief.confidence = msg->confidence;
        // A tag is already published and the reporter never withdraws it, so a survivor
        // in this list is by definition tagged; the NBV exists for the survivors that
        // are *not* yet in it. `confirmed_in_person` is the mission's own high-water
        // mark and short-circuits everything.
        t.belief.tagged = msg->confirmed_in_person;
        return;
      }
    }
    Tracked t;
    t.id = msg->survivor_id;
    t.belief.position = {msg->x, msg->y};
    t.belief.sigma_m = sigma;
    t.belief.confidence = msg->confidence;
    t.belief.tagged = msg->confirmed_in_person;
    beliefs_.push_back(t);
  }

  void on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    goal_.x = msg->pose.position.x;
    goal_.y = msg->pose.position.y;
    have_pose_ = true;
  }

  void on_frontier(const roxx_interfaces::msg::FrontierTarget::SharedPtr msg)
  {
    // The NBV discounts its candidates against where the drone is *already* going, so a
    // small improvement in an already-planned direction is cheap and one behind it is
    // expensive.
    current_goal_ = {msg->position.x, msg->position.y};
    have_goal_ = true;
  }

  void tick()
  {
    std_msgs::msg::Bool active;
    active.data = false;
    active_pub_->publish(active);

    if (!have_pose_ || beliefs_.empty()) {
      return;
    }
    if (!have_goal_) {
      current_goal_ = goal_;
    }

    // Build candidates around every untagged survivor, then trim to the largest few so
    // the cost stays bounded at 1 Hz.
    std::vector<CandidateView> candidates;
    std::vector<SurvivorBelief> beliefs;
    for (const auto & t : beliefs_) {
      if (t.belief.tagged) {
        continue;
      }
      beliefs.push_back(t.belief);
      for (auto v : ring_views(t.belief, current_goal_, ring_radius_m_, ring_angles_)) {
        candidates.push_back(v);
      }
    }
    if (candidates.size() > static_cast<std::size_t>(max_candidates_)) {
      candidates.resize(static_cast<std::size_t>(max_candidates_));
    }

    const auto best = best_view(candidates, beliefs, model_, min_value_);
    if (!best.feasible) {
      RCLCPP_DEBUG(get_logger(), "no NBV worth flying (%s)", best.rejected_because);
      return;
    }

    geometry_msgs::msg::PoseStamped out;
    out.header.stamp = now();
    out.header.frame_id = "map";
    out.pose.position.x = best.view.position.x;
    out.pose.position.y = best.view.position.y;
    out.pose.position.z = model_.survey_altitude_m;
    out.pose.orientation.z = std::sin(best.view.heading * 0.5);
    out.pose.orientation.w = std::cos(best.view.heading * 0.5);
    goal_pub_->publish(out);

    active.data = true;
    active_pub_->publish(active);

    RCLCPP_INFO(get_logger(),
      "NBV: go to (%.2f, %.2f) value %.3f, improves %d survivor(s), detour %.2f m",
      best.view.position.x, best.view.position.y, best.value,
      best.survivors_improved, best.view.detour_m);
  }

  struct Tracked
  {
    uint8_t id{0};
    SurvivorBelief belief;
  };

  double ring_radius_m_{1.6};
  int ring_angles_{8};
  double min_value_{0.20};
  double replan_period_s_{1.0};
  int max_candidates_{24};
  SensorModel model_{};

  std::vector<Tracked> beliefs_;
  Point2 goal_{};
  Point2 current_goal_{};
  bool have_pose_{false};
  bool have_goal_{false};

  rclcpp::Subscription<roxx_interfaces::msg::SurvivorWorldXY>::SharedPtr survivor_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<roxx_interfaces::msg::FrontierTarget>::SharedPtr frontier_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace roxx_nbv

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roxx_nbv::NbvNode>());
  rclcpp::shutdown();
  return 0;
}
