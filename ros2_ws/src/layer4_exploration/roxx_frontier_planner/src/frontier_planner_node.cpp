// roxx_frontier_planner/frontier_planner_node.cpp
//
// Finds frontiers in the 1 m reference grid and hands the mission the next place to go.
//
// WHAT A FRONTIER IS HERE, AND WHY IT IS NOT A PIXEL EDGE
// ------------------------------------------------------
// The textbook frontier is "a free cell adjacent to an unknown cell" on the occupancy
// grid. That works on a 5 cm costmap and it is what most tutorials show. It is the
// wrong abstraction for *this* rubric, because the score is per 1 m cell and the map is
// 15x15 of them: a frontier on the 5 cm grid fragments into dozens of 5 cm edges along
// the same wall, the TSP then has 60 "targets" that are all the same doorway, and the
// drone dithers at the threshold.
//
// So this node works on the *scored* grid: it groups adjacent unknown-adjacent free
// cells into 1 m cells, scores each by how much unknown territory it touches, and gives
// the tour a handful of well-separated waypoints -- typically 4 to 9 across a whole
// sortie. Fewer, better targets is the difference between a 25-point speed bonus and
// not.
//
// TWO OUTPUTS
// -----------
//   /roxx/exploration/frontiers     FrontierTarget[]  (for the GCS and for replay)
//   /roxx/exploration/frontier_count Int32            (the mission manager's exit signal)
//
// The count is published even when it is zero, and the manager treats "never published"
// as unknown rather than complete -- see mission_manager.py.

#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/bool.hpp"

#include "roxx_frontier_planner/fuel_tsp_tour.hpp"

namespace roxx_frontier
{

/// One 1 m cell that touches unknown space.
struct FrontierCell
{
  int gx{0};
  int gy{0};
  Point2 centre{};
  int unknown_neighbours{0};
  int free_neighbours{0};
  double size{0.0};          ///< unknown_neighbours * free_neighbours: "how open"
  bool reachable{false};
};

class FrontierPlannerNode : public rclcpp::Node
{
public:
  FrontierPlannerNode()
  : rclcpp::Node("roxx_frontier_planner")
  {
    cell_size_m_ = declare_parameter<double>("cell_size_m", 1.0);
    // The scored grid is 15x15 centred on the ArUco origin, with origin offset -0.5 so
    // that cell (0,0) is centred at (0,0). Matches roxx_core.Grid and the extractor.
    grid_cells_ = declare_parameter<int>("grid_cells", 15);
    grid_origin_m_ = declare_parameter<double>("grid_origin_m", -0.5);

    min_frontier_size_ = declare_parameter<int>("min_frontier_size", 1);
    trust_required_ = declare_parameter<bool>("require_localisation_trust", true);
    replan_period_s_ = declare_parameter<double>("replan_period_s", 1.0);
    max_range_m_ = declare_parameter<double>("max_range_m", 6.0);
    arrival_radius_m_ = declare_parameter<double>("arrival_radius_m", 0.45);

    planner_map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/roxx/map/planner", rclcpp::QoS(1).transient_local(),
      std::bind(&FrontierPlannerNode::on_map, this, std::placeholders::_1));
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/roxx/localisation/pose", rclcpp::QoS(10),
      std::bind(&FrontierPlannerNode::on_pose, this, std::placeholders::_1));
    trust_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/roxx/localisation/trustworthy", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr m) {trusted_ = m->data;});

    count_pub_ = create_publisher<std_msgs::msg::Int32>(
      "/roxx/exploration/frontier_count", rclcpp::QoS(1).transient_local());
    target_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
      "/roxx/exploration/frontiers", rclcpp::QoS(1).transient_local());
    next_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/roxx/exploration/next_frontier", rclcpp::QoS(1).transient_local());

    timer_ = create_wall_timer(
      std::chrono::duration<double>(replan_period_s_),
      std::bind(&FrontierPlannerNode::replan, this));

    RCLCPP_INFO(get_logger(),
      "frontier planner: %d x %d cells of %.1f m, min size %d, range %.1f m",
      grid_cells_, grid_cells_, cell_size_m_, min_frontier_size_, max_range_m_);
  }

private:
  void on_map(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    map_ = msg;
    have_map_ = true;
  }

  void on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    pose_.x = msg->pose.position.x;
    pose_.y = msg->pose.position.y;
    const auto & q = msg->pose.orientation;
    heading_ = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    have_pose_ = true;
  }

  // ------------------------------------------------------------------ planning
  void replan()
  {
    if (!have_map_ || !have_pose_) {
      return;
    }
    if (trust_required_ && !trusted_) {
      // Publishing a frontier from a bad pose would send the drone at a wall. Stay
      // quiet; the manager's clock will still get it home.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "localisation not trusted: not issuing frontier goals");
      return;
    }

    const auto cells = extract_frontiers();
    const int n = static_cast<int>(cells.size());
    std_msgs::msg::Int32 count;
    count.data = n;
    count_pub_->publish(count);

    // ---- publish all, for the GCS --------------------------------------
    geometry_msgs::msg::PoseArray arr;
    arr.header.stamp = now();
    arr.header.frame_id = "map";
    for (const auto & c : cells) {
      geometry_msgs::msg::Pose p;
      p.position.x = c.centre.x;
      p.position.y = c.centre.y;
      p.orientation.w = 1.0;
      arr.poses.push_back(p);
    }
    target_pub_->publish(arr);

    if (cells.empty()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
        "no frontiers left: the map is as complete as this sensor set can make it");
      return;
    }

    // ---- publish the next one ------------------------------------------
    // Reactive selection first (it respects the 6 m cap), then the FUEL tour if
    // everything is out of range -- which happens after a long corridor, and in that
    // case committing to the closest endpoint of the tour is better than nothing.
    std::vector<Point2> pts;
    std::vector<double> sizes;
    pts.reserve(cells.size());
    sizes.reserve(cells.size());
    for (const auto & c : cells) {
      pts.push_back(c.centre);
      sizes.push_back(c.size);
    }

    std::ptrdiff_t idx = reactive_select(pose_, heading_, pts, sizes, max_range_m_);
    if (idx < 0) {
      const auto order = fuel_tour_indices(pose_, pts);
      idx = order.empty() ? -1 : static_cast<std::ptrdiff_t>(order.front());
    }
    if (idx < 0) {
      return;
    }

    geometry_msgs::msg::PoseStamped goal;
    goal.header.stamp = now();
    goal.header.frame_id = "map";
    goal.pose.position.x = pts[static_cast<std::size_t>(idx)].x;
    goal.pose.position.y = pts[static_cast<std::size_t>(idx)].y;
    // Face the frontier: flying a corridor sideways means the LIDAR's forward arc is
    // pointed at a wall, and the detector is pointed at another wall.
    goal.pose.orientation.z = std::sin(
      std::atan2(
        pts[static_cast<std::size_t>(idx)].y - pose_.y,
        pts[static_cast<std::size_t>(idx)].x - pose_.x) * 0.5);
    goal.pose.orientation.w = std::cos(
      std::atan2(
        pts[static_cast<std::size_t>(idx)].y - pose_.y,
        pts[static_cast<std::size_t>(idx)].x - pose_.x) * 0.5);
    next_pub_->publish(goal);
  }

  /// Sample the planner map down onto the scored grid and find unknown-adjacent cells.
  std::vector<FrontierCell> extract_frontiers()
  {
    std::vector<FrontierCell> out;
    const auto & m = *map_;
    const double res = m.info.resolution;
    if (res <= 0.0 || m.info.width == 0) {
      return out;
    }

    // Occupancy of each 1 m cell: 1 = free, -1 = occupied, 0 = unknown.
    // A 1 m cell is "free" only if it is mostly free: 60 % of its 5 cm samples. A cell
    // that is half wall is a wall as far as the planner is concerned, and calling it
    // free produces goals inside doorframes.
    const int samples_per_cell = std::max(1, static_cast<int>(
      std::lround(cell_size_m_ / res)));
    const int g = grid_cells_;
    std::vector<int> occ(static_cast<std::size_t>(g * g), 0);

    for (int gy = 0; gy < g; ++gy) {
      for (int gx = 0; gx < g; ++gx) {
        int free_count = 0, known_count = 0;
        for (int sy = 0; sy < samples_per_cell; ++sy) {
          for (int sx = 0; sx < samples_per_cell; ++sx) {
            // World coordinate of this sample, relative to the cell centre grid.
            const double wx = grid_origin_m_ + (gx + (sx + 0.5) / samples_per_cell) *
              cell_size_m_;
            const double wy = grid_origin_m_ + (gy + (sy + 0.5) / samples_per_cell) *
              cell_size_m_;
            const int mx = static_cast<int>((wx - m.info.origin.position.x) / res);
            const int my = static_cast<int>((wy - m.info.origin.position.y) / res);
            if (mx < 0 || my < 0 ||
              mx >= static_cast<int>(m.info.width) ||
              my >= static_cast<int>(m.info.height))
            {
              continue;
            }
            const int8_t v = m.data[static_cast<std::size_t>(my) * m.info.width + mx];
            if (v >= 50) {
              ++known_count;
            } else if (v >= 0) {
              ++known_count;
              ++free_count;
            }
          }
        }
        const int total = samples_per_cell * samples_per_cell;
        if (known_count * 2 < total) {
          occ[static_cast<std::size_t>(gy * g + gx)] = 0;          // mostly unknown
        } else if (free_count * 10 >= total * 6) {
          occ[static_cast<std::size_t>(gy * g + gx)] = 1;          // free
        } else {
          occ[static_cast<std::size_t>(gy * g + gx)] = -1;         // blocked
        }
      }
    }

    auto at = [&](int gx, int gy) -> int {
        if (gx < 0 || gy < 0 || gx >= g || gy >= g) {
          return 0;                          // outside the arena: unknown, not free
        }
        return occ[static_cast<std::size_t>(gy * g + gx)];
      };

    for (int gy = 0; gy < g; ++gy) {
      for (int gx = 0; gx < g; ++gx) {
        if (at(gx, gy) != 1) {
          continue;                          // only free cells can be frontiers
        }
        int unknown = 0, free_n = 0;
        for (const auto & d : {std::pair<int, int>{1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
          const int v = at(gx + d.first, gy + d.second);
          if (v == 0) {
            ++unknown;
          } else if (v == 1) {
            ++free_n;
          }
        }
        if (unknown == 0) {
          continue;
        }
        FrontierCell c;
        c.gx = gx;
        c.gy = gy;
        c.centre = Point2{
          grid_origin_m_ + (gx + 0.5) * cell_size_m_,
          grid_origin_m_ + (gy + 0.5) * cell_size_m_};
        c.unknown_neighbours = unknown;
        c.free_neighbours = free_n;
        // "Size" for the tour: an opening with two unknown and two free neighbours is
        // a doorway into a room, which is worth more than a corner with one unknown.
        c.size = static_cast<double>(unknown * (free_n + 1));
        if (c.size < min_frontier_size_) {
          continue;
        }
        // Skip the cell the drone is already hovering over: re-issuing it as a goal
        // makes Nav2 report success instantly and the tour never advances.
        if (std::hypot(c.centre.x - pose_.x, c.centre.y - pose_.y) < arrival_radius_m_) {
          continue;
        }
        out.push_back(c);
      }
    }

    // Sort by score so the order is deterministic across replans; otherwise the tour
    // reshuffles on ties and the drone twitches at junctions.
    std::sort(
      out.begin(), out.end(), [](const FrontierCell & a, const FrontierCell & b) {
        if (a.size != b.size) {
          return a.size > b.size;
        }
        if (a.gy != b.gy) {
          return a.gy < b.gy;
        }
        return a.gx < b.gx;
      });
    return out;
  }

  double cell_size_m_{1.0}, grid_origin_m_{-0.5};
  int grid_cells_{15};
  int min_frontier_size_{1};
  bool trust_required_{true};
  double replan_period_s_{1.0};
  double max_range_m_{6.0};
  double arrival_radius_m_{0.45};

  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  bool have_map_{false};
  Point2 pose_{};
  double heading_{0.0};
  bool have_pose_{false};
  bool trusted_{false};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr planner_map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr trust_sub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr count_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr target_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr next_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace roxx_frontier

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<roxx_frontier::FrontierPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
