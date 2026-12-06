// roxx_frontier_planner/fuel_tsp_tour.hpp
//
// Open-tour TSP over frontier centroids — the "FUEL" ordering from the TRL-1
// reading list (paper #13).
//
// WHY THIS SPECIFIC ALGORITHM
// ---------------------------
// There are three obvious ways to order frontiers, and two of them lose the
// fast-completion bonus:
//
// 1. **Greedy nearest frontier.**  Locally optimal, globally terrible: it dives into
//    a dead-end room, flies back out, dives into the next one, and the drone's path
//    criss-crosses the arena.  In a 15 m maze this routinely doubles the flight
//    distance, which is most of the 25-point bonus and can push the mission past its
//    time budget.
//
// 2. **Nearest-neighbour + 2-opt over an open tour.**  This is what FUEL does, and it
//    is what this header implements.  The tour is *open* (no return leg), because the
//    drone does not need to come back to its current position after the last
//    frontier; a closed tour would add a phantom return leg and bias the ordering.
//
// 3. **Full TSP / OR-Tools.**  Better optimum, 100x the CPU, and on a Pi 5 sharing
//    cores with Cartographer it is not worth it for <= 24 nodes.
//
// Complexity is O(n^2) per 2-opt pass with n <= 24, i.e. microseconds.  The tour is
// recomputed every `replan_s` seconds rather than after every scan, so the ordering
// is stable: a tour that reshuffles every 100 ms makes the drone twitch at every
// junction, and twitching is how a 1 m corridor is lost.
//
// Header-only and ROS-free so it can be unit-tested against the Python twin in
// roxx_core.frontier (they must agree, see the test).

#ifndef ROXX_FRONTIER_PLANNER__FUEL_TSP_TOUR_HPP_
#define ROXX_FRONTIER_PLANNER__FUEL_TSP_TOUR_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace roxx_frontier
{

struct Point2
{
  double x{0.0};
  double y{0.0};
};

inline double distance(const Point2 & a, const Point2 & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

inline double tour_length(const Point2 & start, const std::vector<Point2> & tour)
{
  double total = 0.0;
  Point2 cur = start;
  for (const auto & p : tour) {
    total += distance(cur, p);
    cur = p;
  }
  return total;
}

/**
 * Order `targets` into an open nearest-neighbour tour starting from `start`, then
 * improve it with 2-opt.
 *
 * Returns indices into the input vector, in visiting order.  Indices are returned
 * rather than points so the caller keeps whatever payload (cluster id, size, stamp)
 * it attached to each frontier.
 *
 * `two_opt_passes` bounds the work: the loop stops as soon as a full pass makes no
 * improvement, which for 24 points is almost always within 3 passes.
 */
inline std::vector<std::size_t> fuel_tour_indices(
  const Point2 & start,
  const std::vector<Point2> & targets,
  int two_opt_passes = 12)
{
  std::vector<std::size_t> order;
  order.reserve(targets.size());
  if (targets.empty()) {
    return order;
  }

  // --- nearest neighbour ------------------------------------------------
  std::vector<bool> used(targets.size(), false);
  Point2 cur = start;
  for (std::size_t step = 0; step < targets.size(); ++step) {
    std::size_t best = targets.size();
    double best_d = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < targets.size(); ++i) {
      if (used[i]) {
        continue;
      }
      const double d = distance(cur, targets[i]);
      if (d < best_d) {
        best_d = d;
        best = i;
      }
    }
    if (best == targets.size()) {
      break;
    }
    used[best] = true;
    order.push_back(best);
    cur = targets[best];
  }

  // --- 2-opt, open tour -------------------------------------------------
  auto cost_of = [&](const std::vector<std::size_t> & idx) {
      double total = 0.0;
      Point2 c = start;
      for (auto i : idx) {
        total += distance(c, targets[i]);
        c = targets[i];
      }
      return total;
    };

  bool improved = true;
  int passes = 0;
  while (improved && passes < two_opt_passes) {
    improved = false;
    ++passes;
    for (std::size_t i = 0; i + 1 < order.size(); ++i) {
      for (std::size_t k = i + 1; k < order.size(); ++k) {
        std::vector<std::size_t> candidate = order;
        std::reverse(candidate.begin() + i, candidate.begin() + k + 1);
        if (cost_of(candidate) + 1e-9 < cost_of(order)) {
          order = candidate;
          improved = true;
        }
      }
    }
  }
  return order;
}

/// Convenience overload returning the ordered points rather than indices.
inline std::vector<Point2> fuel_tour(
  const Point2 & start, const std::vector<Point2> & targets, int two_opt_passes = 12)
{
  const auto idx = fuel_tour_indices(start, targets, two_opt_passes);
  std::vector<Point2> out;
  out.reserve(idx.size());
  for (auto i : idx) {
    out.push_back(targets[i]);
  }
  return out;
}

/**
 * Reactive selector: score frontiers for immediate corridor flight.
 *
 * score = size_weight*log1p(size) - distance - heading_weight*|angle error|
 *
 * Frontiers beyond `max_range_m` are excluded so the drone commits to the nearest
 * unexplored opening instead of chaseing a big room two corridors away and hitting a
 * wall on the way.  Returns -1 when nothing is in range.
 */
inline std::ptrdiff_t reactive_select(
  const Point2 & pose, double heading_rad,
  const std::vector<Point2> & targets,
  const std::vector<double> & sizes,
  double max_range_m = 6.0,
  double heading_weight = 0.25,
  double size_weight = 0.9)
{
  std::ptrdiff_t best = -1;
  double best_score = -std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < targets.size(); ++i) {
    const double d = distance(pose, targets[i]);
    if (d > max_range_m) {
      continue;
    }
    double err = std::atan2(targets[i].y - pose.y, targets[i].x - pose.x) - heading_rad;
    while (err > M_PI) {
      err -= 2 * M_PI;
    }
    while (err < -M_PI) {
      err += 2 * M_PI;
    }
    const double size = (i < sizes.size()) ? sizes[i] : 1.0;
    const double score = size_weight * std::log1p(size) - d - heading_weight * std::abs(err);
    if (score > best_score) {
      best_score = score;
      best = static_cast<std::ptrdiff_t>(i);
    }
  }
  return best;
}

}  // namespace roxx_frontier

#endif  // ROXX_FRONTIER_PLANNER__FUEL_TSP_TOUR_HPP_
