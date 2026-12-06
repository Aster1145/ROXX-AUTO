// roxx_lidar_odom/scan_matcher.cpp — implementation.

#include "roxx_lidar_odom/scan_matcher.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace roxx_lidar_odom
{

void ScoreGrid::add_hit(double x, double y, int8_t weight)
{
  const int cx = static_cast<int>(std::floor((x - ox_) / res_));
  const int cy = static_cast<int>(std::floor((y - oy_) / res_));

  // 3x3 blur with a linear falloff. The centre gets full weight, the edge gets a
  // third. This is what gives the correlative score a slope the optimiser can follow.
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      const int v = (dx == 0 && dy == 0) ? weight : (weight / 3);
      const int cur = at(cx + dx, cy + dy);
      const int upd = std::max(cur, static_cast<int>(v));
      set(cx + dx, cy + dy, static_cast<int8_t>(std::min(upd, 127)));
    }
  }
}

std::size_t ScoreGrid::occupied() const
{
  std::size_t n = 0;
  for (auto c : cells_) {
    if (c != 0) {
      ++n;
    }
  }
  return n;
}

double score_at(
  const std::vector<Point2> & scan, const ScoreGrid & grid, const Pose2 & pose)
{
  if (scan.empty()) {
    return 0.0;
  }
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  double total = 0.0;
  for (const auto & p : scan) {
    const double wx = pose.x + c * p.x - s * p.y;
    const double wy = pose.y + s * p.x + c * p.y;
    total += grid.sample(wx, wy);
  }
  return total / static_cast<double>(scan.size());
}

MatchResult match(
  const std::vector<Point2> & scan,
  const ScoreGrid & grid,
  const Pose2 & prior,
  const MatchParams & params)
{
  MatchResult out;
  out.pose = prior;
  out.score_at_prior = score_at(scan, grid, prior);
  if (scan.empty()) {
    return out;
  }

  // ---- stage 1: coarse correlative sweep over the search window -------------
  const int nx = std::max(1, static_cast<int>(std::lround(params.lin_search_m / params.lin_step_m)));
  const int na = std::max(1, static_cast<int>(std::lround(params.ang_search_rad / params.ang_step_rad)));

  double best = -std::numeric_limits<double>::max();
  Pose2 best_pose = prior;

  for (int ai = -na; ai <= na; ++ai) {
    const double yaw = prior.yaw + ai * params.ang_step_rad;
    for (int xi = -nx; xi <= nx; ++xi) {
      for (int yi = -nx; yi <= nx; ++yi) {
        Pose2 p{prior.x + xi * params.lin_step_m, prior.y + yi * params.lin_step_m, yaw};
        const double s = score_at(scan, grid, p);
        if (s > best) {
          best = s;
          best_pose = p;
        }
      }
    }
  }

  // ---- stage 2: coordinate descent with a shrinking step -------------------
  double step_lin = params.lin_step_m;
  double step_ang = params.ang_step_rad;
  for (int it = 0; it < params.refine_iters; ++it) {
    const double base = score_at(scan, grid, best_pose);
    // x, then y, then yaw, each in both directions: one full coordinate sweep.
    const Pose2 cand[6] = {
      {best_pose.x + step_lin, best_pose.y, best_pose.yaw},
      {best_pose.x - step_lin, best_pose.y, best_pose.yaw},
      {best_pose.x, best_pose.y + step_lin, best_pose.yaw},
      {best_pose.x, best_pose.y - step_lin, best_pose.yaw},
      {best_pose.x, best_pose.y, Pose2::normalize_angle(best_pose.yaw + step_ang)},
      {best_pose.x, best_pose.y, Pose2::normalize_angle(best_pose.yaw - step_ang)},
    };
    bool improved = false;
    for (const auto & c : cand) {
      const double s = score_at(scan, grid, c);
      if (s > base + 1e-9) {
        best_pose = c;
        improved = true;
      }
    }
    step_lin *= 0.5;
    step_ang *= 0.5;
    if (!improved && it > 1) {
      break;
    }
  }

  out.pose = best_pose;
  out.score = score_at(scan, grid, best_pose);
  // "Converged" means the optimiser actually found something better than standing
  // still. If it did not, the scan is probably seeing a wall that is not in the map
  // yet (a door just opened, a person walked in) and the caller should not trust the
  // result even though `score` may look fine.
  out.converged = out.score > out.score_at_prior + 1e-6;

  // ---- observability -------------------------------------------------------
  // Probe the score surface at the coarse step in each axis. A direction where the
  // score barely changes is a direction the sensor cannot see, and that component of
  // the answer is a lie that looks like a measurement.
  const double probe_lin = params.lin_step_m * 2.0;
  const double probe_ang = params.ang_step_rad * 2.0;
  const double s0 = out.score;

  auto drop = [](double base, double probe) {
      return base > 1e-9 ? std::clamp((base - probe) / base, 0.0, 1.0) : 0.0;
    };

  const double sx0 = score_at(scan, grid, {out.pose.x + probe_lin, out.pose.y, out.pose.yaw});
  const double sy0 = score_at(scan, grid, {out.pose.x, out.pose.y + probe_lin, out.pose.yaw});
  const double sa0 = score_at(
    scan, grid, {out.pose.x, out.pose.y, Pose2::normalize_angle(out.pose.yaw + probe_ang)});

  out.obs_x = drop(s0, sx0);
  out.obs_y = drop(s0, sy0);
  out.obs_yaw = drop(s0, sa0);

  return out;
}

}  // namespace roxx_lidar_odom
