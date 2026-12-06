// Tests for the 2D scan matcher.  Standalone build:
//   g++ -std=c++17 -O2 -Iinclude src/scan_matcher.cpp test/test_scan_matcher.cpp -o /tmp/sm && /tmp/sm
//
// The tests are built around a synthetic arena: a 12x12 m box with one interior wall,
// ray-cast at 1 deg over 360 deg from a known pose.  That is enough to check the two
// things that matter -- does it recover a known motion, and does it correctly admit
// when a corridor makes one axis invisible.

#include <array>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "roxx_lidar_odom/scan_matcher.hpp"

using namespace roxx_lidar_odom;  // NOLINT

namespace {

int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a " ~= " #b, __LINE__)

// --- synthetic world -------------------------------------------------------
struct World
{
  // Axis-aligned segments: {x0,y0,x1,y1}
  std::vector<std::array<double,4>> walls;
};

World box_world(double half = 6.0)
{
  World w;
  w.walls = {
    {-half, -half, half, -half},
    { half, -half, half,  half},
    { half,  half, -half, half},
    {-half,  half, -half, -half},
  };
  return w;
}

// A 1 m corridor: two parallel walls 1.0 m apart along x, plus end caps.
World corridor_world(double length = 6.0, double width = 1.0)
{
  World w;
  const double h = width / 2.0;
  w.walls = {
    {-length/2, -h, length/2, -h},
    {-length/2,  h, length/2,  h},
    {-length/2, -h, -length/2, h},
    { length/2, -h,  length/2, h},
  };
  return w;
}

// Ray cast one beam, return nearest hit distance (or max_range).
bool ray_cast(const World & w, double ox, double oy, double ang, double max_r, double * hit)
{
  const double dx = std::cos(ang), dy = std::sin(ang);
  double best = max_r;
  bool found = false;
  for (const auto & s : w.walls) {
    const double x1 = s[0], y1 = s[1], x2 = s[2], y2 = s[3];
    const double ex = x2 - x1, ey = y2 - y1;
    const double den = dx * ey - dy * ex;
    if (std::abs(den) < 1e-12) continue;
    const double t = ((x1 - ox) * ey - (y1 - oy) * ex) / den;
    const double u = ((x1 - ox) * dy - (y1 - oy) * dx) / den;
    if (t > 1e-6 && u >= 0.0 && u <= 1.0 && t < best) { best = t; found = true; }
  }
  if (found && hit) *hit = best;
  return found;
}

std::vector<Point2> scan_world(const World & w, const Pose2 & pose, double noise_m = 0.0,
                               std::mt19937 * rng = nullptr)
{
  std::vector<Point2> pts;
  std::normal_distribution<double> n(0.0, 1.0);
  for (int deg = 0; deg < 360; ++deg) {
    const double a = deg * M_PI / 180.0;
    double r = 0.0;
    if (!ray_cast(w, pose.x, pose.y, pose.yaw + a, 12.0, &r)) continue;
    if (noise_m > 0.0 && rng) r += noise_m * n(*rng);
    // Back into the LIDAR frame (relative to the pose).
    pts.push_back(Point2{r * std::cos(a), r * std::sin(a)});
  }
  return pts;
}

// Build a score grid from a world at a given pose (i.e. the map as seen once).
ScoreGrid grid_from(const World & w, const Pose2 & pose, double res = 0.05, int n = 320)
{
  // The grid must be *bigger* than the world. If the outer wall sits exactly on the
  // grid boundary the wall's hits fall out of bounds and the matcher loses the very
  // feature that constrains the pose -- a real bug class worth having a comment for,
  // because it looks like "the matcher is inaccurate" rather than "the grid is small".
  double half = 1.0;
  for (const auto & s : w.walls) {
    half = std::max(half, std::max(std::abs(s[0]), std::abs(s[2])));
    half = std::max(half, std::max(std::abs(s[1]), std::abs(s[3])));
  }
  half += 1.0;
  const int n_side = std::max(n, static_cast<int>(2.0 * half / res));
  const double extent = n_side * res / 2.0;
  ScoreGrid g(-extent, -extent, res, n_side, n_side);
  (void)n;
  // The scan is returned in the LIDAR frame, so placing it in the map requires the
  // full rigid transform, *including the yaw*. (An earlier version of this helper
  // dropped the rotation, which made every yawed test look like a matcher failure.)
  for (auto & p : scan_world(w, pose)) {
    const Pose2 q = pose.compose(Pose2{p.x, p.y, 0.0});
    g.add_hit(q.x, q.y);
  }
  return g;
}

// --- tests -----------------------------------------------------------------
void test_grid_populates_and_blurs()
{
  ScoreGrid g(-1, -1, 0.05, 40, 40);
  CHECK(g.occupied() == 0);
  g.add_hit(0.0, 0.0);
  CHECK(g.occupied() == 9);           // 3x3
  CHECK(g.at(20, 20) == 100);         // centre
  CHECK(g.at(21, 20) > 0);            // blurred neighbour
  CHECK(g.at(19, 19) > 0);            // corner of the blur
}

void test_out_of_bounds_reads_zero()
{
  ScoreGrid g(0, 0, 0.05, 20, 20);
  CHECK(g.at(-1, 0) == 0);
  CHECK(g.at(20, 0) == 0);
  g.set(-5, -5, 99);                  // silently ignored
  CHECK(g.occupied() == 0);
}

void test_identical_pose_scores_high()
{
  const auto w = box_world();
  const Pose2 true_pose{1.0, -0.5, 0.3};
  ScoreGrid g = grid_from(w, true_pose);
  const auto scan = scan_world(w, true_pose);
  const double s = score_at(scan, g, true_pose);
  // The cell is 5 cm and the walls are blurred over 3 cells, so points along a wall
  // can land on the blur fringe; ~60 of 100 is a healthy match.
  CHECK(s > 55.0);
}

void test_matches_a_known_translation()
{
  const auto w = box_world();
  const Pose2 map_pose{0.0, 0.0, 0.0};
  ScoreGrid g = grid_from(w, map_pose);

  // The drone moved +0.20 m in x and +0.15 m in y.
  const Pose2 truth{0.20, 0.15, 0.0};
  const auto scan = scan_world(w, truth);
  // The motion-model prior is imperfect: 5 cm / 2 deg off.
  const Pose2 prior{0.25, 0.12, 0.035};

  const auto r = match(scan, g, prior);
  CHECK(r.converged);
  CHECK(r.score > r.score_at_prior);
  NEAR(r.pose.x, truth.x, 0.04);
  NEAR(r.pose.y, truth.y, 0.04);
  NEAR(r.pose.yaw, truth.yaw, 0.02);
}

void test_matches_a_known_rotation()
{
  const auto w = box_world();
  ScoreGrid g = grid_from(w, {0.0, 0.0, 0.0});
  const Pose2 truth{0.0, 0.0, 0.087};      // 5 deg
  const auto scan = scan_world(w, truth);
  const auto r = match(scan, g, Pose2{0.0, 0.0, 0.05});
  NEAR(r.pose.yaw, truth.yaw, 0.02);
}

void test_a_corridor_hides_the_across_axis()
{
  // The key physical claim: two parallel walls 1 m apart give the matcher no
  // information about lateral position, and it must SAY so rather than pretend.
  const auto w = corridor_world(6.0, 1.0);
  ScoreGrid g = grid_from(w, {0.0, 0.0, 0.0}, 0.05, 320);
  const auto scan = scan_world(w, {0.30, 0.0, 0.0});   // moved along the corridor
  const auto r = match(scan, g, Pose2{0.25, 0.0, 0.0});

  // Along the corridor is observable (the end caps and the wall texture), across it
  // is not: sliding sideways inside a parallel corridor produces an almost identical
  // scan.
  CHECK(r.obs_x > r.obs_y);
  CHECK(r.obs_y < 0.35);              // below the observability threshold
}

void test_an_open_room_is_observable_in_both_axes()
{
  const auto w = box_world();
  ScoreGrid g = grid_from(w, {0.0, 0.0, 0.0});
  const auto scan = scan_world(w, {0.15, 0.15, 0.0});
  const auto r = match(scan, g, Pose2{0.10, 0.10, 0.0});
  CHECK(r.obs_x > 0.2);
  CHECK(r.obs_y > 0.2);
}

void test_noise_degrades_gracefully_not_catastrophically()
{
  const auto w = box_world();
  ScoreGrid g = grid_from(w, {0.0, 0.0, 0.0});
  std::mt19937 rng(7);
  const auto scan = scan_world(w, {0.20, 0.10, 0.0}, 0.02, &rng);  // 2 cm LIDAR noise
  const auto r = match(scan, g, Pose2{0.18, 0.10, 0.0});
  NEAR(r.pose.x, 0.20, 0.05);
  NEAR(r.pose.y, 0.10, 0.05);
}

void test_empty_scan_is_rejected_not_crashed()
{
  ScoreGrid g(-1, -1, 0.05, 40, 40);
  const auto r = match({}, g, Pose2{0, 0, 0});
  CHECK(!r.converged);
  CHECK(r.score == 0.0);
}

void test_prior_outside_the_map_does_not_converge_confidently()
{
  // A scan of a place the map has never seen: the matcher must not report success.
  const auto w = box_world();
  ScoreGrid g = grid_from(w, {0.0, 0.0, 0.0});
  const auto scan = scan_world(box_world(2.0), {5.0, 5.0, 0.0});  // a different, small room
  const auto r = match(scan, g, Pose2{5.0, 5.0, 0.0});
  // It may still "improve", but the absolute score must stay low.
  CHECK(r.score < 40.0);
}

void test_pose2_compose_and_inverse_round_trip()
{
  const Pose2 a{1.0, 2.0, 0.7};
  const Pose2 b{-0.5, 0.25, -1.2};
  const Pose2 ab = a.compose(b);
  const Pose2 back = ab.compose(b.inverse());
  NEAR(back.x, a.x, 1e-9);
  NEAR(back.y, a.y, 1e-9);
  NEAR(back.yaw, a.yaw, 1e-9);
}

void test_normalize_angle_wraps()
{
  NEAR(Pose2::normalize_angle(3.0 * M_PI), M_PI, 1e-9);
  NEAR(Pose2::normalize_angle(-3.0 * M_PI), -M_PI, 1e-9);
  NEAR(Pose2::normalize_angle(0.5), 0.5, 1e-12);
}

}  // namespace

int main()
{
  test_grid_populates_and_blurs();
  test_out_of_bounds_reads_zero();
  test_identical_pose_scores_high();
  test_matches_a_known_translation();
  test_matches_a_known_rotation();
  test_a_corridor_hides_the_across_axis();
  test_an_open_room_is_observable_in_both_axes();
  test_noise_degrades_gracefully_not_catastrophically();
  test_empty_scan_is_rejected_not_crashed();
  test_prior_outside_the_map_does_not_converge_confidently();
  test_pose2_compose_and_inverse_round_trip();
  test_normalize_angle_wraps();
  if (g_fail == 0) { std::printf("PASS: all scan_matcher tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
