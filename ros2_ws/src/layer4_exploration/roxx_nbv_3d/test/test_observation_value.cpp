// Tests for next-best-view scoring.
//   g++ -std=c++17 -O2 -Iinclude test/test_observation_value.cpp -o /tmp/nbv && /tmp/nbv

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "roxx_nbv/observation_value.hpp"

using namespace roxx_nbv;  // NOLINT

namespace {
int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a " ~= " #b, __LINE__)

const SensorModel M{};

SurvivorBelief survivor(double x, double y, double sigma, double conf = 0.8,
                        bool tagged = false)
{
  SurvivorBelief s;
  s.position = {x, y};
  s.sigma_m = sigma;
  s.confidence = conf;
  s.tagged = tagged;
  return s;
}

// --- geometry -------------------------------------------------------------
void test_projection_sigma_matches_the_depth_law()
{
  // At 5 m the depth term must be the 19 cm the configs quote.
  const auto s = projection_sigma(5.0, 0.0, M);
  NEAR(s.depth_m, 0.1894, 1e-3);
  // Total is dominated by depth and always larger than each component.
  CHECK(s.total_m > s.depth_m);
  CHECK(s.total_m > s.lateral_m);
}

void test_projection_sigma_grows_with_range_and_off_axis_bearing()
{
  const double s1 = projection_sigma(1.0, 0.0, M).total_m;
  const double s3 = projection_sigma(3.0, 0.0, M).total_m;
  const double s3_off = projection_sigma(3.0, 0.6, M).total_m;
  CHECK(s3 > s1);
  CHECK(s3_off > s3);
}

void test_in_view_respects_range_and_fov()
{
  double r = 0, b = 0;
  CHECK(in_view({0,0}, 0.0, {2.0, 0.0}, M, &r, &b));
  NEAR(r, 2.0, 1e-12);
  NEAR(b, 0.0, 1e-12);
  // beyond useful range
  CHECK(!in_view({0,0}, 0.0, {8.0, 0.0}, M));
  // behind the drone
  CHECK(!in_view({0,0}, 0.0, {-2.0, 0.0}, M));
  // off to the side but within FOV
  CHECK(in_view({0,0}, 0.0, {2.0, 1.0}, M));
  // well outside FOV
  CHECK(!in_view({0,0}, 0.0, {0.5, 2.0}, M));
}

void test_bearing_wraps_across_pi()
{
  double b = 0;
  // Drone facing +170 deg (-3.05 rad in our convention is +3.05... use explicit
  // values) and the survivor at 180 deg: 10 deg across the wrap, not 350 deg.
  CHECK(in_view({0,0}, 3.05, {-2.0, 0.0}, M, nullptr, &b));
  NEAR(std::abs(b), 0.0916, 0.01);

  // And the mirror image, so neither direction of the wrap is special-cased.
  CHECK(in_view({0,0}, -3.05, {-2.0, -0.0}, M, nullptr, &b));
  NEAR(std::abs(b), 0.0916, 0.01);

  // A target directly behind must be out of view, not "0 rad off axis".
  CHECK(!in_view({0,0}, 0.0, {-2.0, 0.0}, M));
}

// --- information gain -----------------------------------------------------
void test_closer_is_better()
{
  const auto far = information_gain({0,0}, 0.0, survivor(4.0, 0.0, 0.40), M);
  const auto near = information_gain({0,0}, 0.0, survivor(1.5, 0.0, 0.40), M);
  CHECK(near > far);
  CHECK(near > 0.5);
}

void test_tagged_survivors_are_worth_nothing()
{
  CHECK(information_gain({0,0}, 0.0, survivor(1.5, 0.0, 0.4, 0.9, true), M) == 0.0);
}

void test_out_of_view_is_worth_nothing()
{
  CHECK(information_gain({0,0}, 0.0, survivor(-2.0, 0.0, 0.4), M) == 0.0);
}

void test_a_survivor_beyond_detection_range_is_worth_nothing()
{
  // Between the useful-depth range (5 m) and the detection range (3.5 m): in the
  // frustum, visible, and still worth nothing, because the detector cannot reach its
  // 0.95 recall there and a maybe-detection is not a tag.
  CHECK(in_view({0,0}, 0.0, {4.5, 0.0}, M));
  CHECK(information_gain({0,0}, 0.0, survivor(4.5, 0.0, 0.4), M) == 0.0);
  // Just inside the detection range it becomes worth something.
  CHECK(information_gain({0,0}, 0.0, survivor(3.4, 0.0, 0.4), M) > 0.0);
}

void test_gain_is_capped_at_one()
{
  // Already certain: nothing to gain, and certainly not a negative number.
  const double g = information_gain({0,0}, 0.0, survivor(1.0, 0.0, 0.01), M);
  CHECK(g >= 0.0 && g <= 1.0);
}

void test_gain_is_zero_not_negative_when_already_better_than_achievable()
{
  const double g = information_gain({0,0}, 0.0, survivor(4.0, 0.0, 0.02), M);
  CHECK(g == 0.0);
}

// --- candidate selection --------------------------------------------------
void test_ring_views_look_at_the_survivor()
{
  const auto s = survivor(3.0, 3.0, 0.4);
  const auto views = ring_views(s, {3.0, 3.0}, 2.0, 8);
  CHECK(views.size() == 8);
  for (const auto & v : views) {
    const double r = std::hypot(v.position.x - 3.0, v.position.y - 3.0);
    NEAR(r, 2.0, 1e-9);
    // Heading points from the view to the survivor.
    const double want = std::atan2(3.0 - v.position.y, 3.0 - v.position.x);
    double err = v.heading - want;
    while (err > M_PI) err -= 2 * M_PI;
    while (err < -M_PI) err += 2 * M_PI;
    NEAR(err, 0.0, 1e-9);
  }
}

void test_best_view_prefers_the_closest_ring_position()
{
  const auto s = survivor(3.0, 0.0, 0.6);
  const auto views = ring_views(s, {1.0, 0.0}, 2.0, 8);
  const auto best = best_view(views, {s}, M, 0.0);
  CHECK(best.feasible);
  // The ring position nearest the current goal (1,0) is at (1,0) -- i.e. 2 m to the
  // left of the survivor.
  NEAR(best.view.position.x, 1.0, 1e-6);
  NEAR(best.view.position.y, 0.0, 1e-6);
}

void test_best_view_refuses_a_detour_that_is_not_worth_it()
{
  // Sigma 2 cm: already far better than anything the best achievable observation could
  // give, so every candidate has zero gain and there is nothing worth flying. The ring
  // is at 1.0 m so the candidates are inside the 3.5 m detection range -- the gain is
  // zero because the belief is already good, not because the geometry excludes it.
  const auto s = survivor(2.0, 0.0, 0.02);
  const auto views = ring_views(s, {0.0, 0.0}, 1.0, 8);
  const auto best = best_view(views, {s}, M, 0.15);
  CHECK(!best.feasible);
}

void test_best_view_ignores_already_tagged_survivors()
{
  // A tagged survivor with very high uncertainty: still zero, because a second tag
  // earns nothing and the reporter never withdraws one.
  const auto tagged = survivor(2.0, 0.0, 2.0, 0.9, true);
  const auto views = ring_views(tagged, {0.0, 0.0}, 1.5, 8);
  const auto best = best_view(views, {tagged}, M, 0.0);
  CHECK(!best.feasible);                        // nothing to gain, so no best
}

void test_best_view_picks_the_survivor_with_the_worst_uncertainty()
{
  // Two candidates; one ring around each survivor. The pose near the badly-known
  // survivor must win.
  const auto s_good = survivor(2.0, 0.0, 0.08);
  const auto s_bad = survivor(2.0, 3.0, 0.70);
  std::vector<CandidateView> views;
  for (auto v : ring_views(s_good, {2.0, 0.0}, 1.5, 6)) views.push_back(v);
  for (auto v : ring_views(s_bad, {2.0, 0.0}, 1.5, 6)) views.push_back(v);
  const auto best = best_view(views, {s_good, s_bad}, M, 0.0);
  CHECK(best.feasible);
  // The winning view must be closer to the badly-known survivor.
  const double d_good = std::hypot(
    best.view.position.x - s_good.position.x, best.view.position.y - s_good.position.y);
  const double d_bad = std::hypot(
    best.view.position.x - s_bad.position.x, best.view.position.y - s_bad.position.y);
  CHECK(d_bad < d_good);
  CHECK(best.survivors_improved >= 1);
}

void test_detour_discount_keeps_value_finite()
{
  const auto s = survivor(3.0, 0.0, 0.5);
  CandidateView zero_detour{{2.0, 0.0}, 0.0, 0.0};
  const auto best = best_view({zero_detour}, {s}, M, 0.0);
  CHECK(best.feasible);
  CHECK(std::isfinite(best.value));
  CHECK(best.value <= 1.0);                     // gain <= 1, divided by (1 + 0)
}

void test_no_candidates_reports_the_reason()
{
  const auto best = best_view({}, {survivor(1, 0, 0.5)}, M);
  CHECK(!best.feasible);
  CHECK(std::string(best.rejected_because).find("no candidates") != std::string::npos);
}

void test_empty_survivor_list_reports_below_min()
{
  const auto views = ring_views(survivor(1, 0, 0.5), {0, 0}, 1.0, 4);
  const auto best = best_view(views, {}, M, 0.15);
  CHECK(!best.feasible);
}
}  // namespace

int main()
{
  setvbuf(stdout, nullptr, _IONBF, 0);
  test_projection_sigma_matches_the_depth_law();
  test_projection_sigma_grows_with_range_and_off_axis_bearing();
  test_in_view_respects_range_and_fov();
  test_bearing_wraps_across_pi();
  test_closer_is_better();
  test_tagged_survivors_are_worth_nothing();
  test_out_of_view_is_worth_nothing();
  test_a_survivor_beyond_detection_range_is_worth_nothing();
  test_gain_is_capped_at_one();
  test_gain_is_zero_not_negative_when_already_better_than_achievable();
  test_ring_views_look_at_the_survivor();
  test_best_view_prefers_the_closest_ring_position();
  test_best_view_refuses_a_detour_that_is_not_worth_it();
  test_best_view_ignores_already_tagged_survivors();
  test_best_view_picks_the_survivor_with_the_worst_uncertainty();
  test_detour_discount_keeps_value_finite();
  test_no_candidates_reports_the_reason();
  test_empty_survivor_list_reports_below_min();
  if (g_fail == 0) { std::printf("PASS: all observation_value tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
