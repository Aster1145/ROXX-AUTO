// Tests for the FUEL TSP tour. Run standalone:
//   g++ -std=c++17 -Iinclude test/test_fuel_tsp_tour.cpp -o /tmp/tsp && /tmp/tsp

#include <cmath>
#include <cstdio>
#include <vector>

#include "roxx_frontier_planner/fuel_tsp_tour.hpp"

using namespace roxx_frontier;  // NOLINT

namespace {
int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a "~=" #b, __LINE__)

void test_empty_is_empty() {
  CHECK(fuel_tour_indices({0,0}, {}).empty());
  CHECK(fuel_tour({0,0}, {}).empty());
}

void test_single_target() {
  const auto t = fuel_tour({0,0}, {{3,4}});
  CHECK(t.size() == 1);
  NEAR(t[0].x, 3.0, 1e-12);
}

void test_visits_every_target_once() {
  std::vector<Point2> pts = {{1,0},{4,0},{2,3},{0,4}};
  const auto idx = fuel_tour_indices({0,0}, pts);
  CHECK(idx.size() == 4);
  std::vector<bool> seen(4, false);
  for (auto i : idx) { CHECK(!seen[i]); seen[i] = true; }
  for (bool s : seen) CHECK(s);
}

void test_straight_line_is_ordered() {
  std::vector<Point2> pts = {{4,0},{1,0},{3,0},{2,0}};
  const auto t = fuel_tour({0,0}, pts);
  for (std::size_t i = 0; i < t.size(); ++i) NEAR(t[i].x, double(i+1), 1e-12);
}

void test_two_opt_beats_a_bad_ordering() {
  std::vector<Point2> pts = {{1,0},{3,0},{5,0},{1,4},{5,4}};
  const auto t = fuel_tour({0,0}, pts);
  const double good = tour_length({0,0}, t);
  const std::vector<Point2> bad = {{5,0},{1,0},{5,4},{1,4},{3,0}};
  const double bad_len = tour_length({0,0}, bad);
  CHECK(good <= bad_len + 1e-9);
}

void test_open_tour_does_not_return_to_start() {
  // Two targets at +-1 on the x axis, starting at the origin:
  //   open  tour: origin -> (-1,0) -> (1,0)  = 1 + 2 = 3 m
  //   closed tour would add the leg back to the origin: 3 + 1 = 4 m
  // The 2-opt cost function must therefore optimise 3 m, not 4 m.
  std::vector<Point2> pts = {{-1,0},{1,0}};
  const auto t = fuel_tour({0,0}, pts);
  NEAR(tour_length({0,0}, t), 3.0, 1e-12);
}

void test_deterministic() {
  std::vector<Point2> pts = {{2,1},{0,3},{4,2},{1,1}};
  const auto a = fuel_tour_indices({0,0}, pts);
  const auto b = fuel_tour_indices({0,0}, pts);
  CHECK(a == b);
}

void test_reactive_picks_the_ahead_frontier() {
  std::vector<Point2> pts = {{2,0},{0,2}};
  std::vector<double> sizes = {50,50};
  CHECK(reactive_select({0,0}, 0.0, pts, sizes) == 0);
}

void test_reactive_respects_max_range() {
  std::vector<Point2> pts = {{30,0}};
  std::vector<double> sizes = {10};
  CHECK(reactive_select({0,0}, 0.0, pts, sizes, 6.0) == -1);
}

void test_reactive_prefers_a_big_room() {
  std::vector<Point2> pts = {{1.0,0},{1.5,0}};
  std::vector<double> sizes = {5,200};
  CHECK(reactive_select({0,0}, 0.0, pts, sizes) == 1);
}

void test_tour_length_of_nothing_is_zero() {
  NEAR(tour_length({1,1}, {}), 0.0, 1e-15);
}
}  // namespace

int main() {
  test_empty_is_empty();
  test_single_target();
  test_visits_every_target_once();
  test_straight_line_is_ordered();
  test_two_opt_beats_a_bad_ordering();
  test_open_tour_does_not_return_to_start();
  test_deterministic();
  test_reactive_picks_the_ahead_frontier();
  test_reactive_respects_max_range();
  test_reactive_prefers_a_big_room();
  test_tour_length_of_nothing_is_zero();
  if (g_fail == 0) { std::printf("PASS: all fuel_tsp_tour tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
