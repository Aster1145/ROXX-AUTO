// Tests for the stereo depth model.
//   g++ -std=c++17 -O2 -Iinclude test/test_stereo_depth.cpp -o /tmp/sd && /tmp/sd
//
// These pin the numbers quoted in the configs and docs, so a future edit to the
// baseline or fx that invalidates "sigma = 19 cm at 5 m" fails a test instead of
// silently putting survivors in the wrong cell.

#include <cmath>
#include <cstdio>

#include "roxx_oakd/stereo_depth.hpp"

using namespace roxx_oakd;  // NOLINT

namespace {
int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a " ~= " #b, __LINE__)

const StereoModel M{};

void test_the_published_sigma_table()
{
  // The table in the header, and in docs/sensor_budget.md.
  struct Case { double z; double sigma; };
  const Case cases[] = {
    {1.0, 0.0076}, {3.0, 0.0682}, {5.0, 0.1894}, {8.0, 0.4848},
  };
  for (const auto & c : cases) {
    double z = 0, s = 0;
    const double disp = M.fx * M.baseline_m / c.z;
    CHECK(disparity_to_depth(disp, M, &z, &s));
    NEAR(z, c.z, 1e-9);
    NEAR(s, c.sigma, 1e-3);
  }
}

void test_sigma_grows_as_the_square_of_range()
{
  double z1 = 0, s1 = 0, z3 = 0, s3 = 0;
  disparity_to_depth(M.fx * M.baseline_m / 1.5, M, &z1, &s1);
  disparity_to_depth(M.fx * M.baseline_m / 3.0, M, &z3, &s3);
  NEAR(s3, 4.0 * s1, 1e-12);
}

void test_disparity_outside_the_search_range_is_rejected()
{
  double z = 0, s = 0;
  CHECK(!disparity_to_depth(0.0, M, &z, &s));       // at min
  CHECK(!disparity_to_depth(190.0, M, &z, &s));     // at max
  CHECK(!disparity_to_depth(-5.0, M, &z, &s));
  CHECK(disparity_to_depth(100.0, M, &z, &s));
}

void test_range_for_sigma_matches_the_table()
{
  // 19 cm budget -> 5.0 m. This is where the detector's max_range_m comes from.
  NEAR(range_for_sigma(0.19, M), 5.0, 0.05);
  NEAR(range_for_sigma(0.0076, M), 1.0, 0.02);
  NEAR(range_for_sigma(0.10, M), 3.63, 0.02);
}

void test_zero_budget_is_zero_range_not_a_division_by_zero()
{
  CHECK(range_for_sigma(0.0, M) == 0.0);
  CHECK(range_for_sigma(-1.0, M) == 0.0);
}

void test_depth_usable_gates_on_range_sigma_and_confidence()
{
  CHECK(depth_is_usable(2.0, 0.03, 0.8f));
  CHECK(!depth_is_usable(6.0, 0.03, 0.8f));          // beyond 5 m cap
  CHECK(!depth_is_usable(2.0, 0.50, 0.8f));          // sigma too large
  CHECK(!depth_is_usable(2.0, 0.03, 0.10f));         // textureless
  CHECK(!depth_is_usable(0.0, 0.01, 0.9f));
  CHECK(!depth_is_usable(-1.0, 0.01, 0.9f));
  CHECK(!depth_is_usable(NAN, 0.01, 0.9f));
}

void test_implied_sigma_disparity_round_trips()
{
  // A measurement at 3 m with the nominal sigma must imply the nominal disparity
  // precision -- that is what makes the confidence check meaningful.
  double z = 0, s = 0;
  disparity_to_depth(M.fx * M.baseline_m / 3.0, M, &z, &s);
  NEAR(implied_sigma_disparity(z, s, M), M.sigma_disparity_px, 1e-9);
}

void test_a_textureless_surface_is_caught_by_the_implied_sigma()
{
  // A real OAK failure: a flat white wall at 2.5 m reports depth with ~25 cm error
  // because the block matcher has no texture to lock onto. Nominal sigma there is
  // 4.7 cm, so the measurement implies a disparity precision of ~1.3 px -- five times
  // worse than the sensor's 0.25 px figure, i.e. the block matcher is guessing.
  const double z = 2.5, reported_sigma = 0.25;
  const double implied = implied_sigma_disparity(z, reported_sigma, M);
  CHECK(implied > 1.0);
  // ... and the sigma budget rejects it outright, which is the gate that matters.
  CHECK(!depth_is_usable(z, reported_sigma, 0.6f, 5.0, 0.20));
}

void test_alignment_lookup_offsets_horizontally()
{
  RgbDepthAlignment a{2.0, 0.0};
  const int idx = align_lookup(10, 5, a, 640);
  CHECK(idx == 12 + 5 * 640);
}

void test_alignment_lookup_rejects_out_of_frame()
{
  RgbDepthAlignment a{5.0, 0.0};
  CHECK(align_lookup(637, 5, a, 640) == -1);
}

void test_nominal_baseline_matches_the_oakd_lite_datasheet()
{
  NEAR(M.baseline_m, 0.075, 1e-9);
  NEAR(M.fx, 440.0, 1e-9);
}
}  // namespace

int main()
{
  setvbuf(stdout, nullptr, _IONBF, 0);
  test_the_published_sigma_table();
  test_sigma_grows_as_the_square_of_range();
  test_disparity_outside_the_search_range_is_rejected();
  test_range_for_sigma_matches_the_table();
  test_zero_budget_is_zero_range_not_a_division_by_zero();
  test_depth_usable_gates_on_range_sigma_and_confidence();
  test_implied_sigma_disparity_round_trips();
  test_a_textureless_surface_is_caught_by_the_implied_sigma();
  test_alignment_lookup_offsets_horizontally();
  test_alignment_lookup_rejects_out_of_frame();
  test_nominal_baseline_matches_the_oakd_lite_datasheet();
  if (g_fail == 0) { std::printf("PASS: all stereo_depth tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
