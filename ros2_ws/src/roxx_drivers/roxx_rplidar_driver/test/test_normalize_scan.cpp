// Tests for resample() and remove_impossible_beams().
//   g++ -std=c++17 -O2 -Isrc test/test_normalize_scan.cpp -o /tmp/ns && /tmp/ns

#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

#include "normalize_scan.cpp"

using namespace roxx_rplidar;  // NOLINT

namespace {
int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a " ~= " #b, __LINE__)
const float INF = std::numeric_limits<float>::infinity();

int finite_count(const std::vector<float> & v)
{
  int n = 0;
  for (auto x : v) if (std::isfinite(x)) ++n;
  return n;
}

// --- resample -------------------------------------------------------------
void test_output_always_has_the_canonical_length()
{
  // The whole point: the output count must not depend on the input count.
  for (int n : {200, 340, 360, 420, 500}) {
    std::vector<float> in(static_cast<std::size_t>(n), 3.0f);
    const auto out = resample(in, -M_PI, 2.0 * M_PI / n);
    CHECK(out.size() == 360);
  }
}

void test_a_constant_scan_stays_constant()
{
  const int n = 400;
  std::vector<float> in(static_cast<std::size_t>(n), 2.5f);
  const auto out = resample(in, -M_PI, 2.0 * M_PI / n);
  for (auto v : out) NEAR(v, 2.5f, 1e-6);
}

void test_angle_mapping_preserves_direction()
{
  // Build a scan that is 5.0 m everywhere except a single 1.0 m ray at +90 deg.
  const int n = 360;
  std::vector<float> in(static_cast<std::size_t>(n), 5.0f);
  const double inc = 2.0 * M_PI / n;
  for (int i = 0; i < n; ++i) {
    const double a = -M_PI + i * inc;
    if (std::abs(a - M_PI / 2.0) < inc * 0.5) in[i] = 1.0f;
  }
  const auto out = resample(in, -M_PI, inc);
  // The canonical grid has a beam at exactly +90 deg (index 270 for 1 deg from -180).
  const int idx = static_cast<int>(std::lround((M_PI / 2.0 - (-M_PI)) / (M_PI / 180.0)));
  NEAR(out[static_cast<std::size_t>(idx)], 1.0f, 1e-6);
  // ... and the opposite direction is still 5 m.
  NEAR(out[static_cast<std::size_t>((idx + 180) % 360)], 5.0f, 1e-6);
}

void test_invalid_input_beams_stay_invalid()
{
  const int n = 360;
  std::vector<float> in(static_cast<std::size_t>(n), 3.0f);
  for (int i = 0; i < 20; ++i) in[static_cast<std::size_t>(i)] = INF;
  const auto out = resample(in, -M_PI, 2.0 * M_PI / n);
  CHECK(finite_count(out) < 360);
  CHECK(finite_count(out) > 300);
}

void test_empty_input_yields_all_inf()
{
  const auto out = resample({}, -M_PI, 0.01);
  CHECK(out.size() == 360);
  CHECK(finite_count(out) == 0);
}

void test_zero_increment_is_rejected()
{
  std::vector<float> in(100, 2.0f);
  const auto out = resample(in, -M_PI, 0.0);
  CHECK(finite_count(out) == 0);
}

void test_partial_coverage_leaves_the_rest_inf()
{
  // A 180-degree scan (e.g. one side of the LIDAR blocked) must not be stretched.
  const int n = 180;
  std::vector<float> in(static_cast<std::size_t>(n), 2.0f);
  const auto out = resample(in, 0.0, M_PI / n);
  const int valid = finite_count(out);
  CHECK(valid <= 190);              // ~half
  CHECK(valid >= 150);
}

// --- remove_impossible_beams ---------------------------------------------
void test_isolated_short_blip_between_two_far_beams_is_removed()
{
  std::vector<float> s(360, 6.0f);
  s[100] = 0.6f;
  const int removed = remove_impossible_beams(s);
  CHECK(removed == 1);
  CHECK(s[100] == INF);
}

void test_a_narrow_opening_is_not_removed()
{
  // Two adjacent short beams = a real narrow feature (a door jamb seen edge-on).
  std::vector<float> s(360, 6.0f);
  s[100] = 0.9f;
  s[101] = 0.9f;
  CHECK(remove_impossible_beams(s) == 0);
  NEAR(s[100], 0.9f, 1e-6);
}

void test_a_real_step_is_not_removed()
{
  // Half the scan is near, half is far: a genuine corner.
  std::vector<float> s(360, 6.0f);
  for (int i = 0; i < 180; ++i) s[static_cast<std::size_t>(i)] = 1.0f;
  CHECK(remove_impossible_beams(s) == 0);
}

void test_edges_of_the_array_are_not_indexed_out_of_bounds()
{
  std::vector<float> s(5, 4.0f);
  s[0] = 0.1f;
  s[4] = 0.1f;
  remove_impossible_beams(s);       // must not crash
  CHECK(true);
}

void test_nothing_to_do_on_a_clean_scan()
{
  std::vector<float> s(360, 3.0f);
  CHECK(remove_impossible_beams(s) == 0);
  CHECK(finite_count(s) == 360);
}
}  // namespace

int main()
{
  setvbuf(stdout, nullptr, _IONBF, 0);
  test_output_always_has_the_canonical_length();
  test_a_constant_scan_stays_constant();
  test_angle_mapping_preserves_direction();
  test_invalid_input_beams_stay_invalid();
  test_empty_input_yields_all_inf();
  test_zero_increment_is_rejected();
  test_partial_coverage_leaves_the_rest_inf();
  test_isolated_short_blip_between_two_far_beams_is_removed();
  test_a_narrow_opening_is_not_removed();
  test_a_real_step_is_not_removed();
  test_edges_of_the_array_are_not_indexed_out_of_bounds();
  test_nothing_to_do_on_a_clean_scan();
  if (g_fail == 0) { std::printf("PASS: all normalize_scan tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
