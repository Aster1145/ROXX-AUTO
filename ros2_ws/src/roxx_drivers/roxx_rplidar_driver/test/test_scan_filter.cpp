// Tests for the LIDAR scan filter.
//   g++ -std=c++17 -O2 -Isrc test/test_scan_filter.cpp -o /tmp/sf && /tmp/sf

#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

#include "scan_filter.cpp"

using namespace roxx_rplidar;  // NOLINT

namespace {
int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a " ~= " #b, __LINE__)

const float INF = std::numeric_limits<float>::infinity();

std::vector<float> flat(int n, float v) { return std::vector<float>(n, v); }

int count_valid(const std::vector<float> & r)
{
  int n = 0;
  for (auto v : r) if (std::isfinite(v)) ++n;
  return n;
}

void test_wall_survives()
{
  auto r = flat(360, 3.0f);
  const auto q = filter_scan(r);
  CHECK(count_valid(r) == 360);
  CHECK(q.rejected_self == 0);
  CHECK(q.rejected_speckle == 0);
  NEAR(q.confidence, 1.0, 1e-9);
  CHECK(!q.smeared);
}

void test_nan_and_inf_are_preserved_as_inf()
{
  auto r = flat(10, 2.0f);
  r[3] = std::numeric_limits<float>::quiet_NaN();
  r[4] = INF;
  const auto q = filter_scan(r);
  CHECK(r[3] == INF);
  CHECK(r[4] == INF);
  CHECK(q.valid_beams == 8);
}

void test_zero_is_turned_into_inf_not_kept()
{
  // A zero is a valid "0 m in front" reading and would put a wall on the drone.
  auto r = flat(10, 2.0f);
  r[5] = 0.0f;
  filter_scan(r);
  CHECK(r[5] == INF);
}

void test_self_filter_removes_prop_wash_ring()
{
  auto r = flat(20, 0.15f);       // all inside the 0.30 m guard radius
  const auto q = filter_scan(r);
  CHECK(count_valid(r) == 0);
  CHECK(q.rejected_self == 20);
  NEAR(q.confidence, 0.0, 1e-9);
}

void test_far_returns_are_dropped()
{
  auto r = flat(30, 9.5f);
  const auto q = filter_scan(r);
  CHECK(count_valid(r) == 0);
  CHECK(q.rejected_far == 30);
}

void test_single_beam_speckle_is_removed()
{
  auto r = flat(360, 6.0f);
  r[100] = 2.5f;                  // one wildly-short beam
  const auto q = filter_scan(r);
  CHECK(r[100] == INF);
  CHECK(q.rejected_speckle == 1);
  CHECK(count_valid(r) == 359);
}

void test_a_real_doorway_edge_is_preserved()
{
  // A genuine step from 1.0 m to 4.0 m: the near side is a jamb. A median filter must
  // not round this off, because a rounded jamb reads as a wall across the doorway and
  // the planner will refuse to enter the room.
  auto r = flat(360, 4.0f);
  for (int i = 150; i < 160; ++i) r[i] = 1.0f;
  filter_scan(r);
  int kept = 0;
  for (int i = 150; i < 160; ++i) if (std::isfinite(r[i])) ++kept;
  CHECK(kept >= 8);                // at most the two edge beams can be eaten
}

void test_speckle_filter_wraps_around_the_seam()
{
  // The beam at index 0 is adjacent to index N-1. A defect at the seam would appear as
  // a permanent phantom obstacle in one fixed direction.
  auto r = flat(360, 6.0f);
  r[0] = 2.5f;                    // an outlier at the seam
  const auto q = filter_scan(r);
  CHECK(r[0] == INF);
  CHECK(q.rejected_speckle == 1);
}

void test_isolated_far_return_with_no_support_is_removed()
{
  std::vector<float> r(360, INF);
  r[10] = 5.0f;                   // alone in a sea of no-return
  filter_scan(r);
  CHECK(r[10] == INF);
}

void test_isolated_close_return_is_kept()
{
  // A thin object at 1.2 m with nothing around it is more likely real (a door edge)
  // than noise, so it is kept.
  std::vector<float> r(360, INF);
  r[10] = 1.2f;
  filter_scan(r);
  NEAR(r[10], 1.2f, 1e-6);
}

void test_smeared_flag_at_high_yaw_rate()
{
  auto r = flat(360, 3.0f);
  CHECK(filter_scan(r, ScanFilterParams{}, 0.10).smeared == false);
  CHECK(filter_scan(r, ScanFilterParams{}, 0.80).smeared == true);
  CHECK(filter_scan(r, ScanFilterParams{}, -0.80).smeared == true);
}

void test_usable_for_mapping_needs_confidence_and_no_smear()
{
  auto r = flat(360, 3.0f);        // fully valid
  const auto good = filter_scan(r);
  CHECK(usable_for_mapping(good));

  auto sparse = flat(360, 3.0f);
  for (int i = 0; i < 300; ++i) sparse[i] = 0.1f;   // mostly self-filtered
  const auto bad = filter_scan(sparse);
  CHECK(!usable_for_mapping(bad));

  auto r2 = flat(360, 3.0f);
  const auto smeared = filter_scan(r2, ScanFilterParams{}, 1.0);
  CHECK(!usable_for_mapping(smeared));
}

void test_empty_scan_is_handled()
{
  std::vector<float> r;
  const auto q = filter_scan(r);
  CHECK(q.total_beams == 0);
  CHECK(q.valid_beams == 0);
  CHECK(!usable_for_mapping(q));
}

void test_confidence_is_the_valid_fraction()
{
  auto r = flat(100, 3.0f);
  for (int i = 0; i < 25; ++i) r[i] = 0.1f;
  const auto q = filter_scan(r);
  NEAR(q.confidence, 0.75, 1e-9);
}
}  // namespace

int main()
{
  setvbuf(stdout, nullptr, _IONBF, 0);
  test_wall_survives();
  test_nan_and_inf_are_preserved_as_inf();
  test_zero_is_turned_into_inf_not_kept();
  test_self_filter_removes_prop_wash_ring();
  test_far_returns_are_dropped();
  test_single_beam_speckle_is_removed();
  test_a_real_doorway_edge_is_preserved();
  test_speckle_filter_wraps_around_the_seam();
  test_isolated_far_return_with_no_support_is_removed();
  test_isolated_close_return_is_kept();
  test_smeared_flag_at_high_yaw_rate();
  test_usable_for_mapping_needs_confidence_and_no_smear();
  test_empty_scan_is_handled();
  test_confidence_is_the_valid_fraction();
  if (g_fail == 0) { std::printf("PASS: all scan_filter tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
