// Tests for the landing profile.
//   g++ -std=c++17 -O2 -Iinclude test/test_landing_profile.cpp -o /tmp/lp && /tmp/lp

#include <cmath>
#include <cstdio>
#include <cstring>

#include "roxx_landing/landing_profile.hpp"

using namespace roxx_landing;  // NOLINT

namespace {
int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a " ~= " #b, __LINE__)

const LandingParams P{};

bool phase_is(const LandingCommand & c, const char * want)
{
  return std::strcmp(c.phase, want) == 0;
}

void test_aligned_high_descent_is_fast()
{
  const auto c = profile(0.80, 0.05, 0.0, 0.0);
  CHECK(phase_is(c, "descend_fast"));
  NEAR(c.descent_rate_m_s, P.descent_rate_high_m_s, 1e-12);
  NEAR(c.xy_rate_limit_m_s, P.far_xy_rate_m_s, 1e-12);
  CHECK(!c.committed);
}

void test_misaligned_high_holds_altitude_to_translate()
{
  // 0.50 m off the pad at 0.80 m: do NOT descend while chasing, or the drone clips the
  // pad frame on the way across.
  const auto c = profile(0.80, 0.50, 0.0, 0.0);
  CHECK(phase_is(c, "align"));
  NEAR(c.descent_rate_m_s, 0.0, 1e-12);
  CHECK(c.xy_rate_limit_m_s > 0.0);
}

void test_alignment_timeout_descends_anyway()
{
  // Timing out is a 100 % loss of the exit points; a 15 cm miss usually still counts.
  const auto c = profile(0.80, 0.50, P.align_timeout_s + 0.1, 0.0);
  CHECK(phase_is(c, "align_timeout_descend"));
  CHECK(c.descent_rate_m_s > 0.0);
}

void test_low_descent_slows_down()
{
  const auto c = profile(0.30, 0.02, 0.0, 0.0);
  CHECK(phase_is(c, "descend_slow"));
  NEAR(c.descent_rate_m_s, P.descent_rate_low_m_s, 1e-12);
  CHECK(c.descent_rate_m_s < P.descent_rate_high_m_s);
}

void test_near_ground_correction_is_limited_when_converging()
{
  // Drifting toward the pad (error rate negative): do not overshoot.
  const auto c = profile(0.30, 0.10, 0.0, -0.05);
  NEAR(c.xy_rate_limit_m_s, P.near_ground_xy_rate_m_s, 1e-12);
}

void test_near_ground_correction_is_wider_when_diverging()
{
  const auto c = profile(0.30, 0.10, 0.0, 0.05);
  CHECK(c.xy_rate_limit_m_s > P.near_ground_xy_rate_m_s);
}

void test_commit_height_stops_correcting()
{
  const auto c = profile(0.12, 0.08, 0.0, 0.0);
  CHECK(phase_is(c, "commit"));
  CHECK(c.committed);
  NEAR(c.xy_rate_limit_m_s, 0.0, 1e-12);
  CHECK(c.descent_rate_m_s > 0.0);
}

void test_touchdown_is_declared_once()
{
  const auto c = profile(P.touchdown_height_m, 0.0, 0.0, 0.0);
  CHECK(c.touchdown);
  CHECK(c.committed);
  NEAR(c.descent_rate_m_s, 0.0, 1e-12);
  const auto below = profile(0.0, 0.0, 0.0, 0.0);
  CHECK(below.touchdown);
}

void test_descent_rate_is_monotonic_as_it_gets_lower()
{
  // Never speed up as the ground approaches.
  double last = 1e9;
  for (double h = 0.90; h > 0.05; h -= 0.01) {
    const auto c = profile(h, 0.0, 0.0, 0.0);
    CHECK(c.descent_rate_m_s <= last + 1e-9);
    last = c.descent_rate_m_s;
  }
}

void test_lands_on_pad_geometry()
{
  // Pad radius 0.305, airframe half extent 0.15 -> 0.155 m of allowed offset.
  const double limit = P.pad_radius_m - P.airframe_half_extent_m;
  CHECK(lands_on_pad(0.0));
  CHECK(lands_on_pad(limit - 0.01));
  CHECK(lands_on_pad(limit));          // exactly at the edge still counts
  CHECK(!lands_on_pad(limit + 0.03));
  CHECK(!lands_on_pad(0.40));
}

void test_align_tolerance_is_inside_the_pad()
{
  // The tolerance must be tighter than the geometric limit, or the controller starts
  // descending on a pose from which the airframe cannot sit on the pad.
  //
  // This used to allow a 0.09 m slack, which is 90 mm of "close enough" past the point
  // where a prop hangs off the pad -- i.e. exactly the condition the test is named after.
  const double geometric_limit = P.pad_radius_m - P.airframe_half_extent_m;
  CHECK(P.align_tolerance_m <= geometric_limit);
}

void test_descent_time_is_seconds_not_minutes()
{
  const double t = descent_time_s(0.90);
  CHECK(t > 2.0);
  CHECK(t < 8.0);
}

void test_descent_time_from_a_lower_start_is_shorter()
{
  CHECK(descent_time_s(0.45) < descent_time_s(0.90));
}

void test_descent_time_at_ground_is_zero()
{
  NEAR(descent_time_s(0.02), 0.0, 1e-12);
}

void test_cross_track_error()
{
  NEAR(cross_track_error(1.0, 2.0, 1.0, 2.0), 0.0, 1e-12);
  NEAR(cross_track_error(1.0, 2.0, 4.0, 6.0), 5.0, 1e-12);
}

void test_negative_height_is_treated_as_touchdown()
{
  // If the ToF goes briefly negative (ground effect), do not command a climb.
  const auto c = profile(-0.02, 0.0, 0.0, 0.0);
  CHECK(c.touchdown);
}
}  // namespace

int main()
{
  setvbuf(stdout, nullptr, _IONBF, 0);
  test_aligned_high_descent_is_fast();
  test_misaligned_high_holds_altitude_to_translate();
  test_alignment_timeout_descends_anyway();
  test_low_descent_slows_down();
  test_near_ground_correction_is_limited_when_converging();
  test_near_ground_correction_is_wider_when_diverging();
  test_commit_height_stops_correcting();
  test_touchdown_is_declared_once();
  test_descent_rate_is_monotonic_as_it_gets_lower();
  test_lands_on_pad_geometry();
  test_align_tolerance_is_inside_the_pad();
  test_descent_time_is_seconds_not_minutes();
  test_descent_time_from_a_lower_start_is_shorter();
  test_descent_time_at_ground_is_zero();
  test_cross_track_error();
  test_negative_height_is_treated_as_touchdown();
  if (g_fail == 0) { std::printf("PASS: all landing_profile tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
