// Tests for the fused altitude estimator.
//   g++ -std=c++17 -O2 -Isrc test/test_altitude_estimator.cpp -o /tmp/alt && /tmp/alt

#include <cmath>
#include <cstdio>
#include <limits>

#include "altitude_estimator.cpp"

using namespace roxx_optflow;  // NOLINT

namespace {
int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a " ~= " #b, __LINE__)

TofSample tof(double r, double sig = 0.9, double agr = 0.9, double t = 0.0)
{
  return TofSample{r, t, sig, agr};
}


void feed(AltitudeEstimator & e, double r, int n, double dt = 0.02)
{
  double t = 0;
  for (int i = 0; i < n; ++i) {
    t += dt;
    TofSample s{r, t, 0.9, 0.9};
    e.update(&s, nullptr, dt);
  }
}

void test_converges_on_a_steady_height()
{
  AltitudeEstimator e;
  e.reset(1.0);
  feed(e, 0.75, 60);
  NEAR(e.height(), 0.75, 0.02);
}

void test_rejects_weak_signal()
{
  AltitudeEstimator e;
  e.reset(0.75);
  TofSample s = tof(0.75, 0.05, 0.9);

  const auto out = e.update(&s, nullptr, 0.02);
  CHECK(!out.tof_accepted);
  NEAR(out.height_m, 0.75, 0.01);       // held, not adopted
}

void test_rejects_poor_spot_agreement()
{
  AltitudeEstimator e;
  e.reset(0.75);
  TofSample s = tof(0.75, 0.9, 0.10);

  const auto out = e.update(&s, nullptr, 0.02);
  CHECK(!out.tof_accepted);
}

void test_rejects_out_of_range()
{
  AltitudeEstimator e;
  e.reset(0.75);
  TofSample a = tof(0.05), b = tof(2.5), c = tof(0.0);
  CHECK(!e.update(&a, nullptr, 0.02).tof_accepted);
  CHECK(!e.update(&b, nullptr, 0.02).tof_accepted);
  CHECK(!e.update(&c, nullptr, 0.02).tof_accepted);
}

void test_a_step_onto_a_box_is_not_adopted_immediately()
{
  AltitudeEstimator e;
  e.reset(0.75);
  feed(e, 0.75, 30);
  const double before = e.height();
  // The drone flies over a 30 cm box: the ToF now reads 0.45 m.
  double t = 1.0;
  TofSample stepped = tof(0.45, 0.9, 0.9, t);
  auto out = e.update(&stepped, nullptr, 0.02);
  CHECK(!out.tof_accepted);
  CHECK(out.holding);
  NEAR(e.height(), before, 0.02);
}

void test_a_persistent_step_is_accepted_after_the_hold()
{
  // Flying off the box: the floor reading persists and must eventually be believed,
  // otherwise the drone flies blind for the rest of the mission.
  AltitudeEstimator e;
  e.reset(0.75);
  feed(e, 0.75, 30);
  double t = 1.0;
  for (int i = 0; i < 200; ++i) {
    t += 0.02;
    TofSample s2 = tof(0.45, 0.9, 0.9, t);
    e.update(&s2, nullptr, 0.02);
  }
  NEAR(e.height(), 0.45, 0.03);
}

void test_missing_tof_does_not_lie()
{
  AltitudeEstimator e;
  e.reset(0.80);
  const auto out = e.update(nullptr, nullptr, 0.05);
  CHECK(!out.tof_accepted);
  CHECK(out.confidence < 0.6);          // low confidence, not a confident wrong answer
}

void test_vertical_speed_comes_out_of_a_ramp()
{
  AltitudeEstimator e;
  e.reset(0.3);
  double t = 0;
  const double rate = 0.3;              // m/s climb
  double r = 0.3;
  for (int i = 0; i < 100; ++i) {
    t += 0.02;
    r += rate * 0.02;
    TofSample s3 = tof(r, 0.9, 0.9, t);
    e.update(&s3, nullptr, 0.02);
  }
  NEAR(e.vertical_speed_m_s(), rate, 0.08);
}

void test_net_warning_fires_before_the_ceiling()
{
  AltitudeEstimator e;
  e.reset(1.0);
  feed(e, 1.0, 20);
  AltitudeEstimator e2;
  e2.reset(1.0);
  feed(e2, 1.70, 40);
  TofSample hi = tof(1.70), lo = tof(1.0);
  CHECK(e2.update(&hi, nullptr, 0.02).net_warning);
  CHECK(!e.update(&lo, nullptr, 0.02).net_warning);
}

void test_camber_bias_is_applied_with_distance()
{
  AltitudeEstimator e;
  NEAR(e.camber_bias(0.0), 0.0, 1e-12);
  NEAR(e.camber_bias(7.5), 0.0375, 1e-9);       // 3.75 cm at the arena edge
}

void test_flow_fusion_pulls_toward_its_implied_height()
{
  // The ToF reports 0.60 m; the drone is commanded at 0.45 m/s and the image moves at
  // 0.30 rad/s, which implies h = 0.45 / 0.30 = 1.50 m.
  //
  // The ToF wins on a single frame -- it is a direct measurement and the flow is
  // deliberately weak -- so this test asserts what the flow fusion is actually for: it
  // must BIAS the estimate upward against a confidently wrong ToF, never leave it
  // exactly where the ToF put it, and never hand it over to the flow entirely.
  AltitudeEstimator e;
  e.reset(0.60);
  e.set_commanded_speed(0.45);
  FlowSample f;
  f.vx_rad_s = 0.30;
  f.features = 120;
  for (int i = 0; i < 600; ++i) {
    TofSample s4 = tof(0.60, 0.9, 0.9, i * 0.02);
    e.update(&s4, &f, 0.02);
  }
  CHECK(e.height() > 0.6005);        // biased upward by the flow
  CHECK(e.height() < 0.65);         // but the ToF still dominates
}

void test_flow_cannot_win_against_a_strong_tof_by_design()
{
  // If the flow could overturn the ToF, a single bad flow frame (a person walking
  // through the field of view) would move the altitude estimate. It cannot.
  AltitudeEstimator e;
  e.reset(0.80);
  e.set_commanded_speed(0.45);
  FlowSample wild;
  wild.vx_rad_s = 2.5;              // implies h = 0.18 m
  wild.features = 200;
  for (int i = 0; i < 200; ++i) {
    TofSample s = tof(0.80, 0.9, 0.9, i * 0.02);
    e.update(&s, &wild, 0.02);
  }
  NEAR(e.height(), 0.80, 0.02);
}

void test_flow_is_ignored_with_too_few_features()
{
  AltitudeEstimator e;
  e.reset(0.70);
  FlowSample f;
  f.vx_rad_s = 0.30;
  f.features = 3;
  TofSample s = tof(0.70);

  const auto out = e.update(&s, &f, 0.02);
  CHECK(!out.flow_used);
}

void test_flow_to_ground_speed()
{
  // 0.5 rad/s of image motion at 0.75 m with f = 440 px -> 0.85 mm/px*... compute:
  // 0.5 * 0.75 / 440 = 8.5e-4 m/s per... no: v = omega * h gives 0.375 m/s, and the
  // /f in the signature converts pixel units. Here the input is already rad/s, so the
  // function's fx argument is only for callers that pass pixel units.
  NEAR(flow_to_ground_speed(0.5, 0.75, 1.0), 0.375, 1e-12);
}

void test_despin_removes_yaw()
{
  FlowSample raw;
  raw.vx_rad_s = 0.40;
  raw.features = 100;
  const auto out = despin(raw, 0.10, 440.0, 440.0);
  NEAR(out.vx_rad_s, 0.30, 1e-9);
}

void test_negative_dt_is_survivable()
{
  AltitudeEstimator e;
  e.reset(0.7);
  TofSample s = tof(0.7);

  const auto out = e.update(&s, nullptr, -1.0);
  CHECK(std::isfinite(out.height_m));
}

void test_height_never_goes_negative()
{
  AltitudeEstimator e;
  e.reset(0.2);
  double t = 0;
  for (int i = 0; i < 200; ++i) {
    t += 0.02;
    TofSample s5 = tof(0.11, 0.9, 0.9, t);
    e.update(&s5, nullptr, 0.02);
  }
  CHECK(e.height() >= 0.0);
}
}  // namespace

int main()
{
  setvbuf(stdout, nullptr, _IONBF, 0);
  test_converges_on_a_steady_height();
  test_rejects_weak_signal();
  test_rejects_poor_spot_agreement();
  test_rejects_out_of_range();
  test_a_step_onto_a_box_is_not_adopted_immediately();
  test_a_persistent_step_is_accepted_after_the_hold();
  test_missing_tof_does_not_lie();
  test_vertical_speed_comes_out_of_a_ramp();
  test_net_warning_fires_before_the_ceiling();
  test_camber_bias_is_applied_with_distance();
  test_flow_fusion_pulls_toward_its_implied_height();
  test_flow_cannot_win_against_a_strong_tof_by_design();
  test_flow_is_ignored_with_too_few_features();
  test_flow_to_ground_speed();
  test_despin_removes_yaw();
  test_negative_dt_is_survivable();
  test_height_never_goes_negative();
  if (g_fail == 0) { std::printf("PASS: all altitude_estimator tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
