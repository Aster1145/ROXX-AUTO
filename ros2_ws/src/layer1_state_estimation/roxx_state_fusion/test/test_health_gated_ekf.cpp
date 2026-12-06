// Standalone tests for the health-gated EKF (no ROS required).
//
//     g++ -std=c++17 -Isrc test/test_health_gated_ekf.cpp -o /tmp/ekf && /tmp/ekf

#include <cmath>
#include <cstdio>
#include <vector>

#include "health_gated_ekf.cpp"

using namespace roxx_state_fusion;  // NOLINT

namespace {
int g_failures = 0;
void check(bool c, const char * w, int line) {
  if (!c) { std::printf("FAIL (line %d): %s\n", line, w); ++g_failures; }
}
#define CHECK(c) check((c), #c, __LINE__)
#define CHECK_NEAR(a, b, tol) check(std::abs((a)-(b)) <= (tol), #a " ~= " #b, __LINE__)

const std::vector<std::vector<double>> H_XY = {{1,0,0},{0,1,0}};
const std::vector<std::vector<double>> H_XY_YAW = {{1,0,0},{0,1,0},{0,0,1}};
std::vector<std::vector<double>> R(double s) {
  return {{s*s,0,0},{0,s*s,0},{0,0,(s*0.5)*(s*0.5)}};
}
std::vector<std::vector<double>> R2(double s) {
  return {{s*s,0},{0,s*s}};
}

// --------------------------------------------------------------------------
void test_prediction_integrates_forward_motion() {
  HealthGatedEkf ekf;
  ekf.predict(0.5, 0.0, 0.0, 2.0);      // 0.5 m/s forward for 2 s, yaw 0 -> +X
  CHECK_NEAR(ekf.state().x, 1.0, 1e-9);
  CHECK_NEAR(ekf.state().y, 0.0, 1e-9);
}

void test_prediction_respects_yaw() {
  HealthGatedEkf ekf;
  ekf.mutable_state().yaw = M_PI / 2;   // facing +Y
  ekf.predict(0.5, 0.0, 0.0, 2.0);
  CHECK_NEAR(ekf.state().x, 0.0, 1e-9);
  CHECK_NEAR(ekf.state().y, 1.0, 1e-9);
}

void test_covariance_grows_when_dead_reckoning() {
  HealthGatedEkf ekf;
  const double before = ekf.position_sigma();
  for (int i = 0; i < 100; ++i) ekf.predict(0.4, 0.0, 0.0, 0.1);
  CHECK(ekf.position_sigma() > before);
}

void test_good_measurement_pulls_the_state() {
  HealthGatedEkf ekf;
  for (int i = 0; i < 5; ++i) ekf.predict(0.5, 0.0, 0.0, 0.1);
  const bool ok = ekf.update(Source::kVio, {0.25, 0.0}, H_XY, R2(0.02), 0.1);
  CHECK(ok);
  CHECK(ekf.state().x > 0.05);
}

void test_yaw_innovation_is_wrapped() {
  HealthGatedEkf ekf;
  ekf.mutable_state().yaw = 3.10;       // just under +pi
  const bool ok = ekf.update(Source::kVio, {0.0, 0.0, -3.10}, H_XY_YAW, R(0.05), 0.1);
  CHECK(ok);
  // The shortest path from 3.10 to -3.10 is +0.18 rad across the wrap, so yaw must
  // move towards +pi and wrap, never jump backwards by 6 rad.
  CHECK(std::abs(HealthGatedEkf::wrap(ekf.state().yaw - M_PI)) < 0.5);
}

void test_wild_outlier_is_refused() {
  HealthGatedEkf ekf;
  ekf.mutable_state().x = 0.0;
  // A source that keeps claiming x = 50 m: the gate must clamp its influence.
  for (int i = 0; i < 20; ++i) ekf.update(Source::kVio, {50.0, 0.0}, H_XY, R2(0.02), 0.1);
  CHECK(ekf.state().x < 0.05);        // the 50 m claim must move the state at all
  CHECK(ekf.health().at(Source::kVio).inflation >= 25.0);
}

void test_healthy_source_is_not_inflated() {
  HealthGatedEkf ekf;
  for (int i = 0; i < 10; ++i) {
    ekf.predict(0.0, 0.0, 0.0, 0.1);
    ekf.update(Source::kVio, {0.0, 0.0}, H_XY, R2(0.02), 0.1);
  }
  CHECK_NEAR(ekf.health().at(Source::kVio).inflation, 1.0, 1e-6);
}

void test_trust_returns_slowly_after_an_outlier_burst() {
  HealthGatedEkf ekf;
  for (int i = 0; i < 10; ++i) ekf.update(Source::kVio, {9.0, 9.0}, H_XY, R2(0.02), 0.1);
  const double inflated = ekf.health().at(Source::kVio).inflation;
  CHECK(inflated > 1.5);
  // one good measurement must NOT restore full trust
  ekf.update(Source::kVio, {0.0, 0.0}, H_XY, R2(0.02), 0.1);
  CHECK(ekf.health().at(Source::kVio).inflation >= inflated * 0.5);
}

void test_covariance_stays_symmetric_and_positive() {
  HealthGatedEkf ekf;
  for (int i = 0; i < 50; ++i) {
    ekf.predict(0.3, 0.0, 0.1, 0.1);
    ekf.update(Source::kVio, {0.03, 0.0}, H_XY, R2(0.02), 0.1);
    ekf.update(Source::kLidarOdom, {0.0, 0.02}, H_XY, R2(0.05), 0.1);
  }
  const auto & P = ekf.covariance();
  CHECK_NEAR(P[0][1], P[1][0], 1e-12);
  CHECK_NEAR(P[0][2], P[2][0], 1e-12);
  CHECK(P[0][0] > 0);
  CHECK(P[1][1] > 0);
  CHECK(P[2][2] > 0);
}

void test_localisation_is_untrustworthy_when_everything_is_suspect() {
  HealthGatedEkf ekf;
  for (int i = 0; i < 100; ++i) {
    ekf.predict(0.5, 0.0, 0.0, 0.1);
    ekf.update(Source::kVio, {100.0, 100.0}, H_XY, R2(0.02), 0.1);
  }
  CHECK(!ekf.localisation_trustworthy());
}

void test_localisation_trustworthy_in_the_good_case() {
  HealthGatedEkf ekf;
  for (int i = 0; i < 100; ++i) {
    ekf.predict(0.0, 0.0, 0.0, 0.05);
    ekf.update(Source::kVio, {0.0, 0.0}, H_XY, R2(0.02), 0.05);
  }
  CHECK(ekf.localisation_trustworthy());
}

void test_nan_measurement_is_refused() {
  HealthGatedEkf ekf;
  const double nan = std::nan("");
  // NaN must be refused.  Note that `nan > 1e6` is false, so this needs an explicit
  // finiteness check, not just a magnitude threshold.
  const bool ok = ekf.update(Source::kVio, {nan, 0.0}, H_XY, R2(0.02), 0.1);
  CHECK(!ok);
  CHECK_NEAR(ekf.state().x, 0.0, 1e-12);
}

void test_wrap_handles_multiple_turns() {
  CHECK_NEAR(HealthGatedEkf::wrap(3 * M_PI), M_PI, 1e-9);
  // wrap(-3pi) == -pi == +pi (same angle); compare as an angle difference so the
  // branch taken by the while-loops does not matter.
  CHECK_NEAR(std::abs(HealthGatedEkf::wrap(-3 * M_PI)), M_PI, 1e-9);
  CHECK_NEAR(HealthGatedEkf::wrap(0.5), 0.5, 1e-12);
}

}  // namespace

int main() {
  test_prediction_integrates_forward_motion();
  test_prediction_respects_yaw();
  test_covariance_grows_when_dead_reckoning();
  test_good_measurement_pulls_the_state();
  test_yaw_innovation_is_wrapped();
  test_wild_outlier_is_refused();
  test_healthy_source_is_not_inflated();
  test_trust_returns_slowly_after_an_outlier_burst();
  test_covariance_stays_symmetric_and_positive();
  test_localisation_is_untrustworthy_when_everything_is_suspect();
  test_localisation_trustworthy_in_the_good_case();
  test_nan_measurement_is_refused();
  test_wrap_handles_multiple_turns();
  if (g_failures == 0) { std::printf("PASS: all health_gated_ekf tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_failures);
  return 1;
}
