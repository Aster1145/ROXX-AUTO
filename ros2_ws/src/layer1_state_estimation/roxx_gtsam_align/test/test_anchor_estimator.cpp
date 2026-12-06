// Tests for the map->odom anchor estimator.
//   g++ -std=c++17 -O2 -Iinclude test/test_anchor_estimator.cpp -o /tmp/anchor && /tmp/anchor

#include <cmath>
#include <cstdio>
#include <random>

#include "roxx_gtsam_align/anchor_estimator.hpp"

using namespace roxx_gtsam_align;  // NOLINT

namespace {
int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a " ~= " #b, __LINE__)

// The marker is at map (0,0,0). If odom->map is T, then the marker measured in odom
// is T_inv... careful: marker_in_odom = odom_T_map * (0,0,0) = translation of odom_T_map.
// map_T_odom = inverse(odom_T_map).  We feed marker_in_odom and expect
// estimate() == inverse(marker_in_odom).
Rigid2 marker_from_map_T_odom(const Rigid2 & map_T_odom)
{
  return map_T_odom.inverse();
}

void test_single_observation_is_the_inverse()
{
  AnchorEstimator est;
  const Rigid2 truth{1.2, -0.4, 0.35};        // map_T_odom
  CHECK(est.observe(marker_from_map_T_odom(truth)));
  NEAR(est.estimate().x, truth.x, 1e-12);
  NEAR(est.estimate().y, truth.y, 1e-12);
  NEAR(est.estimate().yaw, truth.yaw, 1e-12);
}

void test_cannot_lock_before_enough_observations()
{
  AnchorEstimator est;                        // min 5
  const Rigid2 truth{0.5, 0.5, 0.1};
  for (int i = 0; i < 4; ++i) est.observe(marker_from_map_T_odom(truth));
  CHECK(!est.lock());
  CHECK(!est.locked());
  est.observe(marker_from_map_T_odom(truth));
  CHECK(est.lock());
  CHECK(est.locked());
}

void test_lock_is_idempotent_so_the_origin_cannot_move_mid_mission()
{
  AnchorEstimator est;
  const Rigid2 truth{0.3, 0.1, 0.05};
  for (int i = 0; i < 6; ++i) est.observe(marker_from_map_T_odom(truth));
  CHECK(est.lock());
  const Rigid2 before = est.estimate();
  CHECK(!est.lock());                         // second call refused
  NEAR(est.estimate().x, before.x, 1e-12);
  // ... and a completely different observation does not teleport the map.
  est.observe(marker_from_map_T_odom(Rigid2{9.0, 9.0, 1.0}));
  NEAR(est.estimate().x, before.x, 0.01);
}

void test_noise_averages_down()
{
  AnchorEstimator est;
  const Rigid2 truth{2.0, -1.0, 0.2};
  std::mt19937 rng(11);
  std::normal_distribution<double> n(0.0, 0.02);   // 2 cm PnP noise
  for (int i = 0; i < 40; ++i) {
    Rigid2 noisy = truth;
    noisy.x += n(rng);
    noisy.y += n(rng);
    noisy.yaw += n(rng) * 0.5;
    const Rigid2 cand = marker_from_map_T_odom(noisy);
    est.observe(cand);
  }
  // With 40 samples of 2 cm noise the mean should be within ~1 cm.
  NEAR(est.estimate().x, truth.x, 0.012);
  NEAR(est.estimate().y, truth.y, 0.012);
}

void test_a_wildly_bad_pnp_solve_is_rejected()
{
  AnchorEstimator est;
  const Rigid2 truth{0.0, 0.0, 0.0};
  for (int i = 0; i < 6; ++i) est.observe(marker_from_map_T_odom(truth));
  const std::size_t before = est.observations();
  // A marker "seen" 1.5 m away from where it actually is: an occluded corner.
  const bool accepted = est.observe(marker_from_map_T_odom(Rigid2{1.5, 0.0, 0.0}));
  CHECK(!accepted);
  CHECK(est.rejected() == 1);
  CHECK(est.observations() == before);            // rejected ones do not count
}

void test_locked_anchor_moves_slowly()
{
  AnchorEstimator est;
  const Rigid2 truth{0.0, 0.0, 0.0};
  for (int i = 0; i < 6; ++i) est.observe(marker_from_map_T_odom(truth));
  CHECK(est.lock());

  // 10 cm of apparent drift: after one observation the estimate must move only 2 %
  // of it, i.e. 2 mm, so no tag published a second ago can be contradicted.
  est.observe(marker_from_map_T_odom(Rigid2{0.10, 0.0, 0.0}));
  CHECK(est.estimate().x > 0.0);
  CHECK(est.estimate().x < 0.01);

  // Over many observations it does converge on the new reality.
  for (int i = 0; i < 300; ++i) est.observe(marker_from_map_T_odom(Rigid2{0.10, 0.0, 0.0}));
  NEAR(est.estimate().x, 0.10, 0.01);
}

void test_locked_anchor_refuses_to_run_away()
{
  AnchorEstimator est([]{ AnchorEstimator::Params p; p.max_lock_correction_m = 0.05; return p; }());
  for (int i = 0; i < 6; ++i) est.observe(marker_from_map_T_odom(Rigid2{0.0, 0.0, 0.0}));
  CHECK(est.lock());
  // 30 cm of drift: inside the outlier gate (so it is not simply rejected) but well
  // past the 5 cm total-correction budget. The estimator must saturate, not follow.
  for (int i = 0; i < 400; ++i) est.observe(marker_from_map_T_odom(Rigid2{0.30, 0.0, 0.0}));
  CHECK(est.lock_drift_m() <= 0.05 + 1e-9);
  CHECK(est.clamped() > 0);
}

void test_compose_and_inverse_are_consistent()
{
  const Rigid2 a{1.0, 2.0, 0.7};
  const Rigid2 b{-0.5, 0.25, -1.2};
  const Rigid2 ab = a.compose(b);
  const Rigid2 back = ab.compose(b.inverse());
  NEAR(back.x, a.x, 1e-9);
  NEAR(back.y, a.y, 1e-9);
  NEAR(back.yaw, a.yaw, 1e-9);
}

void test_yaw_wraps_across_pi()
{
  AnchorEstimator est;
  // An anchor at yaw just below +pi.
  const Rigid2 truth{0.0, 0.0, 3.10};
  for (int i = 0; i < 6; ++i) est.observe(marker_from_map_T_odom(truth));
  CHECK(est.lock());
  // An observation just above -pi, which is 0.08 rad away, not 6.2 rad away.
  const bool ok = est.observe(marker_from_map_T_odom(Rigid2{0.0, 0.0, -3.10}));
  CHECK(ok);
}

void test_zero_observation_does_not_crash()
{
  AnchorEstimator est;
  CHECK(!est.lock());
  CHECK(est.observations() == 0);
  CHECK(est.lock_drift_m() == 0.0);
}
}  // namespace

int main()
{
  setvbuf(stdout, nullptr, _IONBF, 0);
  test_single_observation_is_the_inverse();
  test_cannot_lock_before_enough_observations();
  test_lock_is_idempotent_so_the_origin_cannot_move_mid_mission();
  test_noise_averages_down();
  test_a_wildly_bad_pnp_solve_is_rejected();
  test_locked_anchor_moves_slowly();
  test_locked_anchor_refuses_to_run_away();
  test_compose_and_inverse_are_consistent();
  test_yaw_wraps_across_pi();
  test_zero_observation_does_not_crash();
  if (g_fail == 0) { std::printf("PASS: all anchor_estimator tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
