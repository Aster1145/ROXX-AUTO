// Tests for the marker pose logic.
//   g++ -std=c++17 -O2 -Iinclude test/test_marker_pose.cpp -o /tmp/mp && /tmp/mp

#include <cmath>
#include <cstdio>
#include <cstring>

#include "roxx_marker/marker_pose.hpp"

using namespace roxx_marker;  // NOLINT

namespace {
int g_fail = 0;
void ck(bool c, const char *w, int l) { if (!c) { std::printf("FAIL(%d): %s\n", l, w); ++g_fail; } }
#define CHECK(c) ck((c), #c, __LINE__)
#define NEAR(a,b,t) ck(std::abs((a)-(b))<=(t), #a " ~= " #b, __LINE__)

const Intrinsics K{};

/// Identity rotation as a row-major 3x3.
void identity(double R[9]) { R[0]=1;R[1]=0;R[2]=0;R[3]=0;R[4]=1;R[5]=0;R[6]=0;R[7]=0;R[8]=1; }

std::array<Vec2,4> unit_square() { return {{{-0.12,-0.12},{0.12,-0.12},{0.12,0.12},{-0.12,0.12}}}; }

// --- reprojection ---------------------------------------------------------
void test_reprojection_of_a_perfect_solve_is_zero()
{
  double R[9]; identity(R);
  const double t[3] = {0.0, 0.0, 2.0};
  const auto model = unit_square();
  // Project the model by hand to make the "observed" corners.
  std::array<Vec2,4> observed{};
  for (int i = 0; i < 4; ++i) {
    observed[i].x = K.cx + K.fx * model[i].x / 2.0;
    observed[i].y = K.cy + K.fy * model[i].y / 2.0;
  }
  NEAR(reprojection_rms(observed, model, K, R, t), 0.0, 1e-9);
}

void test_reprojection_grows_with_corner_error()
{
  double R[9]; identity(R);
  const double t[3] = {0.0, 0.0, 2.0};
  const auto model = unit_square();
  std::array<Vec2,4> observed{};
  for (int i = 0; i < 4; ++i) {
    observed[i].x = K.cx + K.fx * model[i].x / 2.0 + 1.0;   // 1 px right
    observed[i].y = K.cy + K.fy * model[i].y / 2.0;
  }
  NEAR(reprojection_rms(observed, model, K, R, t), 1.0, 1e-9);
}

void test_point_behind_the_camera_is_a_huge_error()
{
  double R[9]; identity(R);
  const double t[3] = {0.0, 0.0, -2.0};      // marker behind the camera
  const auto model = unit_square();
  std::array<Vec2,4> obs{};
  CHECK(reprojection_rms(obs, model, K, R, t) > 1e5);
}

// --- confidence -----------------------------------------------------------
void test_confidence_is_high_for_a_clean_close_marker()
{
  const double c = pose_confidence(0.5, 60.0);
  CHECK(c > 0.9);
}

void test_confidence_drops_with_reprojection_error()
{
  CHECK(pose_confidence(0.5, 60.0) > pose_confidence(2.0, 60.0));
  CHECK(pose_confidence(2.9, 60.0) < 0.15);
  CHECK(pose_confidence(5.0, 60.0) == 0.0);
}

void test_confidence_drops_for_a_tiny_marker_even_when_it_fits_well()
{
  // This is the subtle one: four corners 8 px apart fit *anything* with a low error, so a
  // far marker can look "clean". The size term is what stops that being reported as a
  // confident pose.
  const double far = pose_confidence(0.4, 10.0);
  const double near = pose_confidence(0.4, 60.0);
  CHECK(far < 0.1);
  CHECK(near > 0.9);
}

void test_confidence_is_zero_below_the_minimum_size()
{
  CHECK(pose_confidence(0.4, 5.0) == 0.0);
}

// --- position sigma -------------------------------------------------------
void test_position_sigma_follows_the_angular_law()
{
  // sigma_Z = Z * sigma_corner / size_px  (size_px = f * S / Z)
  // A 24 cm marker at 1 m with f = 440 is ~106 px across.
  const double size_px = K.fx * 0.24 / 1.0;
  NEAR(position_sigma_from_size(1.0, size_px), 0.20 * 1.0 / size_px, 1e-12);
  // Roughly 1.9 mm at 1 m.
  CHECK(position_sigma_from_size(1.0, size_px) < 0.005);
}

void test_position_sigma_grows_with_range()
{
  const double s1 = position_sigma_from_size(1.0, K.fx * 0.24 / 1.0);
  const double s4 = position_sigma_from_size(4.0, K.fx * 0.24 / 4.0);
  CHECK(s4 > 10.0 * s1);              // quadratic: 16x
  NEAR(s4 / s1, 16.0, 0.1);
}

void test_position_sigma_is_sane_at_the_anchor_range()
{
  // 3 m, the farthest the anchor gate allows. The gate wants <= 3 cm.
  const double size_px = K.fx * 0.24 / 3.0;
  const double s = position_sigma_from_size(3.0, size_px);
  CHECK(s < 0.03);
  CHECK(s > 0.01);
}

void test_position_sigma_rejects_a_degenerate_size()
{
  CHECK(position_sigma_from_size(2.0, 0.0) > 1.0);
  CHECK(position_sigma_from_size(0.0, 100.0) > 1.0);
}

// --- planar ambiguity ----------------------------------------------------
PoseCandidate cand(double range, double up, double rms = 0.5)
{
  return PoseCandidate{range, up, rms};
}

void test_ambiguity_picks_the_pose_with_the_normal_up()
{
  CHECK(resolve_planar_ambiguity(cand(1.0, 0.98), cand(1.0, -0.98), 0.75) == 0);
  CHECK(resolve_planar_ambiguity(cand(1.0, -0.98), cand(1.0, 0.98), 0.75) == 1);
}

void test_ambiguity_rejects_both_when_neither_is_up()
{
  // Both solutions agree the marker faces sideways: it is not a floor marker.
  CHECK(resolve_planar_ambiguity(cand(1.0, 0.1), cand(1.0, -0.1), 0.75) == -1);
}

void test_ambiguity_rejects_an_implausible_range()
{
  CHECK(resolve_planar_ambiguity(cand(20.0, 0.99), cand(1.2, 0.99), 0.75) == 1);
  CHECK(resolve_planar_ambiguity(cand(20.0, 0.99), cand(30.0, 0.99), 0.75) == -1);
}

void test_ambiguity_breaks_a_tie_on_reprojection_error()
{
  CHECK(resolve_planar_ambiguity(cand(1.0, 0.98, 2.0), cand(1.0, 0.98, 0.5), 0.75) == 1);
}

void test_ambiguity_breaks_a_near_tie_on_ground_range()
{
  // Straight-down view: the two solutions coincide, so both are plausible and their
  // errors match. Prefer the one consistent with the altitude.
  CHECK(resolve_planar_ambiguity(cand(0.80, 0.99, 0.5), cand(3.0, 0.99, 0.5), 0.75) == 0);
}

// --- gates ---------------------------------------------------------------
MarkerPose good_pose(double range, double conf, double sigma)
{
  MarkerPose p;
  p.valid = true;
  p.ground_range_m = range;
  p.confidence = conf;
  p.position_sigma_m = sigma;
  return p;
}

void test_origin_anchor_gate_is_strict()
{
  CHECK(valid_for_origin_anchor(good_pose(2.0, 0.9, 0.02)));
  CHECK(!valid_for_origin_anchor(good_pose(4.0, 0.9, 0.02)));   // too far
  CHECK(!valid_for_origin_anchor(good_pose(2.0, 0.5, 0.02)));   // not confident
  CHECK(!valid_for_origin_anchor(good_pose(2.0, 0.9, 0.10)));   // too uncertain
}

void test_origin_anchor_rejects_an_invalid_pose()
{
  auto p = good_pose(2.0, 0.9, 0.02);
  p.valid = false;
  CHECK(!valid_for_origin_anchor(p));
}

void test_landing_gate_needs_the_inner_marker()
{
  const auto p = good_pose(1.5, 0.8, 0.01);
  CHECK(valid_for_landing(p, true));
  CHECK(!valid_for_landing(p, false));
  CHECK(!valid_for_landing(good_pose(1.5, 0.4, 0.01), true));
}

void test_landing_gate_is_looser_on_range_than_anchoring()
{
  // The drone must be allowed to start descending while it still has altitude to correct
  // in, so landing accepts a pose that anchoring would refuse.
  const auto p = good_pose(3.5, 0.8, 0.04);
  CHECK(!valid_for_origin_anchor(p));
  CHECK(valid_for_landing(p, true));
}
}  // namespace

int main()
{
  setvbuf(stdout, nullptr, _IONBF, 0);
  test_reprojection_of_a_perfect_solve_is_zero();
  test_reprojection_grows_with_corner_error();
  test_point_behind_the_camera_is_a_huge_error();
  test_confidence_is_high_for_a_clean_close_marker();
  test_confidence_drops_with_reprojection_error();
  test_confidence_drops_for_a_tiny_marker_even_when_it_fits_well();
  test_confidence_is_zero_below_the_minimum_size();
  test_position_sigma_follows_the_angular_law();
  test_position_sigma_grows_with_range();
  test_position_sigma_is_sane_at_the_anchor_range();
  test_position_sigma_rejects_a_degenerate_size();
  test_ambiguity_picks_the_pose_with_the_normal_up();
  test_ambiguity_rejects_both_when_neither_is_up();
  test_ambiguity_rejects_an_implausible_range();
  test_ambiguity_breaks_a_tie_on_reprojection_error();
  test_ambiguity_breaks_a_near_tie_on_ground_range();
  test_origin_anchor_gate_is_strict();
  test_origin_anchor_rejects_an_invalid_pose();
  test_landing_gate_needs_the_inner_marker();
  test_landing_gate_is_looser_on_range_than_anchoring();
  if (g_fail == 0) { std::printf("PASS: all marker_pose tests\n"); return 0; }
  std::printf("%d FAILURE(S)\n", g_fail);
  return 1;
}
