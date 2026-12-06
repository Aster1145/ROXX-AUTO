// Unit tests for roxx_vio/imu_feature_prediction.hpp
//
// These deliberately run without ROS so they can be built and run on a laptop or in
// CI.  They pin down the sign conventions, which is the only part of VIO that cannot
// be debugged from a log after the fact.
//
// Build & run standalone:
//     g++ -std=c++17 -Iinclude test/test_imu_prediction.cpp -o /tmp/t && /tmp/t

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "roxx_vio/imu_feature_prediction.hpp"

namespace
{

int g_failures = 0;

void check(bool cond, const char * what, int line)
{
  if (!cond) {
    std::printf("FAIL (line %d): %s\n", line, what);
    ++g_failures;
  }
}

#define CHECK(cond) check((cond), #cond, __LINE__)
#define CHECK_NEAR(a, b, tol) \
  check(std::abs((a) - (b)) <= (tol), #a " ~= " #b, __LINE__)

using namespace roxx_vio;  // NOLINT

const CameraIntrinsics K{440.0, 440.0, 320.0, 240.0, 640, 480};

// --------------------------------------------------------------------------- //
void test_identity_rotation_keeps_the_pixel()
{
  GyroInterval zero{{0.0, 0.0, 0.0}, 0.033};
  const Prediction p = predict_feature(320.0, 240.0, 2.0, zero, K);
  CHECK(p.valid);
  CHECK_NEAR(p.u, 320.0, 1e-9);
  CHECK_NEAR(p.v, 240.0, 1e-9);
  CHECK_NEAR(p.reprojection_px, 0.0, 1e-9);
}

// --------------------------------------------------------------------------- //
void test_yaw_right_moves_the_feature_left()
{
  // Optical frame is (+X right, +Y down, +Z forward).  A positive rate about +Y is
  // a right-hand rotation about the DOWN axis, which seen from above is CLOCKWISE:
  // a yaw to the RIGHT.  A world-fixed point straight ahead then appears to the
  // LEFT of the new image, i.e. u decreases.
  // 20 deg keeps a point that was on the axis inside a 640 px wide image: at
  // fx = 440 px, 20 deg is 440 * tan(20 deg) = 160 px, comfortably in frame.
  GyroInterval yaw_right{{0.0, 1.0, 0.0}, 20.0 * M_PI / 180.0};
  const Prediction p = predict_feature(320.0, 240.0, 2.0, yaw_right, K);
  CHECK(p.valid);
  CHECK(p.u < 320.0 - 100.0);
  CHECK_NEAR(p.v, 240.0, 1e-6);
}

// --------------------------------------------------------------------------- //
void test_yaw_rate_magnitude_matches_pixel_motion()
{
  // 90 deg/s for 33 ms = 3 deg.  A feature on the optical axis then sits 3 deg off
  // axis, and with fx = 440 px the shift is 440 * tan(3 deg) = 23 px.
  const double rate = M_PI / 2.0;
  const double dt = 0.033;
  GyroInterval g{{0.0, rate, 0.0}, dt};
  const Prediction p = predict_feature(320.0, 240.0, 2.0, g, K);
  CHECK(p.valid);
  const double expected = 440.0 * std::tan(rate * dt);
  CHECK_NEAR(p.u - 320.0, -expected, 0.5);
}

// --------------------------------------------------------------------------- //
void test_fast_rotation_would_be_lost_without_prediction()
{
  // The whole point of this header: with a 21x21 KLT window (+-10 px) an unpredicted
  // feature moving 23 px is lost.  Prediction re-centres the window.
  GyroInterval g{{0.0, M_PI / 2.0, 0.0}, 0.033};
  const Prediction p = predict_feature(320.0, 240.0, 2.0, g, K);
  CHECK(p.valid);
  CHECK(std::abs(p.u - 320.0) > 10.0);
}

// --------------------------------------------------------------------------- //
void test_pitch_up_moves_the_feature_down()
{
  // Positive rate about +X (the RIGHT axis) tilts the optical axis UP.  A
  // world-fixed point straight ahead then appears LOWER in the image: v increases.
  // 10 deg up: v moves by fy * tan(10 deg) = 78 px, still in the 480 px frame.
  GyroInterval pitch_up{{1.0, 0.0, 0.0}, 10.0 * M_PI / 180.0};
  const Prediction p = predict_feature(320.0, 240.0, 2.0, pitch_up, K);
  CHECK(p.valid);
  CHECK(p.v > 240.0 + 50.0);
  CHECK_NEAR(p.u, 320.0, 1e-6);
}

// --------------------------------------------------------------------------- //
void test_roll_leaves_the_optical_axis_fixed()
{
  // Rotation about +Z is ROLL about the optical axis.  A feature dead ahead lies on
  // that axis, so it must not move at all.  This is the test that would have caught
  // the "+Z is yaw" mistake, which is invisible for this specific point but wrong
  // for every off-axis point -- see the off-axis roll test below.
  GyroInterval roll{{0.0, 0.0, 2.0}, 0.3};
  const Prediction p = predict_feature(320.0, 240.0, 2.0, roll, K);
  CHECK(p.valid);
  CHECK_NEAR(p.u, 320.0, 1e-6);
  CHECK_NEAR(p.v, 240.0, 1e-6);
}

// --------------------------------------------------------------------------- //
void test_roll_rotates_off_axis_features_about_the_image_centre()
{
  // A feature right of centre must swing downwards/around under a positive roll
  // about the optical axis, staying at the same radius from the centre.
  GyroInterval roll{{0.0, 0.0, 1.0}, M_PI / 2.0};
  const Prediction p = predict_feature(420.0, 240.0, 2.0, roll, K);
  CHECK(p.valid);
  const double r_before = std::hypot(420.0 - 320.0, 240.0 - 240.0);
  const double r_after = std::hypot(p.u - 320.0, p.v - 240.0);
  CHECK_NEAR(r_after, r_before, 1.0);
  // A +Z (counter-clockwise in the image, since +Y is down) camera roll moves a
  // world-fixed point that was to the RIGHT of centre UPWARDS in the image.
  CHECK(p.v < 240.0);
}

// --------------------------------------------------------------------------- //
void test_feature_behind_camera_is_rejected()
{
  // 180 deg yaw puts a forward point behind the camera: no valid prediction.
  GyroInterval g{{0.0, 1.0, 0.0}, M_PI};
  const Prediction p = predict_feature(320.0, 240.0, 2.0, g, K);
  CHECK(!p.valid);
}

// --------------------------------------------------------------------------- //
void test_feature_leaving_the_image_is_rejected()
{
  // A large yaw pushes a feature off the edge of the image; border_px = 8.
  GyroInterval g{{0.0, 1.0, 0.0}, 1.2};
  bool any_rejected = false;
  for (double u = 300.0; u <= 340.0; u += 10.0) {
    const Prediction p = predict_feature(u, 240.0, 0.5, g, K);
    if (!p.valid) {
      any_rejected = true;
    }
  }
  CHECK(any_rejected);
}

// --------------------------------------------------------------------------- //
void test_non_positive_depth_is_rejected()
{
  GyroInterval g{{0.0, 0.0, 0.1}, 0.033};
  CHECK(!predict_feature(320.0, 240.0, 0.0, g, K).valid);
  CHECK(!predict_feature(320.0, 240.0, -1.0, g, K).valid);
}

// --------------------------------------------------------------------------- //
void test_zero_interval_is_rejected()
{
  GyroInterval g{{1.0, 2.0, 3.0}, 0.0};
  CHECK(!predict_feature(320.0, 240.0, 2.0, g, K).valid);
}

// --------------------------------------------------------------------------- //
void test_rotation_matrix_is_orthonormal_and_det_one()
{
  const Mat3 R = rodrigues({0.3, -0.5, 0.8}, 0.7);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      double dot = 0.0;
      for (int k = 0; k < 3; ++k) {
        dot += R[i][k] * R[j][k];
      }
      CHECK_NEAR(dot, (i == j) ? 1.0 : 0.0, 1e-12);
    }
  }
  const double det =
    R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) -
    R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
    R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
  CHECK_NEAR(det, 1.0, 1e-12);
}

// --------------------------------------------------------------------------- //
void test_rotation_is_invertible()
{
  const Mat3 R = rodrigues({1.0, 2.0, -0.5}, 0.9);
  const Mat3 Rt = rodrigues({1.0, 2.0, -0.5}, -0.9);
  const Mat3 I = mat_mul(R, Rt);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      CHECK_NEAR(I[i][j], (i == j) ? 1.0 : 0.0, 1e-12);
    }
  }
}

// --------------------------------------------------------------------------- //
void test_predict_tracks_reports_survivors()
{
  std::vector<FeatureTrack> tracks = {
    {320.0, 240.0, 2.0, 5, false},
    {100.0, 100.0, 1.5, 3, false},
  };
  GyroInterval g{{0.0, 0.0, 0.0}, 0.033};
  const std::size_t n = predict_tracks(tracks, g, K);
  CHECK(n == 2);
  CHECK(tracks[0].predicted);
  CHECK_NEAR(tracks[0].u, 320.0, 1e-9);
}

// --------------------------------------------------------------------------- //
void test_bearing_project_round_trip()
{
  for (double u : {100.0, 320.0, 600.0}) {
    for (double v : {60.0, 240.0, 430.0}) {
      const Vec3 b = K.bearing(u, v);
      double u2 = 0, v2 = 0;
      CHECK(K.project(b, &u2, &v2));
      CHECK_NEAR(u2, u, 1e-9);
      CHECK_NEAR(v2, v, 1e-9);
    }
  }
}

}  // namespace

int main()
{
  test_identity_rotation_keeps_the_pixel();
  test_yaw_right_moves_the_feature_left();
  test_yaw_rate_magnitude_matches_pixel_motion();
  test_fast_rotation_would_be_lost_without_prediction();
  test_pitch_up_moves_the_feature_down();
  test_roll_leaves_the_optical_axis_fixed();
  test_roll_rotates_off_axis_features_about_the_image_centre();
  test_feature_behind_camera_is_rejected();
  test_feature_leaving_the_image_is_rejected();
  test_non_positive_depth_is_rejected();
  test_zero_interval_is_rejected();
  test_rotation_matrix_is_orthonormal_and_det_one();
  test_rotation_is_invertible();
  test_predict_tracks_reports_survivors();
  test_bearing_project_round_trip();

  if (g_failures == 0) {
    std::printf("PASS: all imu_feature_prediction tests\n");
    return 0;
  }
  std::printf("%d FAILURE(S)\n", g_failures);
  return 1;
}
