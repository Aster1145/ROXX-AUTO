// roxx_vio/imu_feature_prediction.hpp
//
// IMU-aided feature prediction for the stereo VIO front-end (Paper #27 in the
// TRL-1 reading list: IMU pre-integration for feature tracking).
//
// WHY THIS EXISTS
// ---------------
// A plain frame-to-frame KLT tracker loses feature tracks when the drone yaws fast
// in a 1 m corridor.  At 90 deg/s and 30 fps that is 3 deg per frame, and a corner
// feature can move more than the 21x21 search window between consecutive images --
// the track dies, the VIO drops to 4-5 features, and the state estimator starts
// coasting on IMU alone.  In a 1 m corridor, coasting is how you hit a wall.
//
// The fix is standard in the VIO literature and is what this header implements: use
// the IMU's gyro (integrated over the frame interval) to *predict* where each feature
// will land, and take the KLT search window centred there instead of at the last
// pixel.  Prediction turns a 3 deg/frame rotation into a sub-pixel correction.
//
// This header is deliberately header-only and free of OpenCV so it can be unit
// tested against synthetic pixel motion on a laptop, which is where the sign
// conventions get nailed down.
//
// Frame conventions (camera optical: +X right, +Y DOWN, +Z forward):
//
//   * rate about +X : right-hand rotation about the "right" axis.  Positive tilts
//                     the optical axis UP, i.e. a PITCH UP.  A world-fixed point
//                     then appears LOWER in the image (v increases).
//   * rate about +Y : right-hand rotation about the "down" axis.  Seen from above
//                     that is clockwise, i.e. a YAW RIGHT.  A world-fixed point
//                     then appears LEFT in the image (u decreases).
//   * rate about +Z : ROLL about the optical axis.  A point on the optical axis
//                     does not move at all; off-axis points rotate in a circle
//                     about the image centre.
//
// The yaw axis in the optical frame is +Y, not +Z.  That one sentence is worth
// reading twice: treating +Z as yaw produces a prediction that is identically
// correct for a point dead ahead (it is on the axis) and increasingly wrong
// towards the image edges -- the exact failure mode that survives a bench test and
// only shows up in flight.  test_imu_prediction.cpp asserts each convention above.

#ifndef ROXX_VIO__IMU_FEATURE_PREDICTION_HPP_
#define ROXX_VIO__IMU_FEATURE_PREDICTION_HPP_

#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace roxx_vio
{

struct Vec3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};

  Vec3 operator+(const Vec3 & o) const {return {x + o.x, y + o.y, z + o.z};}
  Vec3 operator-(const Vec3 & o) const {return {x - o.x, y - o.y, z - o.z};}
  Vec3 operator*(double s) const {return {x * s, y * s, z * s};}
  double norm() const {return std::sqrt(x * x + y * y + z * z);}
};

/// Rotation matrix in row-major order.
using Mat3 = std::array<std::array<double, 3>, 3>;

inline Mat3 identity3()
{
  return {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
}

/// Rodrigues' formula: rotation by `angle` radians about the unit vector `axis`.
inline Mat3 rodrigues(const Vec3 & axis, double angle)
{
  const double n = axis.norm();
  if (n < 1e-12 || std::abs(angle) < 1e-15) {
    return identity3();
  }
  const double ax = axis.x / n, ay = axis.y / n, az = axis.z / n;
  const double c = std::cos(angle), s = std::sin(angle), t = 1.0 - c;
  return {{
    {t * ax * ax + c,      t * ax * ay - s * az, t * ax * az + s * ay},
    {t * ax * ay + s * az, t * ay * ay + c,      t * ay * az - s * ax},
    {t * ax * az - s * ay, t * ay * az + s * ax, t * az * az + c}
  }};
}

inline Vec3 mat_vec(const Mat3 & R, const Vec3 & v)
{
  return {
    R[0][0] * v.x + R[0][1] * v.y + R[0][2] * v.z,
    R[1][0] * v.x + R[1][1] * v.y + R[1][2] * v.z,
    R[2][0] * v.x + R[2][1] * v.y + R[2][2] * v.z
  };
}

inline Mat3 mat_mul(const Mat3 & A, const Mat3 & B)
{
  Mat3 C{};
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      double s = 0.0;
      for (std::size_t k = 0; k < 3; ++k) {
        s += A[i][k] * B[k][j];
      }
      C[i][j] = s;
    }
  }
  return C;
}

/// Pinhole intrinsics (same numbers the detector and the GTSAM landmark builder use).
struct CameraIntrinsics
{
  double fx{440.0};
  double fy{440.0};
  double cx{320.0};
  double cy{240.0};
  int width{640};
  int height{480};

  /// Pixel -> normalised bearing on the unit-focal plane (z = 1).
  Vec3 bearing(double u, double v) const
  {
    return {(u - cx) / fx, (v - cy) / fy, 1.0};
  }

  /// Normalised bearing -> pixel. Returns false if the point is behind the camera.
  bool project(const Vec3 & b, double * u, double * v) const
  {
    if (b.z <= 1e-6) {
      return false;
    }
    *u = fx * (b.x / b.z) + cx;
    *v = fy * (b.y / b.z) + cy;
    return true;
  }
};

/// Result of predicting one feature.
struct Prediction
{
  double u{0.0};
  double v{0.0};
  bool valid{false};
  double reprojection_px{0.0};   ///< distance from the previous pixel position
};

/// Gyro sample block covering one frame interval.
struct GyroInterval
{
  /// Mean angular rate in the camera frame, rad/s.
  Vec3 rate_cam;
  /// Frame interval, seconds.
  double dt{0.0};
};

/**
 * Predict where a feature observed at pixel (u, v) with depth `z_cam` will appear
 * in the next frame, given the IMU rotation over that interval.
 *
 * The feature's 3-D point is reconstructed in the camera frame from its depth, the
 * rotation is applied (translation of the camera between frames is deliberately
 * *ignored*: at 0.45 m/s and 33 ms it is 15 mm, which is under one pixel at any
 * realistic feature depth, while a 3 deg rotation is tens of pixels), and the point
 * is re-projected.
 *
 * Returns a Prediction with `valid == false` if the point rotates behind the camera
 * or lands outside the image; the caller must then drop the track rather than
 * searching a window in the void.
 */
inline Prediction predict_feature(
  double u, double v, double z_cam,
  const GyroInterval & gyro,
  const CameraIntrinsics & K,
  int border_px = 8)
{
  Prediction out;
  if (z_cam <= 0.05 || gyro.dt <= 0.0) {
    return out;
  }

  const Vec3 p_cam = K.bearing(u, v) * z_cam;
  const double angle = gyro.rate_cam.norm() * gyro.dt;
  // The camera rotates by `rate * dt`.  A point fixed in the world therefore moves
  // by the inverse rotation in the camera frame.
  const Mat3 R_world_to_cam = rodrigues(gyro.rate_cam, -angle);
  const Vec3 p_next = mat_vec(R_world_to_cam, p_cam);

  double u2 = 0.0, v2 = 0.0;
  if (!K.project(p_next, &u2, &v2)) {
    return out;
  }
  if (u2 < border_px || v2 < border_px ||
    u2 > K.width - border_px || v2 > K.height - border_px)
  {
    return out;
  }
  out.u = u2;
  out.v = v2;
  out.valid = true;
  out.reprojection_px = std::hypot(u2 - u, v2 - v);
  return out;
}

/// A tracked feature with the depth VIO currently believes it has.
struct FeatureTrack
{
  double u{0.0};
  double v{0.0};
  double z_cam{1.0};
  int age{0};
  bool predicted{false};
};

/**
 * Predict an entire feature set.  Returns the number of features that survived
 * prediction; the caller uses that to decide whether the front-end has enough
 * support to attempt a solve (a dropping survival rate is the earliest warning
 * that the scene is feature-poor, e.g. a blank corridor wall).
 */
inline std::size_t predict_tracks(
  std::vector<FeatureTrack> & tracks,
  const GyroInterval & gyro,
  const CameraIntrinsics & K)
{
  std::size_t survived = 0;
  for (auto & f : tracks) {
    const Prediction p = predict_feature(f.u, f.v, f.z_cam, gyro, K);
    if (p.valid) {
      f.u = p.u;
      f.v = p.v;
      f.predicted = true;
      ++survived;
    } else {
      f.predicted = false;
    }
  }
  return survived;
}

}  // namespace roxx_vio

#endif  // ROXX_VIO__IMU_FEATURE_PREDICTION_HPP_
