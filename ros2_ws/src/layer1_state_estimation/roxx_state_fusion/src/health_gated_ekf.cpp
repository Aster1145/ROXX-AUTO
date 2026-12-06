// roxx_state_fusion/health_gated_ekf.cpp
//
// A 3-DoF (x, y, yaw) error-state EKF that fuses the VIO, the lidar odometry and the
// optflow/ToF velocity, with one addition over a textbook EKF: every measurement
// source carries a *health gate*.
//
// WHY A HEALTH GATE
// -----------------
// In a 1 m corridor, sensors fail in ways that are not noisy -- they are confidently
// wrong:
//
//   * VIO on a blank, white, debris-covered wall has almost no features; it does not
//     drift slowly, it locks to a false pose and stays there.
//   * The RPLIDAR in a corridor sees two parallel walls. Along the corridor direction
//     the scan is *unobservable*, so ICP reports a confident solution that is biased
//     by however far the scan matcher happened to slide.
//   * OptFlow loses lock the moment the floor is in shadow or the texture is uniform.
//
// A plain EKF averages these lies together.  This filter instead tracks, per source,
// how long it has been consistent with the rest of the estimate, and inflates its
// measurement covariance before it ever becomes wrong-then-confident.  The rule is
// deliberately asymmetric: it is slow to distrust (a single innovation outlier does
// not drop a source) and slow to re-trust (a source must be consistent for a full
// second before it regains full weight).
//
// The output feeds Nav2's localisation, the frontier planner and -- critically -- the
// survivor tagger, because a 0.3 m pose error is a whole grid cell.

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <map>
#include <string>
#include <vector>

namespace roxx_state_fusion
{

/// Row-major 3x3 matrix.
using Mat3x3 = std::array<std::array<double, 3>, 3>;

/// 3-DoF state: position and yaw in the map frame.
struct State3
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// Named measurement sources.
enum class Source
{
  kVio,
  kLidarOdom,
  kOptFlow,
  kToFHeight,
  kArucoAnchor,
};

inline const char * to_string(Source s)
{
  switch (s) {
    case Source::kVio: return "vio";
    case Source::kLidarOdom: return "lidar_odom";
    case Source::kOptFlow: return "optflow";
    case Source::kToFHeight: return "tof_height";
    case Source::kArucoAnchor: return "aruco_anchor";
  }
  return "unknown";
}

/// Per-source health bookkeeping.
struct SourceHealth
{
  /// Normalised innovation squared, exponential moving average.
  double nis_ema{0.0};
  /// Seconds since this source last agreed with the filter.
  double consistent_for_s{0.0};
  /// Seconds since this source last disagreed.
  double suspect_for_s{0.0};
  /// Covariance inflation currently applied, >= 1.
  double inflation{1.0};
  /// Total measurements accepted / rejected.
  unsigned long accepted{0};
  unsigned long rejected{0};
};

struct GateConfig
{
  /// A source whose NIS EMA exceeds this is considered suspect.  For a 2-DoF
  /// measurement the 99 % chi-square threshold is 9.21; 12 leaves margin for the
  /// EMA lag.
  double suspect_nis{12.0};
  /// A source whose NIS EMA falls below this is considered healthy again.
  double healthy_nis{4.0};
  /// Time a suspicious source must stay healthy before full trust returns.
  double re_trust_s{1.0};
  /// Maximum covariance inflation applied while suspect.
  double max_inflation{25.0};
  /// A source whose NIS EMA exceeds this *hard* threshold is not fused at all for
  /// this cycle.  Inflation alone is not enough: a source claiming 50 m with a 2 cm
  /// covariance is 25x-tight even after 25x inflation, so without a hard gate it
  /// still drags the state several metres.  The gate has to be able to say "no".
  double reject_nis{200.0};
  /// Innovation beyond this in metres is refused outright, regardless of covariance.
  /// This is the "the pose jumped across the building" backstop.
  double max_innovation_m{2.0};
  /// How fast trust returns, 1/s.
  double recover_rate{2.0};
};

/**
 * Health-gated EKF over the planar pose.
 *
 * The filter is kept dependency-free and ROS-free on purpose: it is the piece that
 * decides whether the survivor tags are trustworthy, so it must be unit-testable.
 */
class HealthGatedEkf
{
public:
  explicit HealthGatedEkf(const GateConfig & cfg = GateConfig{})
  : cfg_(cfg)
  {
    // Initial covariance: we know roughly where we start (the launch pad) but not
    // exactly.  0.1 m and 0.05 rad are honest numbers for a hand-placed drone.
    P_ = {{{1e-2, 0.0, 0.0}, {0.0, 1e-2, 0.0}, {0.0, 0.0, 2.5e-3}}};
  }

  const State3 & state() const {return x_;}
  State3 & mutable_state() {return x_;}

  /// Propagate with a planar body velocity (vx forward, vy left, wz yaw rate).
  void predict(double vx, double vy, double wz, double dt)
  {
    const double c = std::cos(x_.yaw), s = std::sin(x_.yaw);
    // Body -> map rotation for a REP-103 planar frame.
    const double dx = (c * vx - s * vy) * dt;
    const double dy = (s * vx + c * vy) * dt;
    x_.x += dx;
    x_.y += dy;
    x_.yaw = wrap(x_.yaw + wz * dt);

    // Jacobian F = d f / d x
    const Mat F = {{
      {1.0, 0.0, (-s * vx - c * vy) * dt},
      {0.0, 1.0, (c * vx - s * vy) * dt},
      {0.0, 0.0, 1.0},
    }};
    // Process noise: independent along/ across the body, plus yaw drift.  These are
    // per-second densities, so they scale with dt.
    const double q_along = 2.0e-3 * dt;
    const double q_cross = 6.0e-3 * dt;
    const double q_yaw = 3.0e-3 * dt;
    const Mat Q = {{
      {q_along + std::abs(dy) * 1e-4, 0.0, 0.0},
      {0.0, q_cross + std::abs(dx) * 1e-4, 0.0},
      {0.0, 0.0, q_yaw},
    }};
    P_ = add(mat_mul(F, mat_mul(P_, transpose(F))), Q);

    for (auto & [src, health] : health_) {
      health.consistent_for_s += dt;
    }
  }

  /**
   * Fuse a planar position/ yaw measurement.
   *
   * `H` is a 2x3 or 3x3 selection matrix in row-major form, flattened; `z` is the
   * measurement; `R` its covariance.  `source` selects the health gate.
   */
  bool update(
    Source source,
    const std::vector<double> & z,
    const std::vector<std::vector<double>> & H,
    const std::vector<std::vector<double>> & R,
    double dt_since_last = 0.0)
  {
    const std::size_t m = z.size();
    if (H.size() != m) {
      return false;
    }

    // --- innovation -------------------------------------------------------
    std::vector<double> innovation(m, 0.0);
    for (std::size_t i = 0; i < m; ++i) {
      double hx = 0.0;
      for (std::size_t j = 0; j < H[i].size(); ++j) {
        hx += H[i][j] * state_vector()[j];
      }
      innovation[i] = z[i] - hx;
    }
    for (double v : innovation) {
      if (!std::isfinite(v)) {
        return false;       // NaN/inf: refuse rather than propagate into the state
      }
    }
    if (m == 3) {
      innovation[2] = wrap(innovation[2]);
    }

    // --- health gate ------------------------------------------------------
    SourceHealth & health = health_[source];

    // Hard backstops first: a measurement that is physically impossible is refused
    // before it can bias a covariance.
    if (m >= 2 && std::hypot(innovation[0], innovation[1]) > cfg_.max_innovation_m) {
      health.suspect_for_s += dt_since_last;
      health.consistent_for_s = 0.0;
      health.inflation = std::min(cfg_.max_inflation, health.inflation * 2.0);
      ++health.rejected;
      return false;
    }
    const std::vector<std::vector<double>> S = innovation_covariance(H, R);
    const double nis = normalised_innovation_squared(innovation, S);
    health.nis_ema = 0.85 * health.nis_ema + 0.15 * nis;

    if (health.nis_ema > cfg_.reject_nis) {
      // Not just untrusted: refused outright for this cycle.
      health.inflation = std::min(cfg_.max_inflation, health.inflation * 2.0);
      health.suspect_for_s += dt_since_last;
      health.consistent_for_s = 0.0;
      ++health.rejected;
      return false;
    }

    if (health.nis_ema > cfg_.suspect_nis) {
      // Inflate the covariance instead of rejecting: a suspect source still carries
      // information (a corridor is exactly where the alternatives are blind), it just
      // must not dominate.
      health.inflation = std::min(cfg_.max_inflation, health.inflation * 2.0);
      health.suspect_for_s += dt_since_last;
      health.consistent_for_s = 0.0;
      ++health.rejected;
    } else if (health.nis_ema < cfg_.healthy_nis) {
      health.consistent_for_s += dt_since_last;
      health.suspect_for_s = 0.0;
      if (health.consistent_for_s > cfg_.re_trust_s) {
        health.inflation = std::max(1.0, health.inflation / cfg_.recover_rate);
      }
      ++health.accepted;
    }

    // --- apply the inflated covariance ------------------------------------
    std::vector<std::vector<double>> R_eff = R;
    for (auto & row : R_eff) {
      for (auto & v : row) {
        v *= health.inflation;
      }
    }
    const std::vector<std::vector<double>> S_eff = innovation_covariance(H, R_eff);

    // --- Kalman gain K = P H^T S^-1 ---------------------------------------
    const std::vector<std::vector<double>> PHt = mat_mul(P_as_vector(), transpose(H));
    std::vector<std::vector<double>> S_inv;
    if (!invert(S_eff, S_inv)) {
      return false;
    }
    const std::vector<std::vector<double>> K = mat_mul(PHt, S_inv);

    // x += K * innovation
    std::vector<double> dx(3, 0.0);
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < m; ++j) {
        dx[i] += K[i][j] * innovation[j];
      }
    }
    x_.x += dx[0];
    x_.y += dx[1];
    x_.yaw = wrap(x_.yaw + dx[2]);

    // P = (I - K H) P
    std::vector<std::vector<double>> KH = mat_mul(K, H);
    std::vector<std::vector<double>> IKH(3, std::vector<double>(3, 0.0));
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        IKH[i][j] = (i == j ? 1.0 : 0.0) - KH[i][j];
      }
    }
    P_ = to_array(mat_mul(IKH, P_as_vector()));
    symmetrise(P_);
    return true;
  }

  const std::map<Source, SourceHealth> & health() const {return health_;}
  const std::array<std::array<double, 3>, 3> & covariance() const {return P_;}

  /// 1-sigma position uncertainty, metres.  Drives the GCS "localisation quality".
  double position_sigma() const
  {
    return std::sqrt(std::max(0.0, 0.5 * (P_[0][0] + P_[1][1])));
  }

  double yaw_sigma() const {return std::sqrt(std::max(0.0, P_[2][2]));}

  /// True when every source that is currently being published is either healthy or
  /// merely mildly suspect.  The mission manager uses this to decide between
  /// "explore" and "hold position and re-localise".
  bool localisation_trustworthy() const
  {
    for (const auto & [src, health] : health_) {
      if (health.inflation < cfg_.max_inflation) {
        continue;
      }
      if (health.suspect_for_s > 2.0) {
        return false;
      }
    }
    return position_sigma() < 0.35;
  }

  static double wrap(double a)
  {
    while (a > M_PI) {
      a -= 2.0 * M_PI;
    }
    while (a < -M_PI) {
      a += 2.0 * M_PI;
    }
    return a;
  }

private:
  using Mat = Mat3x3;

  std::array<double, 3> state_vector() const {return {x_.x, x_.y, x_.yaw};}

  static std::vector<std::vector<double>> P_as_vector(Mat P)
  {
    std::vector<std::vector<double>> out(3, std::vector<double>(3, 0.0));
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        out[i][j] = P[i][j];
      }
    }
    return out;
  }

  std::vector<std::vector<double>> P_as_vector() const {return P_as_vector(P_);}

  std::vector<std::vector<double>> innovation_covariance(
    const std::vector<std::vector<double>> & H,
    const std::vector<std::vector<double>> & R) const
  {
    return add(mat_mul(mat_mul(H, P_as_vector()), transpose(H)), R);
  }

  static double normalised_innovation_squared(
    const std::vector<double> & innovation,
    const std::vector<std::vector<double>> & S)
  {
    std::vector<std::vector<double>> S_inv;
    if (!invert(S, S_inv)) {
      return 1e9;
    }
    double nis = 0.0;
    for (std::size_t i = 0; i < innovation.size(); ++i) {
      for (std::size_t j = 0; j < innovation.size(); ++j) {
        nis += innovation[i] * S_inv[i][j] * innovation[j];
      }
    }
    return nis;
  }

  static Mat to_array(const std::vector<std::vector<double>> & v)
  {
    Mat m{};
    for (std::size_t i = 0; i < 3 && i < v.size(); ++i) {
      for (std::size_t j = 0; j < 3 && j < v[i].size(); ++j) {
        m[i][j] = v[i][j];
      }
    }
    return m;
  }

  static void symmetrise(Mat & P)
  {
    for (int i = 0; i < 3; ++i) {
      for (int j = i + 1; j < 3; ++j) {
        const double avg = 0.5 * (P[i][j] + P[j][i]);
        P[i][j] = P[j][i] = avg;
      }
    }
  }

  static Mat add(const Mat & A, const Mat & B)
  {
    Mat C{};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        C[i][j] = A[i][j] + B[i][j];
      }
    }
    return C;
  }

  static std::vector<std::vector<double>> add(
    const std::vector<std::vector<double>> & A,
    const std::vector<std::vector<double>> & B)
  {
    std::vector<std::vector<double>> C(A.size(), std::vector<double>(A[0].size(), 0.0));
    for (std::size_t i = 0; i < A.size(); ++i) {
      for (std::size_t j = 0; j < A[i].size(); ++j) {
        C[i][j] = A[i][j] + B[i][j];
      }
    }
    return C;
  }

  static std::vector<std::vector<double>> mat_mul(
    const std::vector<std::vector<double>> & A,
    const std::vector<std::vector<double>> & B)
  {
    const std::size_t n = A.size(), m = B[0].size(), k = B.size();
    std::vector<std::vector<double>> C(n, std::vector<double>(m, 0.0));
    for (std::size_t i = 0; i < n; ++i) {
      for (std::size_t j = 0; j < m; ++j) {
        double s = 0.0;
        for (std::size_t p = 0; p < k; ++p) {
          s += A[i][p] * B[p][j];
        }
        C[i][j] = s;
      }
    }
    return C;
  }

  static Mat mat_mul(const Mat & A, const Mat & B)
  {
    Mat C{};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        double acc = 0.0;
        for (int k = 0; k < 3; ++k) {
          acc += A[i][k] * B[k][j];
        }
        C[i][j] = acc;
      }
    }
    return C;
  }

  static std::vector<std::vector<double>> transpose(
    const std::vector<std::vector<double>> & A)
  {
    std::vector<std::vector<double>> T(A[0].size(), std::vector<double>(A.size(), 0.0));
    for (std::size_t i = 0; i < A.size(); ++i) {
      for (std::size_t j = 0; j < A[i].size(); ++j) {
        T[j][i] = A[i][j];
      }
    }
    return T;
  }

  static Mat transpose(const Mat & A)
  {
    Mat T{};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        T[j][i] = A[i][j];
      }
    }
    return T;
  }

  /// Gauss-Jordan with partial pivoting.  Small fixed sizes only (<= 3x3).
  static bool invert(const std::vector<std::vector<double>> & A,
    std::vector<std::vector<double>> & out)
  {
    const std::size_t n = A.size();
    std::vector<std::vector<double>> a = A;
    out.assign(n, std::vector<double>(n, 0.0));
    for (std::size_t i = 0; i < n; ++i) {
      out[i][i] = 1.0;
    }
    for (std::size_t col = 0; col < n; ++col) {
      std::size_t pivot = col;
      for (std::size_t r = col + 1; r < n; ++r) {
        if (std::abs(a[r][col]) > std::abs(a[pivot][col])) {
          pivot = r;
        }
      }
      if (std::abs(a[pivot][col]) < 1e-12) {
        return false;
      }
      std::swap(a[col], a[pivot]);
      std::swap(out[col], out[pivot]);
      const double d = a[col][col];
      for (std::size_t j = 0; j < n; ++j) {
        a[col][j] /= d;
        out[col][j] /= d;
      }
      for (std::size_t r = 0; r < n; ++r) {
        if (r == col) {
          continue;
        }
        const double f = a[r][col];
        if (f == 0.0) {
          continue;
        }
        for (std::size_t j = 0; j < n; ++j) {
          a[r][j] -= f * a[col][j];
          out[r][j] -= f * out[col][j];
        }
      }
    }
    return true;
  }

  GateConfig cfg_;
  State3 x_;
  Mat P_{};
  std::map<Source, SourceHealth> health_;
};

}  // namespace roxx_state_fusion
