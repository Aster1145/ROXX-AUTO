// roxx_drivers/roxx_downward_cam/quality.cpp
//
// Implementation of the landing-frame quality assessment. Kept free of ROS so that the
// test suite can exercise it with synthetic frames -- the interesting cases (a blurred
// checkerboard, a clipped white pad, a covered lens) are all easier to construct than to
// photograph.

#include "roxx_downward_cam/image_quality.hpp"

#include <cmath>
#include <vector>

namespace roxx_downward_cam
{

const char * to_string(Verdict v) noexcept
{
  switch (v) {
    case Verdict::GOOD: return "good";
    case Verdict::TOO_BLURRY: return "too_blurry";
    case Verdict::TOO_DARK: return "too_dark";
    case Verdict::TOO_BRIGHT: return "too_bright";
    case Verdict::STALE: return "stale";
  }
  return "unknown";
}

double mean_intensity(const GrayView & frame)
{
  if (!frame.valid()) {return 0.0;}
  // Sample every other row and column. A 480x480 frame is 230 400 pixels; the exposure
  // controller only needs a mean, and the sampling error of a 4x subsample is under 1
  // grey level on any real scene, which is far below the hysteresis band.
  uint64_t sum = 0;
  int n = 0;
  for (int y = 0; y < frame.height; y += 2) {
    const uint8_t * row = frame.data + static_cast<size_t>(y) * frame.stride;
    for (int x = 0; x < frame.width; x += 2) {
      sum += row[x];
      ++n;
    }
  }
  return n ? static_cast<double>(sum) / n : 0.0;
}

double binned_sharpness(const GrayView & frame)
{
  if (!frame.valid()) {return 0.0;}
  const int w = frame.width / 2;
  const int h = frame.height / 2;
  if (w < 3 || h < 3) {return 0.0;}

  // Bin on the fly inside the Laplacian loop instead of materialising a second image:
  // one row of (w) binned bytes is enough, because the Laplacian row kernel only needs
  // the row above and the row below.
  std::vector<uint8_t> prev(static_cast<size_t>(w)), cur(static_cast<size_t>(w)),
    next(static_cast<size_t>(w));
  auto bin_row = [&](int by, std::vector<uint8_t> & out) {
      const uint8_t * r0 = frame.data + static_cast<size_t>(2 * by) * frame.stride;
      const uint8_t * r1 = r0 + frame.stride;
      for (int bx = 0; bx < w; ++bx) {
        const int x = 2 * bx;
        out[static_cast<size_t>(bx)] = static_cast<uint8_t>(
          (r0[x] + r0[x + 1] + r1[x] + r1[x + 1]) / 4);
      }
    };

  bin_row(0, prev);
  bin_row(1, cur);

  double sum = 0.0, sq = 0.0;
  uint64_t n = 0;
  double mean_sum = 0.0;
  for (int by = 1; by + 1 < h; ++by) {
    bin_row(by + 1, next);
    for (int bx = 1; bx + 1 < w; ++bx) {
      const int lap = 4 * cur[static_cast<size_t>(bx)] - prev[static_cast<size_t>(bx)] -
        next[static_cast<size_t>(bx)] - cur[static_cast<size_t>(bx - 1)] -
        cur[static_cast<size_t>(bx + 1)];
      const double a = static_cast<double>(lap);
      sum += a;
      sq += a * a;
      mean_sum += cur[static_cast<size_t>(bx)];
      ++n;
    }
    std::swap(prev, cur);
    std::swap(cur, next);
  }
  if (n == 0) {return 0.0;}
  const double nf = static_cast<double>(n);
  const double ml = sum / nf;
  const double var = sq / nf - ml * ml;
  const double m = mean_sum / nf;
  if (m * m < 1e-9) {return 0.0;}
  return var > 0.0 ? var / (m * m) : 0.0;
}

QualityReport assess(
  const GrayView & frame, double frame_stamp_s, double now_s,
  const QualityParams & params)
{
  QualityReport r;
  r.age_s = now_s - frame_stamp_s;

  // Staleness first: a frame that is old is unusable no matter how beautiful, and saying
  // "too blurry" about it would send the operator looking at the lens.
  if (r.age_s > params.max_age_s || r.age_s < -0.05) {
    r.verdict = Verdict::STALE;
    return r;
  }
  if (!frame.valid()) {
    r.verdict = Verdict::TOO_DARK;
    return r;
  }

  r.mean = mean_intensity(frame);
  if (r.mean < params.min_mean) {
    r.verdict = Verdict::TOO_DARK;
    return r;
  }
  if (r.mean > params.max_mean) {
    r.verdict = Verdict::TOO_BRIGHT;
    return r;
  }

  // Laplacian over the interior, in one pass. Forward differences rather than a 3x3
  // convolution because the data is a row pointer and this way the inner loop reads
  // three consecutive bytes from each of three rows, which the compiler vectorises.
  uint64_t edge_pixels = 0;
  uint64_t interior = 0;
  double lap_sum = 0.0;
  double lap_sq_sum = 0.0;

  for (int y = 1; y + 1 < frame.height; ++y) {
    const uint8_t * up = frame.data + static_cast<size_t>(y - 1) * frame.stride;
    const uint8_t * mid = frame.data + static_cast<size_t>(y) * frame.stride;
    const uint8_t * dn = frame.data + static_cast<size_t>(y + 1) * frame.stride;
    for (int x = 1; x + 1 < frame.width; ++x) {
      const int lap = 4 * mid[x] - up[x] - dn[x] - mid[x - 1] - mid[x + 1];
      const double a = static_cast<double>(lap);
      lap_sum += a;
      lap_sq_sum += a * a;
      // Edge count uses the local gradient magnitude, not the Laplacian: a Laplacian
      // changes sign across an edge and would double-count (or cancel) it.
      const int gx = mid[x + 1] - mid[x - 1];
      const int gy = dn[x] - up[x];
      if (std::abs(gx) + std::abs(gy) > params.edge_threshold) {
        ++edge_pixels;
      }
      ++interior;
    }
  }

  if (interior == 0) {
    r.verdict = Verdict::TOO_DARK;
    return r;
  }

  const double n = static_cast<double>(interior);
  const double mean_lap = lap_sum / n;
  const double var_lap = lap_sq_sum / n - mean_lap * mean_lap;
  const double mean2 = r.mean * r.mean;
  r.sharpness = mean2 > 1e-9 ? (var_lap > 0.0 ? var_lap / mean2 : 0.0) : 0.0;
  r.edge_fraction = static_cast<double>(edge_pixels) / n;

  if (r.sharpness < params.min_sharpness || r.edge_fraction < params.min_edge_fraction) {
    r.verdict = Verdict::TOO_BLURRY;
    return r;
  }

  // Structure test: does the detail survive losing half the resolution? With sharpness
  // already above the floor, the ratio is well-conditioned (no 0/0).
  r.sharpness_binned = binned_sharpness(frame);
  r.structure_ratio = r.sharpness_binned / r.sharpness;
  if (r.structure_ratio < params.min_structure_ratio) {
    r.verdict = Verdict::TOO_BLURRY;
    return r;
  }

  r.verdict = Verdict::GOOD;
  r.usable_for_landing = true;
  return r;
}

bool ExposureLock::update(double mean)
{
  const bool in_window = mean >= low_ && mean <= high_;
  const bool was_locked = locked_;

  if (in_window) {
    ++in_window_;
    out_of_window_ = 0;
    if (!locked_ && in_window_ >= frames_to_lock_) {
      locked_ = true;
    }
  } else {
    ++out_of_window_;
    in_window_ = 0;
    // Releasing requires a *firm* excursion past the window edges, not just leaving it:
    // a single dark frame (a hand, a shadow from the propellers) must not re-open the
    // auto-exposure loop while the drone is descending.
    const bool firm = mean < low_ * 0.8 || mean > high_ * 1.1;
    if (locked_ && firm && out_of_window_ >= frames_to_release_) {
      locked_ = false;
    }
  }

  // The caller applies the lock on the frame we newly locked. Returning
  // `locked_ && !was_locked` would apply it exactly once, which is what we want: the
  // camera driver keeps the setting until told otherwise.
  return locked_ && !was_locked;
}

}  // namespace roxx_downward_cam
