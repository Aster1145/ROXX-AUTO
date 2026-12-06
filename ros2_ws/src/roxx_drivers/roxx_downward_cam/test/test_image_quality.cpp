// Tests for the landing-frame quality gate.
//
// Every case is a synthetic frame, because the failure modes are geometric facts about
// the image (a smear of N pixels, a clipped highlight) and a photograph would only test
// one of them per flight.
//
// The important tests here are the *false accept* ones. A gate that rejects a good frame
// costs a slower descent; a gate that accepts a blurred frame produces a confident,
// wrong marker pose, and that is the failure that puts a propeller into the pad.

#include "roxx_downward_cam/image_quality.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace roxx_downward_cam;

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond) do { \
    ++g_checks; \
    if (!(cond)) { \
      std::printf("    FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures; \
    } \
} while (0)

#define CHECK_NEAR(a, b, tol) do { \
    ++g_checks; \
    if (std::fabs((a) - (b)) > (tol)) { \
      std::printf("    FAIL %s:%d  |%g - %g| > %g\n", __FILE__, __LINE__, \
                  double(a), double(b), double(tol)); \
      ++g_failures; \
    } \
} while (0)

// ---------------------------------------------------------------------------
// synthetic frames
// ---------------------------------------------------------------------------
struct Frame
{
  std::vector<uint8_t> px;
  int w, h, stride;
  GrayView view() const {return GrayView{px.data(), w, h, stride};}
};

/// A checkerboard: the stand-in for an ArUco marker. `square` is the square size in
/// pixels, `blur` is a box-blur radius applied afterwards (0 = sharp).
static Frame checker(int w, int h, int square, int blur = 0, uint8_t lo = 20, uint8_t hi = 210)
{
  Frame f;
  f.w = w; f.h = h; f.stride = w;
  f.px.assign(static_cast<size_t>(w) * h, lo);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const bool on = ((x / square) + (y / square)) % 2 == 0;
      f.px[static_cast<size_t>(y) * w + x] = on ? hi : lo;
    }
  }
  if (blur > 0) {
    // Separable box blur, radius `blur`. Cheap and, more importantly, *isotropic*: a
    // directional blur would let a bad implementation pass by measuring only one axis.
    std::vector<uint8_t> tmp(f.px.size());
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        int sum = 0, n = 0;
        for (int d = -blur; d <= blur; ++d) {
          const int xx = x + d;
          if (xx >= 0 && xx < w) { sum += f.px[static_cast<size_t>(y) * w + xx]; ++n; }
        }
        tmp[static_cast<size_t>(y) * w + x] = static_cast<uint8_t>(sum / n);
      }
    }
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        int sum = 0, n = 0;
        for (int d = -blur; d <= blur; ++d) {
          const int yy = y + d;
          if (yy >= 0 && yy < h) { sum += tmp[static_cast<size_t>(yy) * w + x]; ++n; }
        }
        f.px[static_cast<size_t>(y) * w + x] = static_cast<uint8_t>(sum / n);
      }
    }
  }
  return f;
}

/// Featureless floor: a smooth gradient, no edges. The "drone is over plain vinyl" case.
static Frame gradient(int w, int h, uint8_t lo, uint8_t hi)
{
  Frame f;
  f.w = w; f.h = h; f.stride = w;
  f.px.resize(static_cast<size_t>(w) * h);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const double t = static_cast<double>(x + y) / (w + h - 2);
      f.px[static_cast<size_t>(y) * w + x] =
        static_cast<uint8_t>(lo + t * (hi - lo));
    }
  }
  return f;
}

/// Uniform grey. A covered lens, or a frame the ISP has not exposed yet.
static Frame flat(int w, int h, uint8_t v)
{
  Frame f;
  f.w = w; f.h = h; f.stride = w;
  f.px.assign(static_cast<size_t>(w) * h, v);
  return f;
}

/// Deterministic noise: a covered lens on a noisy sensor.
static Frame noise(int w, int h, uint32_t seed)
{
  Frame f;
  f.w = w; f.h = h; f.stride = w;
  f.px.resize(static_cast<size_t>(w) * h);
  for (size_t i = 0; i < f.px.size(); ++i) {
    seed = seed * 1664525u + 1013904223u;
    f.px[i] = static_cast<uint8_t>(96 + (seed >> 24) % 64);
  }
  return f;
}

// ---------------------------------------------------------------------------
// tests
// ---------------------------------------------------------------------------
static void test_sharp_marker_is_good()
{
  std::printf("  sharp marker is GOOD\n");
  auto f = checker(240, 240, 30);
  auto r = assess(f.view(), 10.0, 10.01);
  CHECK(r.verdict == Verdict::GOOD);
  CHECK(r.usable_for_landing);
  CHECK(r.sharpness > 0.05);
  CHECK(r.edge_fraction > 0.05);
}

static void test_progressive_blur_degrades_monotonically()
{
  std::printf("  sharpness falls monotonically with blur\n");
  double prev = 1e9;
  for (int blur : {0, 1, 2, 4, 6}) {
    auto f = checker(240, 240, 30, blur);
    auto r = assess(f.view(), 10.0, 10.01);
    if (blur == 0) {
      CHECK(r.verdict == Verdict::GOOD);
    }
    CHECK(r.sharpness < prev);
    prev = r.sharpness;
  }
  // A 6-pixel smear on a 30-pixel square is the flight-relevant failure (8 mm at 0.5 m).
  auto f = checker(240, 240, 30, 6);
  CHECK(assess(f.view(), 10.0, 10.01).verdict == Verdict::TOO_BLURRY);
}

static void test_covered_lens_is_rejected()
{
  std::printf("  a lens cap is rejected (no edges at all)\n");
  auto f = flat(240, 240, 110);
  auto r = assess(f.view(), 10.0, 10.01);
  CHECK(r.verdict == Verdict::TOO_BLURRY);
  CHECK(r.mean > 40.0 && r.mean < 225.0);   // exposure is fine; there is simply nothing there
  CHECK(r.edge_fraction < 0.001);
}

static void test_featureless_floor_is_rejected()
{
  std::printf("  plain floor is TOO_BLURRY, not GOOD-with-low-score\n");
  auto f = gradient(240, 240, 60, 140);
  auto r = assess(f.view(), 10.0, 10.01);
  CHECK(r.verdict == Verdict::TOO_BLURRY);
  CHECK(!r.usable_for_landing);
  // A smooth gradient has (nearly) no second derivative anywhere.
  CHECK(r.sharpness < 0.002);
}

static void test_dark_frame_is_rejected_before_sharpness()
{
  std::printf("  dark frame reports TOO_DARK, not blur\n");
  auto f = checker(240, 240, 30, 0, 0, 30);     // strong edges, mean ~15
  auto r = assess(f.view(), 10.0, 10.01);
  CHECK(r.verdict == Verdict::TOO_DARK);
  CHECK(r.mean < 40.0);
}

static void test_clipped_frame_is_too_bright()
{
  std::printf("  specular floor reports TOO_BRIGHT\n");
  auto f = checker(240, 240, 30, 0, 240, 255);  // everything clips
  auto r = assess(f.view(), 10.0, 10.01);
  CHECK(r.verdict == Verdict::TOO_BRIGHT);
}

static void test_stale_wins_over_everything()
{
  std::printf("  a stale frame is STALE even if it is also dark\n");
  auto f = checker(240, 240, 30, 0, 0, 30);
  auto r = assess(f.view(), 10.0, 10.5);        // 0.5 s old, limit 0.20
  CHECK(r.verdict == Verdict::STALE);
  CHECK_NEAR(r.age_s, 0.5, 1e-9);
}

static void test_future_stamp_is_stale()
{
  std::printf("  a frame stamped in the future is STALE\n");
  auto f = checker(240, 240, 30);
  // A camera whose clock has not been synced, or a buffer replayed: either way the pose
  // derived from it would be applied to a later instant than it describes.
  CHECK(assess(f.view(), 10.5, 10.0).verdict == Verdict::STALE);
}

static void test_noise_on_a_covered_lens_is_not_sharp()
{
  std::printf("  noisy covered lens is rejected by the edge-fraction gate\n");
  // Noise has a large Laplacian variance and therefore a high sharpness score; the
  // edge-fraction gate exists precisely so this does not sail through.
  auto f = noise(240, 240, 42);
  auto r = assess(f.view(), 10.0, 10.01);
  CHECK(r.verdict != Verdict::GOOD);
  CHECK(!r.usable_for_landing);
}

/// One checkerboard at several exposures, as a multiplicative gain with saturation -- the
/// physical model of a camera changing exposure time. (An earlier version of this test
/// cast the scaled levels straight to uint8, which wrapped 210*1.5 to 59 and made the
/// "invariance" comparison meaningless: it was measuring integer overflow.)
static void test_sharpness_is_exposure_invariant()
{
  std::printf("  sharpness is invariant to exposure gain\n");
  const uint8_t lo = 20, hi = 210;
  double ref = -1.0;
  for (double gain : {0.5, 1.0, 1.3}) {
    auto base = checker(240, 240, 30, /*blur=*/0, lo, hi);
    for (size_t i = 0; i < base.px.size(); ++i) {
      base.px[i] = static_cast<uint8_t>(std::min(255.0, base.px[i] * gain));
    }
    auto r = assess(base.view(), 10.0, 10.01);
    // Kept deliberately: the header quotes these numbers as the calibration evidence,
    // and printing them is what caught the argument-order bug in this test.
    std::printf("    gain %.1f mean %.1f sharp %.5f ratio %.3f verdict %s\n",
                gain, r.mean, r.sharpness, r.structure_ratio, to_string(r.verdict));
    CHECK(r.verdict == Verdict::GOOD);          // all three are in the exposure window
    if (ref < 0.0) {
      ref = r.sharpness;
    } else {
      // 5%: the frame is 8-bit, so a 1.3x gain on a level of 210 quantises to 255 and a
      // level of 20 to 26. The residual deviation is quantisation, not exposure
      // dependence, and it is 3% at this gain. Tighter than this would be pinning the
      // arithmetic of a decision, not the decision.
      CHECK(std::fabs(r.sharpness - ref) / ref < 0.05);
    }
  }
}

static void test_structure_ratio_pins_measurements()
{
  std::printf("  structure ratio separates texture from grain\n");
  // Real checkerboards: ratio above 1 (see the header's note on why).
  for (int sq : {15, 30, 60}) {
    auto f = checker(240, 240, sq);
    auto r = assess(f.view(), 10.0, 10.01);
    CHECK(r.verdict == Verdict::GOOD);
    CHECK(r.structure_ratio > 0.9);
  }
  // White noise: Laplacian variance is high, edges are everywhere, and only the scale
  // test sees the difference.
  auto n = noise(240, 240, 42);
  auto rn = assess(n.view(), 10.0, 10.01);
  CHECK(rn.sharpness > 0.3);                    // it looks "sharp" by every other measure
  CHECK(rn.edge_fraction > 0.5);
  CHECK(rn.structure_ratio < 0.35);
  CHECK(rn.verdict == Verdict::TOO_BLURRY);
}

static void test_single_edge_frame_is_rejected()
{
  std::printf("  a frame with one edge and nothing else is rejected\n");
  // What the camera sees in the last centimetre of the descent. A pose fitted to this has
  // an unobservable axis in the direction of the edge, so accepting it is worse than
  // having no frame at all -- the landing controller must be open-loop by then.
  auto f = checker(240, 240, 240);
  auto r = assess(f.view(), 10.0, 10.01);
  CHECK(r.structure_ratio < 0.45);
  CHECK(r.verdict == Verdict::TOO_BLURRY);
}

static void test_padded_stride_is_respected()
{
  std::printf("  row padding does not corrupt the score\n");
  Frame f;
  f.w = 200; f.h = 200; f.stride = 224;          // 24 bytes of padding per row
  f.px.assign(static_cast<size_t>(f.stride) * f.h, 0);
  auto tight = checker(200, 200, 25);
  for (int y = 0; y < f.h; ++y) {
    std::memcpy(&f.px[static_cast<size_t>(y) * f.stride],
                &tight.px[static_cast<size_t>(y) * tight.stride], 200);
  }
  auto rp = assess(f.view(), 10.0, 10.01);
  auto rt = assess(tight.view(), 10.0, 10.01);
  CHECK(rp.verdict == Verdict::GOOD);
  CHECK_NEAR(rp.sharpness, rt.sharpness, 1e-9);
}

static void test_degenerate_views_do_not_crash()
{
  std::printf("  degenerate views are rejected, not dereferenced\n");
  CHECK(assess(GrayView{}, 10.0, 10.0).verdict == Verdict::TOO_DARK);
  std::vector<uint8_t> tiny(4, 0);
  GrayView g{tiny.data(), 2, 2, 2};
  CHECK(!g.valid());
  CHECK(assess(g, 10.0, 10.0).verdict == Verdict::TOO_DARK);
}

static void ExposureLock_tests()
{
  std::printf("  exposure lock is hysteretic\n");
  ExposureLock lock(70.0, 190.0, 4, 10);
  // three good frames are not enough
  for (int i = 0; i < 3; ++i) { CHECK(!lock.update(120.0)); }
  CHECK(!lock.locked());
  // the fourth locks, and reports "apply now" exactly once
  CHECK(lock.update(120.0));
  CHECK(lock.locked());
  CHECK(!lock.update(122.0));

  // leaving the window slightly does not release ...
  for (int i = 0; i < 5; ++i) { CHECK(!lock.update(200.0)); }
  CHECK(lock.locked());
  // ... and coming back resets the out-of-window counter
  CHECK(!lock.update(150.0));
  CHECK(lock.locked());
  for (int i = 0; i < 5; ++i) { lock.update(210.0); }
  CHECK(lock.locked());

  // a firm excursion, held, releases
  for (int i = 0; i < 10; ++i) { lock.update(240.0); }
  CHECK(!lock.locked());
}

int main()
{
  std::printf("test_image_quality\n");
  test_sharp_marker_is_good();
  test_progressive_blur_degrades_monotonically();
  test_covered_lens_is_rejected();
  test_featureless_floor_is_rejected();
  test_dark_frame_is_rejected_before_sharpness();
  test_clipped_frame_is_too_bright();
  test_stale_wins_over_everything();
  test_future_stamp_is_stale();
  test_noise_on_a_covered_lens_is_not_sharp();
  test_sharpness_is_exposure_invariant();
  test_structure_ratio_pins_measurements();
  test_single_edge_frame_is_rejected();
  test_padded_stride_is_respected();
  test_degenerate_views_do_not_crash();
  ExposureLock_tests();

  std::printf("  %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
