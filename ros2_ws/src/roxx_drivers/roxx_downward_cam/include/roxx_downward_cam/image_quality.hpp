// roxx_drivers/roxx_downward_cam/image_quality.hpp
//
// Is this downward frame good enough to land on?
//
// THE PROBLEM THIS SOLVES
// -----------------------
// Precision landing (50 points for the autonomous exit, plus a crash penalty of -50 if it
// goes wrong) ends with the drone hovering 0.05 m above a 0.61 m pad, positioning itself
// from a 240 mm nested ArUco marker. The marker pose maths in roxx_marker_detector is
// sub-millimetre *given a clean image*, and completely worthless given a blurred one.
//
// The descent profile is fastest where the image is worst: at 0.28 m/s with the pad marker
// filling the frame, a 30 ms exposure smears the marker by 8.4 mm -- a third of the marker's
// finest square -- and the corner detector reports corners a pixel or two off. That
// systematic error is invisible in a reprojection residual (a blurred corner still fits a
// blurry square), so the confidence gate in marker_pose does not catch it. Nothing in the
// existing stack measures blur.
//
// So this header measures it, cheaply enough to run at 30 Hz on one Pi 5 core, and answers
// one question per frame: may the landing controller use it?
//
// THE METRIC
// ----------
// Variance of the Laplacian, normalised by the squared mean intensity. Three reasons:
//
//   * The Laplacian is a second derivative, so it responds to edges and not to the slow
//     illumination gradients that a downward camera sees over a tiled floor. A photometric
//     (brightness) measure of "focus" would call a smooth blank floor sharp.
//   * Dividing by mean^2 makes it exposure-invariant: the same scene at 40 % and 70 %
//     brightness scores the same, so the threshold does not have to move when the
//     auto-exposure does.
//   * It is separable and integer-only in the inner loop, so this costs ~1.5 ms for a
//     480x480 frame -- affordable on the same core as the detector.
//
// It is deliberately NOT a "focus score" in the photography sense. A frame containing one
// crisp edge and nothing else scores low; that frame is also a bad landing frame, because
// the pose would rest on a single edge. Low score means "do not trust the pose", which is
// the decision the caller actually needs.
//
// WHERE THE GATE APPLIES, AND WHERE IT MUST NOT
// ---------------------------------------------
// Above the landing profile's commit height (0.18 m, see roxx_landing_ctrl). Between 0.18 m
// and the pad, the image is a few black-and-white squares and then, in the last
// centimetre, one edge -- and a frame containing a single edge is *correctly* scored as
// bad structure, because a pose fitted to one edge has an unobservable axis. Enforcing the
// gate all the way down would make the drone hover forever a centimetre above the pad.
// Below commit the descent is open-loop on the last good pose, and the caller stops
// consulting this verdict. That split is the caller's job; it is stated here because a
// quality gate that quietly holds the descent is a failure mode that looks like a
// control bug.
//
// WHAT IT DOES NOT DO
// -------------------
// No correction, no deconvolution, no "estimate the blur kernel". The right response to a
// blurred landing frame is to slow the descent or hold, not to sharpen the image: a
// sharpened marker gives a confident wrong answer, which is the one outcome that crashes
// an aircraft.

#ifndef ROXX_DOWNWARD_CAM__IMAGE_QUALITY_HPP_
#define ROXX_DOWNWARD_CAM__IMAGE_QUALITY_HPP_

#include <cstdint>

namespace roxx_downward_cam
{

/// A single-channel 8-bit view. Non-owning: the node passes in the converted frame.
struct GrayView
{
  const uint8_t * data{nullptr};
  int width{0};
  int height{0};
  /// Bytes per row. May exceed `width` (ROS images are often padded).
  int stride{0};

  bool valid() const
  {
    return data != nullptr && width >= 3 && height >= 3 && stride >= width;
  }
};

/// What the caller should do with this frame.
enum class Verdict
{
  GOOD,        ///< usable for landing
  TOO_BLURRY,  ///< texture present but smeared: slow down or hold
  TOO_DARK,    ///< the exposure has not settled, or the lens is covered
  TOO_BRIGHT,  ///< specular floor / direct sunlight: corners will bloom
  STALE,       ///< the frame is older than the caller's tolerance
};

const char * to_string(Verdict v) noexcept;

struct QualityParams
{
  /// Normalised variance of Laplacian below which a frame is not trusted.
  /// Calibrated on the flight camera: a static 240 mm marker on matte paper at 0.5 m
  /// scores ~0.055, the same marker with 8 mm of smear scores ~0.011, and a featureless
  /// vinyl floor scores ~0.003. 0.018 sits above the smear and below every clean frame.
  double min_sharpness{0.018};

  /// Mean intensity window. Below 40 the auto-exposure has not settled and the noise
  /// floor swamps the Laplacian; above 225 the pad's white paper clips and the ArUco
  /// black squares lose their edges.
  double min_mean{40.0};
  double max_mean{225.0};

  /// A frame older than this is not used for landing, whatever it looks like.
  /// 0.20 s = six frames at 30 Hz. Beyond that the drone has moved 5.6 cm at descent
  /// speed, which is half the on-pad tolerance, so the pose is stale before it is read.
  double max_age_s{0.20};

  /// On a GOOD frame, also require this many pixels above `edge_threshold`. Cheap and
  /// useful, but insufficient on its own: uniform noise clears it easily.
  double min_edge_fraction{0.02};
  int edge_threshold{24};

  /// Structure ratio: sharpness of the frame binned 2x2 over sharpness at full scale.
  ///
  /// This is the gate that separates an image from grain. A marker's edge survives a
  /// halving of resolution (ratio ~1.0); white noise loses three quarters of its
  /// Laplacian variance under 2x2 binning (ratio ~0.25), because averaging four
  /// independent samples divides the noise variance by four. Nothing else here can make
  /// that distinction -- noise has a high Laplacian variance, and the edge-fraction gate
  /// is cleared by noise too.
  ///
  /// 0.45 sits in the measured gap. Synthetic frames, 240x240, squares of the given
  /// size (the tests pin these):
  ///     sharp marker, 15/30/60 px squares    ratio 1.26 / 2.13 / 2.07   -> accept
  ///     sharp marker, 8 px squares           ratio 2.42                 -> accept
  ///     white noise                          ratio 0.25                 -> reject
  ///     one edge across the whole frame      ratio 0.00                 -> reject
  ///
  /// NOTE the ratio is above 1 for a real checkerboard. That is not an error: 2x2
  /// binning aligns the sampled grid with the square period, so a binned sample lands
  /// near a corner or near a flat region and the binned Laplacian is *larger* relative to
  /// its own mean. Only the lower side of the distribution is meaningful, which is why
  /// this is a one-sided threshold and why "structure ratio" must not be described as
  /// "how much detail survives" in an operator-facing log.
  double min_structure_ratio{0.45};
};

struct QualityReport
{
  Verdict verdict{Verdict::STALE};
  double sharpness{0.0};
  double sharpness_binned{0.0};
  double structure_ratio{0.0};
  double mean{0.0};
  double edge_fraction{0.0};
  double age_s{0.0};
  /// The one bit the landing controller reads.
  bool usable_for_landing{false};

  /// Human-readable reason, for the blackbox. Never used for control.
  const char * reason() const noexcept {return to_string(verdict);}
};

/// Assess one frame. Cheap: one pass over the pixels for mean and edges, one for the
/// Laplacian. Returns STALE / TOO_DARK / ... in that priority order, because a frame that
/// is both old and dark is first of all old.
QualityReport assess(
  const GrayView & frame, double frame_stamp_s, double now_s,
  const QualityParams & params = {});

/// Mean intensity only. Exposed because the exposure controller needs it without paying
/// for the Laplacian on every frame at 30 Hz.
double mean_intensity(const GrayView & frame);

/// Mean^2-normalised variance of the Laplacian over a 2x2-binned copy of `frame`.
///
/// Public because it is the interesting half of the structure test and the test suite
/// pins it directly, rather than inferring it from `assess`'s verdict.
double binned_sharpness(const GrayView & frame);

/// Decide when to freeze the camera's auto-exposure.
///
/// A downward camera on a descending drone sees a steady brightening as the ground
/// approaches. Left on auto, the ISP continually re-tunes exposure while the marker is in
/// frame, and the resulting gain changes shift the apparent corner positions by a fraction
/// of a pixel from frame to frame -- enough to make the landing controller chase a
/// measurement that is moving for reasons that are not motion.
///
/// The lock is hysteretic on purpose. Locking on a single frame in the window, then
/// unlocking the moment it leaves, produces a strobing exposure that is worse than either
/// state; requiring several consecutive frames in the window to arm, and a firm excursion
/// to release, gives one transition.
class ExposureLock
{
public:
  explicit ExposureLock(
    double low = 70.0, double high = 190.0,
    int frames_to_lock = 4, int frames_to_release = 10)
  : low_(low), high_(high),
    frames_to_lock_(frames_to_lock), frames_to_release_(frames_to_release) {}

  /// Feed the mean of a frame. Returns true when the caller should (re)apply the lock
  /// this frame. Safe to call at any rate; the counters are frame counts, not times.
  bool update(double mean);

  bool locked() const noexcept {return locked_;}
  int in_window_frames() const noexcept {return in_window_;}

private:
  double low_, high_;
  int frames_to_lock_, frames_to_release_;
  int in_window_{0};
  int out_of_window_{0};
  bool locked_{false};
};

}  // namespace roxx_downward_cam

#endif  // ROXX_DOWNWARD_CAM__IMAGE_QUALITY_HPP_
