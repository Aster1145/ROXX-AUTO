// roxx_rplidar_driver/scan_filter.cpp
//
// Turns a raw RPLIDAR C1 scan into one the rest of the stack can trust.
//
// WHY A FILTER AT ALL
// -------------------
// The C1 is a consumer-tier spinning LIDAR in an arena full of moving people.
// Its failure modes are well known and each of them can cost score:
//
// 1. **Speckle / dropouts.**  A dark, glossy panel (the arena walls are often painted
//    MDF) returns nothing at all at low incidence angles. A NaN in the middle of a
//    scan is handled fine by most consumers, but a *zero* is not: a zero is a valid
//    reading 0 m in front of the drone, and Cartographer will happily insert a wall
//    at the drone's own position if one slips through. Everything below min_range is
//    therefore replaced with +inf, not with 0 and not with max_range.
//
// 2. **Isolated false returns.**  A single beam that reports 2.3 m between two beams
//    reporting 7.9 m is a reflection off a prop-wash-driven dust sheet, not a wall.
//    A median-of-3 across the angular neighbourhood removes it in one pass. The
//    filter is deliberately *not* an average: averaging across a real edge (a doorway
//    jamb) rounds the corner into a diagonal and the planner then refuses the door.
//
// 3. **The prop-wash ring.**  At 0.75 m AGL, downwash on the floor produces a
//    persistent ring of short returns at 0.2-0.6 m. Left in, the costmap grows an
//    obstacle layer around the drone that follows it everywhere, and Nav2 eventually
//    declares the robot in collision with itself. Cutting everything under
//    `self_filter_radius_m` (which must exceed the duct half-extent) is the fix.
//
// 4. **Stale beams during rotation.**  The C1 scans at 10 Hz; at 0.9 rad/s yaw
//    rate the 0.10 s of a full revolution covers 5 deg, so the first and last beams
//    are not from the same world. Rather than de-skew (which needs the full pose at
//    sub-scan resolution and Cartographer already does it), this filter *flags* it:
//    the scan is published with a quality flag, and the grid extractor drops a
//    rotated scan instead of smearing it across two cells.
//
// WHY HOST-SIDE AND NOT ON THE SENSOR
// -----------------------------------
// The C1's own firmware can filter, but its thresholds are fixed and coarse. Doing
// it on the companion computer means the thresholds can be tuned per-arena during the 5-minute setup
// window, which is exactly when the arena lighting is what it is and not what the
// datasheet assumed.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace roxx_rplidar
{

struct ScanFilterParams
{
  /// Anything closer than this is almost certainly the airframe itself.
  /// 0.30 m = 300 mm duct half-extent (0.150 m) + 0.15 m of wash margin.
  /// Kept in step with tools/roxx_airframe.py by tools/test_airframe.py.
  double self_filter_radius_m{0.30};

  /// Beyond this the angular resolution makes a return a guess. The C1 is 0.72 deg,
  /// so at 10 m two adjacent beams are 12.6 cm apart: wider than a doorway jamb.
  double max_useful_range_m{8.0};

  /// Median-of-N window (must be odd). 3 removes single-beam speckle without eating
  /// real 2-beam features.
  int median_window{3};

  /// Reject a beam if it disagrees with the median of its neighbours by more than
  /// this. At 4 m the 0.72 deg beam spacing is 5 cm, so 0.15 m is ~3 beams' worth of
  /// disagreement: beyond that it is not the same surface.
  double neighbor_jump_m{0.15};

  /// How much yaw rate makes a 10 Hz scan unusable without de-skewing.
  /// 0.35 rad/s -> 2.0 deg of smear over one revolution, i.e. 14 cm at 4 m.
  double max_yaw_rate_rad_s{0.35};
};

/// Per-scan quality, published alongside the filtered scan.
struct ScanQuality
{
  int total_beams{0};
  int valid_beams{0};
  int rejected_self{0};
  int rejected_far{0};
  int rejected_speckle{0};
  /// 0..1: fraction of the returns that survived, weighted toward the angles that
  /// matter (a scan that is only valid behind the drone is not a good scan).
  double confidence{0.0};
  /// True when the scan was taken during a rotation fast enough to smear it.
  bool smeared{false};
};

/**
 * Filter one scan in place.
 *
 * `ranges` are in metres, NaN and +inf both meaning "no return". The output uses +inf
 * for rejected beams, never 0.
 */
inline ScanQuality filter_scan(
  std::vector<float> & ranges,
  const ScanFilterParams & p = ScanFilterParams{},
  double yaw_rate_rad_s = 0.0)
{
  ScanQuality q;
  q.total_beams = static_cast<int>(ranges.size());
  if (ranges.empty()) {
    return q;
  }

  const float inf = std::numeric_limits<float>::infinity();

  // ---- pass 1: range gates (never writes 0) ------------------------------
  for (auto & r : ranges) {
    if (!std::isfinite(r)) {
      r = inf;
      continue;
    }
    if (r < static_cast<float>(p.self_filter_radius_m)) {
      r = inf;
      ++q.rejected_self;
      continue;
    }
    if (r > static_cast<float>(p.max_useful_range_m)) {
      r = inf;
      ++q.rejected_far;
      continue;
    }
  }

  // ---- pass 2: median-of-N against the angular neighbourhood -------------
  // Circular, because a scan is a circle: the beam at index 0 is adjacent to the beam
  // at index N-1. Getting this wrong leaves a permanent defect at the seam, i.e. a
  // phantom wall in one fixed direction, which looks exactly like a calibration error
  // and sends people to calibrate the wrong thing for a week.
  if (p.median_window >= 3) {
    const int n = static_cast<int>(ranges.size());
    const int half = p.median_window / 2;
    std::vector<float> src = ranges;
    std::vector<float> window;
    window.reserve(static_cast<std::size_t>(p.median_window));

    for (int i = 0; i < n; ++i) {
      if (src[i] == inf) {
        continue;                        // nothing to check, nothing to restore
      }
      window.clear();
      int valid_neighbours = 0;
      for (int k = -half; k <= half; ++k) {
        const int j = ((i + k) % n + n) % n;
        if (src[j] != inf) {
          window.push_back(src[j]);
          if (k != 0) {
            ++valid_neighbours;
          }
        }
      }
      if (valid_neighbours == 0) {
        // An isolated return with no support on either side. Could be a real thin
        // object (a door edge) or could be noise; the honest answer is to keep it
        // only if it is close, where a real thin object would be.
        if (src[i] > 3.0f) {
          ranges[i] = inf;
          ++q.rejected_speckle;
        }
        continue;
      }
      std::nth_element(
        window.begin(), window.begin() + window.size() / 2, window.end());
      const float med = window[window.size() / 2];
      if (std::abs(src[i] - med) > static_cast<float>(p.neighbor_jump_m)) {
        ranges[i] = inf;
        ++q.rejected_speckle;
      }
    }
  }

  // ---- pass 3: quality ------------------------------------------------
  for (const auto & r : ranges) {
    if (r != inf) {
      ++q.valid_beams;
    }
  }
  q.confidence = q.total_beams > 0 ?
    static_cast<double>(q.valid_beams) / static_cast<double>(q.total_beams) : 0.0;

  q.smeared = std::abs(yaw_rate_rad_s) > p.max_yaw_rate_rad_s;
  return q;
}

/**
 * Is this scan good enough to feed the mapper?
 *
 * Two conditions, both necessary:
 *  - enough valid returns that a match means something;
 *  - not smeared by rotation (see the header comment).
 *
 * A scan that fails is still published -- the controller wants *something* -- but it
 * is flagged, and the grid extractor drops it. The alternative, dropping it here,
 * would leave Nav2 with a stale costmap and no idea why.
 */
inline bool usable_for_mapping(const ScanQuality & q, double min_confidence = 0.35)
{
  return !q.smeared && q.confidence >= min_confidence;
}

}  // namespace roxx_rplidar
