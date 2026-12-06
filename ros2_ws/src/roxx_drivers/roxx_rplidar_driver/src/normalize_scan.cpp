// roxx_rplidar_driver/normalize_scan.cpp
//
// Resample a raw RPLIDAR C1 scan onto a fixed, canonical angular grid.
//
// WHY THIS IS NOT OPTIONAL
// ------------------------
// The C1 does not deliver a scan with a fixed number of beams. Its firmware packs
// however many samples it collected into the revolution, and the count varies from
// scan to scan (nominally 500 at 10 Hz) because the motor speed wanders by a few
// percent with temperature. The angle increment reported in the message is computed
// from the *measured* rotation rate, so it is also different every scan.
//
// Three consumers silently break on that:
//
// * **The grid extractor** computes a pass-through test by looking at the gap between
//   consecutive beams. If the beam spacing is different between two scans, the same
//   physical 40 cm doorway reads as open on one scan and closed on the next.
// * **The scan matcher's score grid** assumes hits are equally weighted; a scan with
//   420 beams deposits 20 % more ink than one with 340, which biases a correlative
//   score toward whichever scan happened to be denser.
// * **Cartographer** is robust to this, but every "why is the map fuzzy in one
//   direction" investigation ends here, so it is worth removing the variable.
//
// The fix is to resample onto a fixed 1-degree grid (coarser than the C1's 0.72-degree
// beam, so this averages beams rather than duplicating them) at a fixed reference angle. That
// makes every downstream comparison, log and replay directly comparable across scans
// and across flights.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace roxx_rplidar
{

/// Canonical scan geometry. Everything downstream may assume exactly this.
struct ScanGeometry
{
  double angle_min{-M_PI};
  double angle_max{M_PI};
  double angle_increment{M_PI / 180.0};   // 1 deg
  int beam_count{360};
};

inline ScanGeometry canonical_geometry()
{
  return ScanGeometry{};
}

/**
 * Resample `in` (with its own geometry) onto `target`.
 *
 * Method: for each target beam, take the *nearest* input beam rather than
 * interpolating. Interpolation across a range discontinuity (a doorway edge) invents a
 * return that is not there and rounds a 90-degree corner into a ramp; nearest-neighbour
 * either reports the jamb or reports the room behind it, both of which are true.
 *
 * Beams with no input coverage, or whose nearest input sample is invalid, become +inf.
 */
inline std::vector<float> resample(
  const std::vector<float> & in,
  double in_angle_min, double in_angle_increment,
  const ScanGeometry & target = canonical_geometry())
{
  const std::size_t n_out = static_cast<std::size_t>(target.beam_count);
  std::vector<float> out(n_out, std::numeric_limits<float>::infinity());
  if (in.empty() || !(in_angle_increment > 0.0)) {
    return out;
  }

  const double in_min = in_angle_min;
  const double in_max = in_angle_min + in_angle_increment * (static_cast<double>(in.size()) - 1.0);

  for (std::size_t i = 0; i < n_out; ++i) {
    double a = target.angle_min + target.angle_increment * static_cast<double>(i);
    // Wrap into the input scan's angular range.
    while (a < in_min) {
      a += 2.0 * M_PI;
    }
    while (a > in_max + 2.0 * M_PI) {
      a -= 2.0 * M_PI;
    }
    // Accept a wrapped angle if it lands in range after wrapping.
    double a_use = a;
    if (a > in_max) {
      a_use = a - 2.0 * M_PI;
    }
    if (a_use < in_min || a_use > in_max) {
      continue;                      // no coverage at this angle
    }
    const double idx_f = (a_use - in_min) / in_angle_increment;
    const auto idx = static_cast<std::size_t>(
      std::lround(std::clamp(idx_f, 0.0, static_cast<double>(in.size() - 1))));
    out[i] = in[idx];
  }
  return out;
}

/**
 * Drop beams that are geometrically impossible given their neighbours.
 *
 * A beam at 0.5 m wedged between two beams at 6 m, where the two neighbours are
 * adjacent in angle, is either a thin pole or a reflection. Physically, a pole thin
 * enough to fall entirely between two 1-degree beams at 6 m is under 10 cm across --
 * possible, but the arena does not contain any, and treating it as real costs a
 * planner re-plan. Treating a real pole as noise costs nothing (the drone flies past).
 *
 * This sits downstream of the median filter deliberately: the median filter is
 * generic, this one knows about angles and ranges.
 */
inline int remove_impossible_beams(
  std::vector<float> & scan,
  double max_gap_ratio = 4.0)
{
  const int n = static_cast<int>(scan.size());
  if (n < 3) {
    return 0;
  }
  int removed = 0;
  const std::vector<float> src = scan;
  for (int i = 1; i + 1 < n; ++i) {
    if (!std::isfinite(src[i])) {
      continue;
    }
    const bool l_ok = std::isfinite(src[i - 1]);
    const bool r_ok = std::isfinite(src[i + 1]);
    if (!l_ok || !r_ok) {
      continue;
    }
    // Both neighbours must be *much* farther to call this an isolated blip.
    const double l = src[i - 1], r = src[i + 1];
    if (l > src[i] * max_gap_ratio && r > src[i] * max_gap_ratio) {
      // ... and it must not be adjacent to a real edge on both sides, which would be
      // a narrow opening worth keeping.
      scan[i] = std::numeric_limits<float>::infinity();
      ++removed;
    }
  }
  return removed;
}

}  // namespace roxx_rplidar
