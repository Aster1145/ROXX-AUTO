// The FUEL tour is header-only (see include/roxx_frontier_planner/fuel_tsp_tour.hpp).
//
// This translation unit exists so the algorithms get a real symbol in a static library:
// without it, a purely inline header produces no object file and the CMake target has
// nothing to archive. It also gives the header a place to live if it ever needs
// non-inline code.

#include "roxx_frontier_planner/fuel_tsp_tour.hpp"

namespace roxx_frontier
{
// Explicit instantiations keep the symbol visible for the linker and for anyone who
// wants to call the tour from a dynamically loaded component.
template std::vector<std::size_t> fuel_tour_indices(
  const Point2 &, const std::vector<Point2> &, int);
}  // namespace roxx_frontier
