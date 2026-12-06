# An exploration goal proposed by the frontier planner.
#
# Published by roxx_frontier_planner on /roxx/exploration/frontier_target and
# consumed by the mission manager, which turns it into a Nav2 goal.

std_msgs/Header header

# Centroid of the frontier cluster, "map" frame.
geometry_msgs/Point position

# Size of the cluster in 5 cm cells. Proportional to the length of the
# unexplored boundary, i.e. a cheap proxy for how much room is behind it.
uint32 size_cells

# FUEL TSP ordering: 0 is the next target on the tour. 255 means "not on the tour,
# offered only as a reactive fallback".
uint8 tour_index

# Estimated path length from the current pose, metres (BFS on the inflated costmap,
# not Euclidean).
float32 path_length_m

# Utility score the planner used, for logging and for the review deck.
float32 utility

# Why this frontier: "tsp_tour" or "reactive".
string reason
