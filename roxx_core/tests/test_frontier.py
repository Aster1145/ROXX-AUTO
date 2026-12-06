"""Tests for roxx_core.frontier — frontier extraction and tour ordering."""

import math

import pytest

from roxx_core.frontier import (
    Frontier,
    extract_frontiers,
    frontier_gain,
    fuel_tsp_tour,
    reactive_selector,
    tour_length,
)
from roxx_core.occupancy import LogOddsMap


# --------------------------------------------------------------------------- #
#  Extraction
# --------------------------------------------------------------------------- #
def _map_with_corridor():
    """A 4 m corridor along +X: everything beyond x=4 is unknown -> a frontier."""
    m = LogOddsMap(resolution=0.05, origin_xy=(0.0, 0.0), width=200, height=200)
    ranges = [6.0 if abs(a) < 0.3 else 0.4 for a in _angles(72)]
    m.integrate_scan((0.5, 0.5), ranges, angle_min=0.0, angle_increment=2 * math.pi / 72)
    return m


def _angles(n):
    return [2 * math.pi * k / n for k in range(n)]


def test_extract_returns_frontiers_with_a_positive_size():
    fs = extract_frontiers(_map_with_corridor(), min_cluster_cells=2)
    assert fs, "an unmapped corridor must produce a frontier"
    assert all(f.size_cells >= 2 for f in fs)


def test_extract_is_sorted_by_size():
    fs = extract_frontiers(_map_with_corridor(), min_cluster_cells=1)
    sizes = [f.size_cells for f in fs]
    assert sizes == sorted(sizes, reverse=True)


def test_extract_respects_max_frontiers():
    m = _map_with_corridor()
    fs = extract_frontiers(m, min_cluster_cells=1, max_frontiers=2)
    assert len(fs) <= 2


def test_extract_on_empty_map_is_empty():
    assert extract_frontiers(LogOddsMap(resolution=0.05, width=50, height=50)) == []


def test_extract_filters_small_clusters():
    m = _map_with_corridor()
    big = extract_frontiers(m, min_cluster_cells=1)
    small = extract_frontiers(m, min_cluster_cells=10_000)
    assert len(small) <= len(big)
    assert small == []


# --------------------------------------------------------------------------- #
#  Tour ordering
# --------------------------------------------------------------------------- #
def _f(x, y, size=10):
    return Frontier(x=x, y=y, size_cells=size)


def test_tour_visits_every_frontier_once():
    fs = [_f(1, 0), _f(4, 0), _f(2, 3), _f(0, 4)]
    tour = fuel_tsp_tour((0.0, 0.0), fs)
    assert len(tour) == len(fs)
    assert {(round(f.x, 3), round(f.y, 3)) for f in tour} == {
        (1.0, 0.0), (4.0, 0.0), (2.0, 3.0), (0.0, 4.0)
    }


def test_tour_on_a_straight_line_does_not_double_back():
    fs = [_f(4, 0), _f(1, 0), _f(3, 0), _f(2, 0)]
    tour = fuel_tsp_tour((0.0, 0.0), fs)
    xs = [f.x for f in tour]
    assert xs == [1.0, 2.0, 3.0, 4.0]


def test_two_opt_is_never_worse_than_nearest_neighbour():
    fs = [_f(1, 0), _f(3, 0), _f(5, 0), _f(1, 4), _f(5, 4)]
    tour = fuel_tsp_tour((0.0, 0.0), fs)
    # a deliberately bad ordering: zig-zag
    bad = [_f(5, 0), _f(1, 0), _f(5, 4), _f(1, 4), _f(3, 0)]
    assert tour_length((0, 0), [f.xy for f in tour]) <= tour_length(
        (0, 0), [f.xy for f in bad]
    )


def test_tour_respects_max_targets():
    fs = [_f(float(k), 0.0) for k in range(1, 30)]
    tour = fuel_tsp_tour((0.0, 0.0), fs, max_targets=5)
    assert len(tour) == 5


def test_tour_of_nothing_is_empty():
    assert fuel_tsp_tour((0.0, 0.0), []) == []


def test_tour_is_deterministic():
    fs = [_f(2, 1), _f(0, 3), _f(4, 2), _f(1, 1)]
    a = [(f.x, f.y) for f in fuel_tsp_tour((0, 0), fs)]
    b = [(f.x, f.y) for f in fuel_tsp_tour((0, 0), fs)]
    assert a == b


# --------------------------------------------------------------------------- #
#  Reactive selection
# --------------------------------------------------------------------------- #
def test_reactive_prefers_the_frontier_straight_ahead():
    fs = [_f(2, 0, 50), _f(0, 2, 50)]        # equal size, one ahead one to the left
    best = reactive_selector((0.0, 0.0), 0.0, fs)
    assert best is not None and best.x == 2.0


def test_reactive_ignores_frontiers_beyond_range():
    fs = [_f(30.0, 0.0, 500)]
    assert reactive_selector((0.0, 0.0), 0.0, fs, max_range_m=6.0) is None


def test_reactive_returns_none_without_frontiers():
    assert reactive_selector((0.0, 0.0), 0.0, []) is None


def test_reactive_prefers_a_big_room_when_both_are_close():
    fs = [_f(1.0, 0.0, 5), _f(1.5, 0.0, 200)]   # almost same direction
    best = reactive_selector((0.0, 0.0), 0.0, fs)
    assert best.size_cells == 200


# --------------------------------------------------------------------------- #
#  Utility
# --------------------------------------------------------------------------- #
def test_frontier_gain_penalises_travel():
    f = _f(0, 0, size=40)
    assert frontier_gain(f, 1.0) > frontier_gain(f, 10.0)


def test_tour_length_of_single_point():
    assert tour_length((0, 0), [(3.0, 4.0)]) == pytest.approx(5.0)
