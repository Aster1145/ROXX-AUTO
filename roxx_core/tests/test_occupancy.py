"""Tests for roxx_core.occupancy — log-odds mapping and the 1 m edge voter."""

import math

import pytest

from roxx_core.grid import Edge, CellState, GridMap, ORIENT_H, ORIENT_V
from roxx_core.occupancy import (
    CellVoter,
    LogOddsMap,
    bresenham,
    HIT_LOG_ODDS,
    MISS_LOG_ODDS,
)


# --------------------------------------------------------------------------- #
#  Bresenham
# --------------------------------------------------------------------------- #
def test_bresenham_endpoints_included():
    line = bresenham(0, 0, 3, 0)
    assert line[0] == (0, 0)
    assert line[-1] == (3, 0)
    assert len(line) == 4


def test_bresenham_diagonal_is_contiguous():
    line = bresenham(0, 0, 5, 5)
    assert line == [(i, i) for i in range(6)]


def test_bresenham_steep_line_steps_once_per_row():
    line = bresenham(0, 0, 1, 5)
    assert line[0] == (0, 0) and line[-1] == (1, 5)
    for (x0, y0), (x1, y1) in zip(line, line[1:]):
        assert abs(x1 - x0) <= 1 and abs(y1 - y0) == 1


# --------------------------------------------------------------------------- #
#  Log-odds occupancy
# --------------------------------------------------------------------------- #
def test_free_space_ray_and_occupied_endpoint():
    m = LogOddsMap(resolution=0.05, origin_xy=(0.0, 0.0), width=200, height=200)
    m.integrate_scan((1.0, 1.0), [2.0], angle_min=0.0, angle_increment=0.1)
    # A cell 1 m along the beam is free
    cx, cy = m.to_cell(2.0, 1.0)
    assert m.is_free(cx, cy)
    # The endpoint is occupied
    ex, ey = m.to_cell(3.0, 1.0)
    assert m.is_occupied(ex, ey)


def test_log_odds_are_clamped():
    m = LogOddsMap(resolution=0.05, width=100, height=100)
    cx, cy = m.to_cell(1.0, 1.0)
    for _ in range(200):
        m._add(cx, cy, HIT_LOG_ODDS)
    assert m.value(cx, cy) <= 3.5
    for _ in range(400):
        m._add(cx, cy, MISS_LOG_ODDS)
    assert m.value(cx, cy) >= -3.5


def test_invalid_range_returns_are_ignored():
    m = LogOddsMap(resolution=0.05, width=100, height=100)
    n = m.integrate_scan(
        (1.0, 1.0), [float("inf"), 0.0, 99.0, float("nan")],
        angle_min=0.0, angle_increment=0.1, range_max=12.0,
    )
    assert n == 0
    assert m.known_count() == 0


def test_probability_monotonic_in_logodds():
    m = LogOddsMap(resolution=0.05, width=10, height=10)
    cx, cy = m.to_cell(0.25, 0.25)
    m.logodds[(cx, cy)] = 0.0
    p0 = m.probability(cx, cy)
    m.logodds[(cx, cy)] = 1.0
    assert m.probability(cx, cy) > p0


def test_frontier_cells_are_free_cells_next_to_unknown():
    m = LogOddsMap(resolution=0.05, origin_xy=(0.0, 0.0), width=100, height=100)
    m.integrate_scan((0.5, 0.5), [1.0], angle_min=0.0, angle_increment=0.1)
    f = m.frontier_cells(min_cluster=1)
    assert f, "a ray into empty space must create a frontier"


def test_out_of_bounds_writes_are_dropped():
    m = LogOddsMap(resolution=0.05, width=10, height=10)
    m._add(-5, -5, HIT_LOG_ODDS)
    m._add(999, 999, HIT_LOG_ODDS)
    assert m.known_count() == 0


# --------------------------------------------------------------------------- #
#  CellVoter — the 220-point component
# --------------------------------------------------------------------------- #
def _square_room(voter: CellVoter, g: GridMap):
    """One free cell surrounded by walls, observed from its centre."""
    g.set_cell_state(0, 0, CellState.FREE)
    g.set_walls(0, 0, n=Edge.WALL, e=Edge.WALL, s=Edge.WALL, w=Edge.WALL)
    # 360-degree scan from the centre of a 1 m box: every beam terminates on an edge
    ranges = [0.5] * 36
    voter.observe_scan((0.5, 0.5), ranges, angle_min=0.0, angle_increment=2 * math.pi / 36)
    voter.observe_pose((0.5, 0.5))
    return g


def test_all_edges_blocked_from_inside_a_sealed_box():
    v = CellVoter(origin_xy=(0.0, 0.0), width=3, height=3)
    g = GridMap(width=3, height=3)
    _square_room(v, g)
    v.apply_to(g)
    edges = g.cell_edges(0, 0)
    assert all(e is Edge.WALL for e in edges.values()), edges
    assert g.cell_state(0, 0) is CellState.FREE


def test_traversal_opens_an_edge_even_if_lidar_disagrees():
    v = CellVoter(origin_xy=(0.0, 0.0), width=3, height=3)
    # Lots of "blocked" evidence on the boundary between (0,0) and (1,0)
    for _ in range(20):
        v._bump(v.blocked, (ORIENT_V, 1, 0))
    # ... but the drone actually flew from (0,0) into (1,0)
    v.observe_pose((1.5, 0.5), prev_xy=(0.5, 0.5))
    out = v.resolve()
    assert out[(ORIENT_V, 1, 0)] is Edge.OPEN


def test_wall_needs_more_evidence_than_a_single_glancing_beam():
    v = CellVoter(origin_xy=(0.0, 0.0), width=3, height=3, min_hits=3)
    v._bump(v.blocked, (ORIENT_V, 1, 0))
    assert (ORIENT_V, 1, 0) not in v.resolve()


def test_opening_requires_stricter_evidence_than_wall():
    v = CellVoter(origin_xy=(0.0, 0.0), width=3, height=3,
                  min_hits=3, open_min_hits=6)
    # 4 pass-through hits: enough for a wall, not enough to declare an opening
    for _ in range(4):
        v._bump(v.passable, (ORIENT_H, 0, 1))
    assert (ORIENT_H, 0, 1) not in v.resolve()


def test_contested_edge_remains_unknown():
    v = CellVoter(origin_xy=(0.0, 0.0), width=3, height=3, min_hits=3)
    for _ in range(10):
        v._bump(v.blocked, (ORIENT_V, 1, 0))
        v._bump(v.passable, (ORIENT_V, 1, 0))
    assert (ORIENT_V, 1, 0) not in v.resolve()


def test_corner_grazing_beam_does_not_open_an_edge():
    """A ray that skims a cell corner must not vote on either boundary."""
    v = CellVoter(origin_xy=(0.0, 0.0), width=3, height=3)
    # Ray from (0.5, 0.5) at 45 deg crosses x=1 and y=1 exactly at the corner.
    v.observe_scan(
        (0.5, 0.5), [2.0], angle_min=math.pi / 4, angle_increment=0.0, range_max=10.0
    )
    assert v.passable == {}, v.passable


def test_corridor_scan_marks_one_open_edge_one_wall():
    """Standing in a 1 m corridor: east/west pass through, north/south are walls."""
    v = CellVoter(origin_xy=(0.0, 0.0), width=5, height=1, band=0.14)
    ranges = []
    n = 72
    for k in range(n):
        a = 2 * math.pi * k / n
        # corridor along x: free until |y| = 0.5, free along x
        if abs(math.sin(a)) < 0.4:
            ranges.append(8.0)
        else:
            ranges.append(0.5 / max(abs(math.sin(a)), 1e-3))
    v.observe_scan((2.5, 0.5), ranges, angle_min=0.0, angle_increment=2 * math.pi / n)
    out = v.resolve()
    assert out.get((ORIENT_V, 2, 0)) is Edge.OPEN or out.get((ORIENT_V, 3, 0)) is Edge.OPEN
    assert out.get((ORIENT_H, 2, 0)) is Edge.WALL
    assert out.get((ORIENT_H, 2, 1)) is Edge.WALL


def test_cell_with_two_open_edges_is_free():
    v = CellVoter(origin_xy=(0.0, 0.0), width=3, height=3)
    v._bump(v.traversed, (ORIENT_V, 0, 1), 1)
    v._bump(v.traversed, (ORIENT_V, 1, 1), 1)
    g = GridMap(width=3, height=3)
    v.apply_to(g)
    assert g.cell_state(0, 1) is CellState.FREE


def test_stats_reports_every_evidence_class():
    v = CellVoter(origin_xy=(0.0, 0.0), width=3, height=3)
    v._bump(v.blocked, (ORIENT_V, 1, 0))
    v._bump(v.passable, (ORIENT_H, 0, 1))
    v._bump(v.traversed, (ORIENT_V, 2, 2))
    v.observe_pose((0.5, 0.5))
    s = v.stats()
    assert s["edges_blocked"] == 1
    assert s["edges_passable"] == 1
    assert s["edges_traversed"] == 1
    assert s["cells_visited"] == 1
