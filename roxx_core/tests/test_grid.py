"""Tests for roxx_core.grid — the 1 m reference grid and its reference labels."""

import math

import pytest

from roxx_core.grid import (
    CELL_SIZE,
    Edge,
    CellState,
    GridMap,
    compare_cells,
    make_reference,
    parse_reference,
    ORIENT_H,
    ORIENT_V,
)


# --------------------------------------------------------------------------- #
#  Reference labels — these strings are what the jury reads off the map
# --------------------------------------------------------------------------- #
def test_reference_letters_and_two_digit_rows():
    assert make_reference(0, 0) == "A01"
    assert make_reference(1, 6) == "B07"     # column B, row 7
    assert make_reference(14, 14) == "O15"   # far corner of a 15 x 15 arena


def test_reference_round_trip():
    for i in range(15):
        for j in range(15):
            assert parse_reference(make_reference(i, j)) == (i, j)


def test_reference_rejects_garbage():
    for bad in ("", "A", "A1", "1A", "AA01", "A0", "!!!"):
        with pytest.raises(ValueError):
            parse_reference(bad)


def test_reference_out_of_range():
    with pytest.raises(ValueError):
        make_reference(26, 0)
    with pytest.raises(ValueError):
        make_reference(0, -1)


# --------------------------------------------------------------------------- #
#  World <-> cell mapping.  A one-cell error here zeroes the survivor score.
# --------------------------------------------------------------------------- #
def test_world_to_cell_follows_origin_offset():
    g = GridMap(origin_xy=(-0.5, -0.5))
    assert g.world_to_cell(0.0, 0.0) == (0, 0)
    assert g.world_to_cell(-0.49, -0.49) == (0, 0)
    assert g.world_to_cell(0.51, 0.0) == (1, 0)
    assert g.world_to_cell(-0.51, -0.51) == (-1, -1)


def test_cell_center_and_reference_agree():
    g = GridMap(origin_xy=(-0.5, -0.5))
    for cell in [(0, 0), (3, 4), (9, 8)]:
        x, y = g.cell_to_world_center(*cell)
        assert g.world_to_cell(x, y) == cell
        assert g.reference_of_point(x, y) == g.reference(*cell)


def test_reference_of_point_outside_arena_is_none():
    g = GridMap(width=5, height=5)
    assert g.reference_of_point(-3.0, 0.0) is None
    assert g.reference_of_point(99.0, 0.0) is None


def test_point_exactly_on_cell_boundary_belongs_to_upper_cell():
    # A survivor standing exactly on a grid line must resolve deterministically,
    # otherwise the tag flickers between two cells frame to frame.
    g = GridMap(origin_xy=(0.0, 0.0))
    assert g.world_to_cell(1.0, 1.0) == (1, 1)
    assert g.world_to_cell(0.999, 0.999) == (0, 0)


# --------------------------------------------------------------------------- #
#  Edge storage must be canonical: two neighbouring cells cannot disagree
# --------------------------------------------------------------------------- #
def test_shared_edge_is_one_value():
    g = GridMap()
    g.set_edge(ORIENT_V, 1, 0, Edge.WALL)       # boundary between (0,0) and (1,0)
    assert g.cell_edges(0, 0)["east"] is Edge.WALL
    assert g.cell_edges(1, 0)["west"] is Edge.WALL
    g.set_edge(ORIENT_V, 1, 0, Edge.OPEN)
    assert g.cell_edges(0, 0)["east"] is Edge.OPEN
    assert g.cell_edges(1, 0)["west"] is Edge.OPEN


def test_set_walls_helper_matches_edge_helpers():
    g = GridMap()
    g.set_walls(2, 3, n=Edge.OPEN, s=Edge.WALL, e=Edge.OPEN, w=Edge.WALL)
    assert g.edge(ORIENT_H, 2, 4) is Edge.OPEN
    assert g.edge(ORIENT_H, 2, 3) is Edge.WALL
    assert g.edge(ORIENT_V, 3, 3) is Edge.OPEN
    assert g.edge(ORIENT_V, 2, 3) is Edge.WALL


def test_unknown_is_the_default_not_a_guess():
    g = GridMap()
    assert g.cell_edges(5, 5)["north"] is Edge.UNKNOWN
    assert g.cell_state(5, 5) is CellState.UNKNOWN


# --------------------------------------------------------------------------- #
#  Navigation queries
# --------------------------------------------------------------------------- #
def _two_cell_room():
    g = GridMap()
    g.set_cell_state(0, 0, CellState.FREE)
    g.set_cell_state(1, 0, CellState.FREE)
    g.set_walls(0, 0, n=Edge.WALL, e=Edge.OPEN, s=Edge.WALL, w=Edge.WALL)
    g.set_walls(1, 0, n=Edge.WALL, e=Edge.WALL, s=Edge.WALL, w=Edge.OPEN)
    return g


def test_free_neighbours_follows_open_edges():
    g = _two_cell_room()
    assert g.free_neighbours(0, 0) == [(1, 0)]
    assert g.free_neighbours(1, 0) == [(0, 0)]


def test_wall_cell_is_not_a_neighbour():
    g = _two_cell_room()
    g.set_cell_state(1, 0, CellState.WALL)
    assert g.free_neighbours(0, 0) == []


def test_kind_of_corridor_room_junction():
    g = GridMap()
    # straight-through corridor: east+west open
    g.set_cell_state(1, 1, CellState.FREE)
    g.set_walls(1, 1, n=Edge.WALL, e=Edge.OPEN, s=Edge.WALL, w=Edge.OPEN)
    assert g.kind_of(1, 1) == "corridor"
    # dead end
    g.set_walls(1, 1, n=Edge.WALL, e=Edge.OPEN, s=Edge.WALL, w=Edge.WALL)
    assert g.kind_of(1, 1) == "dead_end"
    # junction
    g.set_walls(1, 1, n=Edge.OPEN, e=Edge.OPEN, s=Edge.WALL, w=Edge.OPEN)
    assert g.kind_of(1, 1) == "junction"
    # corner
    g.set_walls(1, 1, n=Edge.OPEN, e=Edge.OPEN, s=Edge.WALL, w=Edge.WALL)
    assert g.kind_of(1, 1) == "corner"


def test_known_cells_includes_cells_touched_only_by_an_edge():
    g = GridMap()
    g.set_edge(ORIENT_H, 3, 4, Edge.WALL)   # boundary between (3,3) and (3,4)
    known = g.known_cells()
    assert (3, 3) in known and (3, 4) in known
    assert (7, 7) not in known


# --------------------------------------------------------------------------- #
#  Serialisation (the GCS and the mission log both round-trip this)
# --------------------------------------------------------------------------- #
def test_json_round_trip():
    g = _two_cell_room()
    back = GridMap.from_json(g.to_json())
    assert back.width == g.width and back.height == g.height
    assert back.cell_edges(0, 0) == g.cell_edges(0, 0)
    assert back.cell_state(1, 0) is CellState.FREE
    assert back.origin_xy == g.origin_xy


def test_ascii_art_marks_drone_and_survivors():
    g = GridMap(width=3, height=3)
    art = g.ascii_art(drone_cell=(1, 1), survivor_cells=[(0, 2)])
    assert "@" in art
    assert "S" in art


# --------------------------------------------------------------------------- #
#  Comparison used by the scoring model
# --------------------------------------------------------------------------- #
def test_compare_identical_grids_is_perfect():
    g = _two_cell_room()
    exact, partial, total = compare_cells(g, g)
    assert exact == total
    assert partial == 0
    assert total == 2


def test_compare_unknown_edges_earn_no_exact_credit():
    truth = _two_cell_room()
    est = GridMap()
    # Estimate knows the two cells are free but no edges at all.
    est.set_cell_state(0, 0, CellState.FREE)
    est.set_cell_state(1, 0, CellState.FREE)
    exact, partial, total = compare_cells(est, truth)
    assert exact == 0
    assert partial == 2          # right cell state, no edges
    assert total == 2


def test_compare_single_wrong_edge_downgrades_cell():
    truth = _two_cell_room()
    est = GridMap.from_json(truth.to_json())
    est.set_edge(ORIENT_V, 1, 0, Edge.WALL)      # wrongly closed the only opening
    exact, partial, _ = compare_cells(est, truth)
    assert exact == 0
    assert partial == 2


def test_compare_ignores_fully_interior_wall_blocks():
    truth = GridMap(width=3, height=3)
    truth.set_cell_state(0, 0, CellState.FREE)
    truth.set_walls(0, 0, n=Edge.OPEN, e=Edge.WALL, s=Edge.WALL, w=Edge.WALL)
    truth.set_cell_state(1, 0, CellState.FREE)
    truth.set_walls(1, 0, n=Edge.WALL, e=Edge.WALL, s=Edge.WALL, w=Edge.OPEN)
    # everything else is unknown; no wall block is scored
    _, _, total = compare_cells(GridMap(), truth)
    assert total == 2


def test_invalid_grid_parameters_rejected():
    with pytest.raises(ValueError):
        GridMap(width=0)
    with pytest.raises(ValueError):
        GridMap(cell_size=0.0)
