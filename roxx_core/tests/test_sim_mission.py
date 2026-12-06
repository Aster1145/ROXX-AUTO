"""End-to-end mission regression tests against the raycasting maze simulator.

This is the gate that matters.  It flies the whole mission through the same
perception / mapping / localisation / scoring code the ROS stack uses, and it
asserts the predicted Phase 4D score.  If a refactor breaks grid mapping, survivor
tagging or timing, CI fails here before it fails on a real drone.
"""

import math

import pytest

from roxx_core.grid import CellState, Edge
from roxx_core.scoring import MissionResult, score_mission
from roxx_core.sim import Arena, LaserSim, build_default_arena, run_mission_sim
from roxx_core.survivor import CameraIntrinsics, world_to_pixel, pixel_to_world


# --------------------------------------------------------------------------- #
#  Arena respects the rulebook geometry (Rule 8.22 / Brief 3)
# --------------------------------------------------------------------------- #
def test_arena_fits_the_15m_envelope():
    a = build_default_arena()
    assert a.grid.width <= 15 and a.grid.height <= 15
    assert a.grid.cell_size == 1.0


def test_arena_has_six_survivors():
    a = build_default_arena()
    assert len(a.survivors) == 6


def test_every_survivor_stands_in_a_free_cell():
    a = build_default_arena()
    for s in a.survivors:
        i, j = a.grid.world_to_cell(s.x, s.y)
        assert a.grid.cell_state(i, j) is CellState.FREE, s.label


def test_launch_area_is_free_and_is_the_aruco_origin():
    a = build_default_arena()
    assert a.start_xy == pytest.approx((0.0, 0.0))
    assert a.grid.cell_state(*a.start_cell) is CellState.FREE


def test_arena_has_one_metre_corridors_and_two_metre_rooms():
    """Rule 8.22 geometry, asserted structurally on the fixture.

    * corridors are 1 m wide: a corridor cell's two flanking neighbours are walls;
    * rooms are 2 m x 2 m: every declared room is a 2x2 block with exactly one door;
    * no 3 x 3 area of mutually connected free cells exists (that would be a hall,
      which this damaged floor plan does not have, and a hall would hide mapping
      bugs in CI).
    """
    a = build_default_arena()
    g = a.grid
    free = set(a.free_cells())

    corridor_cells = [c for c in free if g.kind_of(*c) == "corridor"]
    assert len(corridor_cells) >= 12, "the maze must be corridor-dominated"

    for (i, j) in corridor_cells:
        e = g.cell_edges(i, j)
        open_dirs = {k for k, v in e.items() if v is Edge.OPEN}
        if open_dirs == {"east", "west"}:
            assert e["north"] is Edge.WALL and e["south"] is Edge.WALL, (i, j)
        elif open_dirs == {"north", "south"}:
            assert e["east"] is Edge.WALL and e["west"] is Edge.WALL, (i, j)

    rooms = [
        {(0, 5), (1, 5), (0, 6), (1, 6)},
        {(4, 5), (5, 5), (4, 6), (5, 6)},
        {(7, 5), (8, 5), (7, 6), (8, 6)},
    ]
    for room in rooms:
        assert room <= free
        # exactly one cell of the room has a door to outside the room
        doors = 0
        for cell in room:
            outside = [n for n in g.free_neighbours(*cell) if n not in room]
            doors += 1 if outside else 0
        assert doors == 1, f"room {sorted(room)} should have exactly one door, has {doors}"

    # No 3x3 area of *mutually connected* free cells: a hall.  The rooms are
    # 2x2 and the mid corridor only touches room B's wall (no door), so this
    # must hold.  Measured through open edges, never through cell states alone.
    for (i, j) in free:
        block = {(i + dx, j + dy) for dx in range(3) for dy in range(3)}
        if not block <= free:
            continue
        edges = {
            frozenset((cell, nb))
            for cell in block for nb in g.free_neighbours(*cell)
            if nb in block
        }
        if len(edges) >= 12:      # a fully connected 3x3 needs 12 adjacencies
            pytest.fail(f"3x3 hall of connected cells at {(i, j)}")


def test_all_free_space_is_reachable_from_the_entry():
    a = build_default_arena()
    from collections import deque
    seen = {a.start_cell}
    q = deque([a.start_cell])
    while q:
        for nb in a.grid.free_neighbours(*q.popleft()):
            if nb not in seen:
                seen.add(nb)
                q.append(nb)
    assert seen == set(a.free_cells())


# --------------------------------------------------------------------------- #
#  Raycaster
# --------------------------------------------------------------------------- #
def test_raycast_hits_the_wall_ahead_in_a_corridor():
    a = build_default_arena()
    # From A02's centre, looking north up the spine: corridor to y=7, then the
    # north corridor's far wall at y=7.5 is 6.5 m away.
    origin = a.grid.cell_to_world_center(2, 1)
    d = a.raycast(origin, math.pi / 2)
    assert d == pytest.approx(6.5, abs=0.1)


def test_raycast_stops_at_the_first_wall_east():
    """Looking east from the spine at (2,6) must stop 0.5 m later at the wall."""
    a = build_default_arena()
    origin = a.grid.cell_to_world_center(2, 6)
    d = a.raycast(origin, 0.0)
    assert d == pytest.approx(0.5, abs=0.05)


def test_raycast_does_not_leak_through_a_wall_between_two_free_cells():
    """Two free cells can share a solid wall.  The raycaster must respect edges."""
    a = build_default_arena()
    # mid corridor (4,4) and room B (4,5) are both free but separated by a wall
    origin = a.grid.cell_to_world_center(4, 4)
    d = a.raycast(origin, math.pi / 2)
    assert d < 1.0


def test_line_of_sight_along_an_open_corridor():
    a = build_default_arena()
    assert not a.segment_hits_wall(
        a.grid.cell_to_world_center(2, 1), a.grid.cell_to_world_center(2, 4)
    )


def test_line_of_sight_through_a_doorway():
    a = build_default_arena()
    # spine (2,5) -> room A (1,5): there is a door between them
    assert not a.segment_hits_wall(
        a.grid.cell_to_world_center(2, 5), a.grid.cell_to_world_center(1, 5)
    )


def test_laser_scan_ranges_are_physical():
    a = build_default_arena()
    laser = LaserSim(arena=a)
    ranges, amin, inc = laser.scan(a.start_xy, 0.0)
    assert len(ranges) == laser.n_beams
    for r in ranges:
        assert math.isinf(r) or 0.0 <= r <= laser.max_range_m


# --------------------------------------------------------------------------- #
#  Camera model consistency between sim and node
# --------------------------------------------------------------------------- #
def test_sim_uses_the_same_projection_as_the_node():
    """A point projected by the node must be invertible by the node, exactly."""
    from roxx_core.survivor import CameraPose
    K = CameraIntrinsics(width=640, height=480, fx=440.0, fy=440.0, cx=320.0, cy=240.0)
    cam = CameraPose.from_drone((2.0, 2.0), math.radians(20), altitude_m=0.75)
    uv = world_to_pixel((4.0, 3.0, 0.0), cam, K)
    assert uv is not None
    back = pixel_to_world(*uv, cam, K)
    assert back[0] == pytest.approx(4.0, abs=1e-9)
    assert back[1] == pytest.approx(3.0, abs=1e-9)


# --------------------------------------------------------------------------- #
#  Full mission
# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def mission():
    return run_mission_sim()


def test_mission_completes_inside_the_time_cap(mission):
    # Rule 8 / Brief 4: 30 minutes, and the 25-point bonus needs under 15.
    assert mission["mission_time_s"] < 900.0


def test_mission_produces_a_map(mission):
    assert len(mission["estimated_grid"].known_cells()) > 30


def test_grid_mapping_is_perfect_on_the_ci_arena(mission):
    """The 220-point objective: every scorable cell exact."""
    from roxx_core.grid import compare_cells
    exact, partial, total = compare_cells(
        mission["estimated_grid"], mission["truth_grid"]
    )
    assert total >= 40
    assert exact == total, f"{exact}/{total} exact, {partial} partial"


def test_all_six_survivors_are_tagged_in_the_correct_cell(mission):
    """The 240-point objective."""
    est = mission["estimated_grid"]
    truth_refs = {
        est.reference_of_point(s.x, s.y) for s in mission["arena"].survivors
    }
    got_refs = {s.grid_ref for s in mission["survivors"]}
    assert truth_refs == got_refs, f"truth={truth_refs} got={got_refs}"


def test_no_false_survivor_tags(mission):
    assert len(mission["survivors"]) == 6


def test_predicted_score_is_full_marks(mission):
    res = MissionResult(
        detected_survivors=mission["survivors"],
        ground_truth_survivors=mission["ground_truth_survivors"],
        estimated_grid=mission["estimated_grid"],
        truth_grid=mission["truth_grid"],
        gcs_shows_map=True,
        gcs_shows_pose=True,
        gcs_shows_survivor_tags=True,
        gcs_shows_progress=True,
        autonomous_exit=True,
        mission_time_s=mission["mission_time_s"],
    )
    ms = score_mission(res)
    assert ms.total == 600.0, ms.report()


def test_simulation_is_deterministic():
    a = run_mission_sim(seed=7)
    b = run_mission_sim(seed=7)
    assert a["mission_time_s"] == pytest.approx(b["mission_time_s"])
    assert {(s.grid_ref) for s in a["survivors"]} == {
        s.grid_ref for s in b["survivors"]
    }


def test_simulation_is_robust_to_noise_seeds():
    """Different sensor noise realisations must not lose a survivor."""
    for seed in (1, 11, 23):
        m = run_mission_sim(seed=seed)
        assert len(m["survivors"]) == 6, f"seed {seed} lost a survivor"


def test_simulation_degrades_gracefully_without_detections():
    m = run_mission_sim(include_detections=False)
    assert m["survivors"] == []
    res = MissionResult(
        detected_survivors=[], ground_truth_survivors=m["ground_truth_survivors"],
        estimated_grid=m["estimated_grid"], truth_grid=m["truth_grid"],
        gcs_shows_map=True, gcs_shows_pose=True, gcs_shows_survivor_tags=True,
        gcs_shows_progress=True, autonomous_exit=True,
        mission_time_s=m["mission_time_s"],
    )
    ms = score_mission(res)
    assert ms.survivor_points == 0.0
    assert ms.grid_points == 220.0     # mapping still works
