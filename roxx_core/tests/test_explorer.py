"""Tests for roxx_core.explorer — the mission state machine.

The state machine is the contract the mission manager enforces.  A bug here does
not just cost points, it can leave the drone airborne with no plan.  Every exit
path is tested, including the ones we hope never to use.
"""

import pytest

from roxx_core.explorer import (
    ExplorationPolicy,
    MissionConfig,
    MissionController,
    MissionState,
)
from roxx_core.grid import CellState, Edge, GridMap
from roxx_core.occupancy import LogOddsMap
from roxx_core.survivor import SurvivorRegistry


def _ctrl(**cfg) -> MissionController:
    return MissionController(config=MissionConfig(**cfg))


def _grid_with(n_free: int = 0) -> GridMap:
    g = GridMap()
    for k in range(n_free):
        g.set_cell_state(k % 15, k // 15, CellState.FREE)
    return g


# --------------------------------------------------------------------------- #
#  Happy path
# --------------------------------------------------------------------------- #
def test_start_moves_to_anchor():
    c = _ctrl()
    assert c.state is MissionState.IDLE
    c.start(0.0)
    assert c.state is MissionState.ANCHOR


def test_anchor_completion_starts_exploration():
    c = _ctrl()
    c.start(0.0)
    c.anchor_complete(3.0)
    assert c.state is MissionState.EXPLORE


def test_cannot_start_twice():
    c = _ctrl()
    c.start(0.0)
    with pytest.raises(RuntimeError):
        c.start(1.0)


def test_anchor_times_out_into_explore_if_the_marker_is_never_seen():
    """Losing the ArUco must not abort the mission — we still fly and map."""
    c = _ctrl()
    c.start(0.0)
    c.tick(t_s=21.0, pose_xy=(0.0, 0.0), battery_pct=99.0,
           survivors=SurvivorRegistry(), grid=GridMap())
    assert c.state is MissionState.EXPLORE


def test_full_happy_path_reaches_done():
    c = _ctrl()
    reg = SurvivorRegistry()
    c.start(0.0)
    c.anchor_complete(2.0)
    c.tick(t_s=3.0, pose_xy=(1.0, 1.0), battery_pct=95.0, survivors=reg, grid=_grid_with(5))
    assert c.state is MissionState.EXPLORE
    # all six survivors found -> go home
    for k in range(6):
        reg.add(float(k), 0.0, 0.9, t_s=1.0)
        reg.add(float(k) + 0.01, 0.0, 0.9, t_s=2.0)
    assert len(reg.confirmed()) == 6
    c.tick(t_s=10.0, pose_xy=(3.0, 3.0), battery_pct=80.0, survivors=reg, grid=_grid_with(5))
    assert c.state is MissionState.RETURN
    assert c.exit_latched is True
    # arrive at the origin
    c.tick(t_s=40.0, pose_xy=(0.2, 0.2), battery_pct=70.0, survivors=reg, grid=_grid_with(5))
    assert c.state is MissionState.LAND
    c.landing_done(50.0)
    assert c.state is MissionState.DONE
    assert c.on_ground() is True


# --------------------------------------------------------------------------- #
#  Every trigger that should send us home
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize(
    "kwargs, expected_reason",
    [
        ({"battery_pct": 31.0}, "battery_return"),
        ({"time_left_s": 200.0}, "time_budget"),
    ],
)
def test_exploration_ends_on_battery_or_time(kwargs, expected_reason):
    c = _ctrl(max_mission_time_s=1800.0, return_reserve_s=240.0)
    reg = SurvivorRegistry()
    c.start(0.0)
    c.anchor_complete(1.0)
    t = 1800.0 - kwargs.get("time_left_s", 1000.0) if "time_left_s" in kwargs else 10.0
    c.tick(t_s=t, pose_xy=(1.0, 1.0),
           battery_pct=kwargs.get("battery_pct", 99.0),
           survivors=reg, grid=_grid_with(5))
    assert c.state is MissionState.RETURN, expected_reason


def test_stagnation_ends_exploration():
    c = _ctrl(stagnation_s=30.0)
    reg = SurvivorRegistry()
    c.start(0.0)
    c.anchor_complete(1.0)
    g = _grid_with(5)
    c.tick(t_s=2.0, pose_xy=(1.0, 1.0), battery_pct=99.0, survivors=reg, grid=g)
    assert c.state is MissionState.EXPLORE
    c.tick(t_s=100.0, pose_xy=(1.0, 1.0), battery_pct=99.0, survivors=reg, grid=g)
    assert c.state is MissionState.RETURN


# --------------------------------------------------------------------------- #
#  Safety overrides — these outrank everything else
# --------------------------------------------------------------------------- #
def test_low_battery_aborts_immediately():
    c = _ctrl()
    c.start(0.0)
    c.anchor_complete(1.0)
    c.tick(t_s=5.0, pose_xy=(1.0, 1.0), battery_pct=20.0,
           survivors=SurvivorRegistry(), grid=GridMap())
    assert c.state is MissionState.ABORT
    assert c.abort_reason == "low_battery"


def test_comms_loss_aborts():
    c = _ctrl()
    c.start(0.0)
    c.anchor_complete(1.0)
    c.tick(t_s=5.0, pose_xy=(1.0, 1.0), battery_pct=90.0,
           survivors=SurvivorRegistry(), grid=GridMap(), link_ok=False)
    assert c.state is MissionState.ABORT
    assert c.abort_reason == "comms_loss"


def test_geofence_breach_aborts():
    c = _ctrl(geofence_radius_m=11.0)
    c.start(0.0)
    c.anchor_complete(1.0)
    c.tick(t_s=5.0, pose_xy=(12.0, 0.0), battery_pct=90.0,
           survivors=SurvivorRegistry(), grid=GridMap())
    assert c.state is MissionState.ABORT
    assert c.abort_reason == "geofence_breach"


def test_operator_abort_is_always_possible():
    for state_setup in ("idle", "explore", "return"):
        c = _ctrl()
        reg = SurvivorRegistry()
        if state_setup != "idle":
            c.start(0.0)
            c.anchor_complete(1.0)
            if state_setup == "return":
                c.abort("x", 2.0)   # no-op prep
                c._transition(MissionState.RETURN)
        c.abort("estop", t_s=9.0)
        assert c.state is MissionState.ABORT
        assert c.abort_reason == "estop"


def test_abort_is_sticky():
    c = _ctrl()
    c.start(0.0)
    c.abort("estop", 5.0)
    c.tick(t_s=6.0, pose_xy=(0.0, 0.0), battery_pct=100.0,
           survivors=SurvivorRegistry(), grid=GridMap())
    assert c.state is MissionState.ABORT


def test_terminal_states_do_not_tick_further():
    c = _ctrl()
    c.start(0.0)
    c.abort("estop", 1.0)
    n = len(c.history)
    c.tick(t_s=2.0, pose_xy=(0.0, 0.0), battery_pct=100.0,
           survivors=SurvivorRegistry(), grid=GridMap())
    assert len(c.history) == n


# --------------------------------------------------------------------------- #
#  Accounting
# --------------------------------------------------------------------------- #
def test_elapsed_and_time_left():
    c = _ctrl(max_mission_time_s=1800.0)
    c.start(100.0)
    c.tick(t_s=400.0, pose_xy=(0, 0), battery_pct=99.0,
           survivors=SurvivorRegistry(), grid=GridMap())
    assert c.elapsed_s == 300.0
    assert c.time_left_s == 1500.0


def test_summary_is_json_ready():
    import json
    c = _ctrl()
    c.start(0.0)
    c.anchor_complete(2.0)
    s = c.summary()
    json.dumps(s)
    assert s["state"] == "EXPLORE"
    assert [h["state"] for h in s["transitions"]] == ["ANCHOR", "EXPLORE"]


# --------------------------------------------------------------------------- #
#  Exploration policy
# --------------------------------------------------------------------------- #
def test_policy_returns_none_without_frontiers():
    p = ExplorationPolicy(LogOddsMap(resolution=0.05, width=40, height=40))
    assert p.next_goal((0.0, 0.0), 0.0, t_s=0.0) is None


def test_policy_greedy_mode_picks_a_frontier():
    import math
    m = LogOddsMap(resolution=0.05, origin_xy=(0.0, 0.0), width=300, height=300)
    ranges = [6.0 if abs(a) < 0.3 else 0.4 for a in
              [2 * math.pi * k / 72 for k in range(72)]]
    m.integrate_scan((0.5, 0.5), ranges, angle_min=0.0, angle_increment=2 * math.pi / 72)
    p = ExplorationPolicy(m)
    goal = p.next_goal((0.5, 0.5), 0.0, t_s=0.0, greedy=True)
    assert goal is not None


def test_policy_tour_mode_is_stable_between_replans():
    import math
    m = LogOddsMap(resolution=0.05, origin_xy=(0.0, 0.0), width=300, height=300)
    ranges = [6.0 if abs(a) < 0.3 else 0.4 for a in
              [2 * math.pi * k / 72 for k in range(72)]]
    m.integrate_scan((0.5, 0.5), ranges, angle_min=0.0, angle_increment=2 * math.pi / 72)
    p = ExplorationPolicy(m, replan_s=100.0, corridor_mode_range_m=0.1)
    a = p.next_goal((0.5, 0.5), 0.0, t_s=0.0)
    b = p.next_goal((0.5, 0.5), 0.0, t_s=1.0)
    assert (a.x, a.y) == (b.x, b.y)
