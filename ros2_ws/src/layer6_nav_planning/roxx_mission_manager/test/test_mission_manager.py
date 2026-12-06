"""Tests for the mission state machine.

These are the tests that protect the two things a bad phase machine ruins: the
autonomous-exit item (50 pts) and the time limit (mission invalid if exceeded).

Run with:
    cd ros2_ws/src/layer6_nav_planning/roxx_mission_manager
    PYTHONPATH=. python3 -m pytest test/test_mission_manager.py -q
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from roxx_mission_manager.mission_manager import (  # noqa: E402
    ExitReason, MissionManager, MissionParams, Phase,
)

DT = 0.1


def run(mm: MissionManager, seconds: float) -> None:
    """Tick the clock in fixed increments without stepping the machine."""
    for _ in range(int(round(seconds / DT))):
        mm.tick(DT)


def drive_to_explore(mm: MissionManager, altitude=0.75) -> None:
    mm.tick(DT)
    mm.on_anchor()
    mm.step()
    mm.on_altitude(altitude)
    mm.step()


# --------------------------------------------------------------------------- #
#  Preflight / anchoring
# --------------------------------------------------------------------------- #
def test_mission_cannot_start_before_the_origin_is_anchored():
    mm = MissionManager()
    run(mm, 5.0)
    assert mm.step() is None
    assert mm.phase is Phase.PREFLIGHT


def test_anchoring_starts_takeoff():
    mm = MissionManager()
    mm.on_anchor()
    assert mm.step() == "takeoff"
    assert mm.phase is Phase.TAKEOFF


def test_second_anchor_is_ignored():
    """Re-anchoring mid-mission would move every published cell and tag."""
    mm = MissionManager()
    mm.on_anchor()
    mm.step()
    run(mm, 5.0)
    mm.on_anchor()
    assert mm.phase is Phase.TAKEOFF


# --------------------------------------------------------------------------- #
#  Takeoff
# --------------------------------------------------------------------------- #
def test_takeoff_completes_at_survey_altitude():
    mm = MissionManager()
    mm.on_anchor()
    mm.step()
    mm.on_altitude(0.50)
    assert mm.step() is None           # still climbing
    mm.on_altitude(0.72)
    assert mm.step() == "explore"
    assert mm.phase is Phase.EXPLORE


def test_takeoff_timeout_aborts_rather_than_hanging():
    mm = MissionManager(MissionParams(takeoff_timeout_s=5.0))
    mm.on_anchor()
    mm.step()
    run(mm, 6.0)
    mm.on_altitude(0.20)               # stuck at 20 cm
    assert mm.step() == "abort"
    assert mm.phase is Phase.ABORT


def test_takeoff_time_does_not_consume_the_exploration_budget():
    """A slow takeoff must not silently cost arena coverage."""
    mm = MissionManager()
    mm.on_anchor()
    mm.step()
    run(mm, 20.0)                       # a 20 s climb
    mm.on_altitude(0.75)
    mm.step()
    assert mm.phase is Phase.EXPLORE
    assert mm.explore_elapsed_s < 1.0


# --------------------------------------------------------------------------- #
#  Exploration exit conditions — the heart of the time budget
# --------------------------------------------------------------------------- #
def test_unreported_frontiers_do_not_end_the_mission():
    """`frontiers_remaining` defaults to 0; that must mean 'unknown', not 'done'."""
    mm = MissionManager()
    drive_to_explore(mm)
    for _ in range(50):
        mm.tick(DT)
        assert mm.step() == "explore"


def test_no_frontiers_left_completes_the_map():
    mm = MissionManager()
    drive_to_explore(mm)
    mm.on_frontiers(12)
    mm.step()
    assert mm.phase is Phase.EXPLORE
    mm.on_frontiers(0)
    assert mm.step() == "return_home"
    assert mm.s.exit_reason is ExitReason.COMPLETE


def test_all_six_survivors_ends_exploration_with_points_in_the_bag():
    mm = MissionManager()
    drive_to_explore(mm)
    mm.on_frontiers(30)
    mm.on_survivors(6)
    assert mm.step() == "return_home"
    assert mm.s.exit_reason is ExitReason.SURVIVORS_FOUND


def test_five_survivors_does_not_end_exploration():
    mm = MissionManager()
    drive_to_explore(mm)
    mm.on_frontiers(30)
    mm.on_survivors(5)
    assert mm.step() == "explore"


def test_exploration_budget_forces_the_return_with_time_to_spare():
    p = MissionParams(explore_budget_s=100.0, min_explore_s=20.0)
    mm = MissionManager(p)
    drive_to_explore(mm)
    mm.on_frontiers(99)
    run(mm, 79.0)
    assert mm.step() == "explore"
    run(mm, 2.0)
    assert mm.step() == "return_home"
    assert mm.s.exit_reason is ExitReason.TIME_BUDGET
    # The drone must be home well inside the hard limit.
    assert mm.s.t_mission_s < p.mission_max_s


def test_exploration_never_runs_state_past_the_hard_mission_limit():
    """Even with a nonsense budget, the clock cannot be exceeded."""
    p = MissionParams(explore_budget_s=99999.0, min_explore_s=0.0)
    mm = MissionManager(p)
    drive_to_explore(mm)
    mm.on_frontiers(99)
    run(mm, p.mission_max_s)
    mm.step()
    assert mm.phase is not Phase.EXPLORE


def test_exploration_budget_is_banked_and_stops_accruing_after_exit():
    mm = MissionManager()
    drive_to_explore(mm)
    mm.on_frontiers(1)
    run(mm, 100.0)
    mm.on_frontiers(0)
    mm.step()
    banked = mm.explore_elapsed_s
    run(mm, 60.0)                       # the return leg is not exploration
    assert mm.explore_elapsed_s == pytest.approx(banked)


# --------------------------------------------------------------------------- #
#  Return / align / land
# --------------------------------------------------------------------------- #
def test_full_nominal_sequence():
    mm = MissionManager()
    drive_to_explore(mm)
    assert mm.phase is Phase.EXPLORE
    mm.on_frontiers(0)
    assert mm.step() == "return_home"
    assert mm.phase is Phase.RETURN

    run(mm, 45.0)
    mm.on_nav_arrived()
    assert mm.phase is Phase.ALIGN

    run(mm, 4.1)
    assert mm.step() == "land"
    assert mm.phase is Phase.LAND

    mm.on_landed()
    assert mm.step() == "disarm"
    assert mm.phase is Phase.DONE


def test_alignment_waits_for_the_detector_to_settle():
    """Descending on the first detection is how a drone drifts off the pad."""
    mm = MissionManager(MissionParams(align_settle_s=4.0))
    drive_to_explore(mm)
    mm.on_frontiers(0)
    mm.step()
    mm.on_nav_arrived()
    assert mm.phase is Phase.ALIGN
    run(mm, 3.0)
    assert mm.step() == "hold"
    assert mm.phase is Phase.ALIGN


def test_alignment_timeout_still_lands():
    """Being 10 cm off the pad beats timing out over it."""
    mm = MissionManager(MissionParams(align_timeout_s=10.0, align_settle_s=99.0))
    drive_to_explore(mm)
    mm.on_frontiers(0)
    mm.step()
    mm.on_nav_arrived()
    run(mm, 11.0)
    assert mm.step() == "land"
    assert mm.phase is Phase.LAND


def test_land_timeout_assumes_ground_contact():
    mm = MissionManager(MissionParams(land_timeout_s=5.0))
    drive_to_explore(mm)
    mm.on_frontiers(0)
    mm.step()
    mm.on_nav_arrived()
    run(mm, 10.0)
    mm.step()
    assert mm.phase is Phase.LAND
    run(mm, 6.0)
    assert mm.step() == "disarm"
    assert mm.phase is Phase.DONE


def test_blocked_return_leg_lands_in_place_instead_of_circling():
    mm = MissionManager(MissionParams(land_timeout_s=5.0))
    drive_to_explore(mm)
    mm.on_frontiers(0)
    mm.step()
    assert mm.phase is Phase.RETURN
    run(mm, 400.0)
    assert mm.step() == "abort"
    assert mm.phase is Phase.ABORT
    for _ in range(5):
        mm.tick(DT)
        cmd = mm.step()
    assert cmd == "land_in_place"


# --------------------------------------------------------------------------- #
#  Abort
# --------------------------------------------------------------------------- #
def test_abort_from_explore_lands_in_place():
    mm = MissionManager()
    drive_to_explore(mm)
    mm.abort(ExitReason.GEO_FENCE)
    assert mm.phase is Phase.ABORT
    assert mm.step() == "land_in_place"
    assert mm.s.exit_reason is ExitReason.GEO_FENCE


def test_abort_is_idempotent():
    mm = MissionManager()
    drive_to_explore(mm)
    mm.abort(ExitReason.LINK_LOSS)
    mm.abort(ExitReason.LOW_BATTERY)
    assert mm.s.exit_reason is ExitReason.LINK_LOSS


def test_abort_after_done_does_nothing():
    mm = MissionManager()
    drive_to_explore(mm)
    mm.on_frontiers(0)
    mm.step()
    mm.on_nav_arrived()
    run(mm, 5.0)
    mm.step()
    mm.on_landed()
    mm.step()
    assert mm.phase is Phase.DONE
    mm.abort(ExitReason.FAULT)
    assert mm.phase is Phase.DONE


# --------------------------------------------------------------------------- #
#  Reporting
# --------------------------------------------------------------------------- #
def test_report_contains_everything_the_post_mission_debrief_needs():
    mm = MissionManager()
    drive_to_explore(mm)
    mm.on_frontiers(0)
    mm.step()
    r = mm.report()
    for key in ("phase", "exit_reason", "mission_time_s", "explore_time_s",
                "survivors_tagged", "frontiers_remaining", "landed", "events"):
        assert key in r
    assert r["exit_reason"] == "complete"


def test_report_mentions_every_phase_transition():
    mm = MissionManager()
    drive_to_explore(mm)
    mm.on_frontiers(0)
    mm.step()
    mm.on_nav_arrived()
    run(mm, 5.0)
    mm.step()
    mm.on_landed()
    mm.step()
    text = mm.format_report()
    for phase in ("preflight -> takeoff", "takeoff -> explore", "explore -> return",
                  "return -> align", "align -> land", "land -> done"):
        assert phase in text


def test_negative_dt_is_rejected():
    mm = MissionManager()
    with pytest.raises(ValueError):
        mm.tick(-1.0)


def test_mission_completes_inside_the_thirty_minute_limit_under_a_timeout_exit():
    """The worst legal outcome: the clock, not the map, ends the run."""
    mm = MissionManager()
    drive_to_explore(mm)
    mm.on_frontiers(999)
    for _ in range(int(30 * 60 / DT)):
        mm.tick(DT)
        cmd = mm.step()
        if mm.phase is Phase.RETURN:
            run(mm, 40.0)
            mm.on_nav_arrived()
            run(mm, 5.0)
            mm.step()
            mm.on_landed()
            mm.step()
            break
    assert cmd == "return_home"
    assert mm.s.t_mission_s < mm.p.mission_max_s
