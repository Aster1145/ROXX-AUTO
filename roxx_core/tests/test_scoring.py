"""Tests for roxx_core.scoring — the Phase 4D rubric, encoded.

These tests are the specification.  If a change to the mission stack alters any of
these numbers, someone has changed what we believe the jury will award, and that
needs to be a conscious decision.
"""

import pytest

from roxx_core.grid import Edge, CellState, GridMap
from roxx_core.scoring import (
    EXIT_POINTS,
    FAST_BONUS_POINTS,
    GCS_POINTS,
    GRID_POINTS,
    MAX_MISSION_TIME_S,
    POINTS_PER_SURVIVOR,
    SAFE_POINTS,
    TOTAL_POSSIBLE,
    MissionResult,
    MissionScore,
    score_grid,
    score_mission,
    score_survivors,
)
from roxx_core.survivor import Survivor


# --------------------------------------------------------------------------- #
#  Fixtures
# --------------------------------------------------------------------------- #
def _grid(value: CellState = CellState.FREE, w: int = 4, h: int = 4) -> GridMap:
    g = GridMap(width=w, height=h, origin_xy=(-0.5, -0.5))
    for i, j in g.cells():
        g.set_cell_state(i, j, value)
        g.set_walls(i, j, n=Edge.WALL, e=Edge.WALL, s=Edge.WALL, w=Edge.WALL)
    return g


def _survivor(sid, x, y, ref=None):
    return Survivor(survivor_id=sid, x=x, y=y, observations=3, confidence=0.9, grid_ref=ref)


# --------------------------------------------------------------------------- #
#  Constants match the rulebook
# --------------------------------------------------------------------------- #
def test_rubric_maxima_match_the_rulebook():
    assert POINTS_PER_SURVIVOR * 6 == 240       # Phase 4D item 1
    assert GRID_POINTS == 220                   # item 2
    assert GCS_POINTS == 50                     # item 3
    assert EXIT_POINTS == 50                    # item 4
    assert FAST_BONUS_POINTS == 25              # item 5
    assert SAFE_POINTS == 15                    # item 6
    assert TOTAL_POSSIBLE == 600
    assert MAX_MISSION_TIME_S == 1800.0         # Rule 8 / Brief 4: 30 minutes


# --------------------------------------------------------------------------- #
#  Survivors: 40 marks each, only when the GRID REFERENCE is right
# --------------------------------------------------------------------------- #
def test_perfect_survivor_score():
    g = _grid()
    truth = [(0.5, 0.5), (1.5, 0.5), (2.5, 0.5)]
    det = [_survivor(1, 0.5, 0.5), _survivor(2, 1.5, 0.5), _survivor(3, 2.5, 0.5)]
    pts, hits, misses, false_tags, notes = score_survivors(det, truth, g)
    assert pts == 120.0 and hits == 3 and misses == 0 and false_tags == 0


def test_detection_without_the_right_cell_earns_nothing():
    """This is the rulebook's wording: detection AND correct grid reference."""
    g = _grid()
    truth = [(0.5, 0.5)]
    det = [_survivor(1, 1.5, 0.5)]      # one cell to the right
    pts, hits, misses, _, notes = score_survivors(det, truth, g)
    assert pts == 0.0
    assert hits == 0 and misses == 1
    assert any("off by one cell" in n for n in notes)


def test_missed_survivor_costs_40():
    g = _grid()
    det = [_survivor(1, 0.5, 0.5)]
    pts, hits, misses, _, _ = score_survivors(det, [(0.5, 0.5), (3.5, 3.5)], g)
    assert pts == 40.0 and misses == 1


def test_false_tags_are_reported_but_not_penalised_by_the_rubric():
    g = _grid()
    det = [_survivor(1, 0.5, 0.5), _survivor(99, 2.5, 2.5)]
    pts, hits, misses, false_tags, notes = score_survivors(det, [(0.5, 0.5)], g)
    assert pts == 40.0
    assert false_tags == 1
    assert any("no survivor present" in n for n in notes)


def test_more_than_six_correct_tags_is_capped():
    g = _grid(w=8, h=8)
    truth = [(float(i), 0.5) for i in range(8)]
    det = [_survivor(i, float(i), 0.5) for i in range(8)]
    pts, hits, _, _, _ = score_survivors(det, truth, g)
    assert pts == 240.0 and hits == 6


def test_greedy_matching_prefers_the_closest_pair():
    g = _grid()
    det = [_survivor(1, 1.05, 0.5), _survivor(2, 1.9, 0.5)]
    truth = [(1.0, 0.5), (2.0, 0.5)]
    pts, hits, _, _, _ = score_survivors(det, truth, g)
    assert hits == 2


# --------------------------------------------------------------------------- #
#  Grid mapping
# --------------------------------------------------------------------------- #
def test_perfect_grid_scores_full_marks():
    g = _grid()
    pts, exact, partial, total, notes = score_grid(g, g)
    assert pts == GRID_POINTS
    assert exact == total and partial == 0


def test_no_map_scores_zero():
    g = _grid()
    pts, exact, partial, total, notes = score_grid(None, g)
    assert pts == 0.0
    assert any("no map" in n for n in notes)


def test_partial_credit_for_half_right_cells():
    truth = _grid()
    est = GridMap(width=4, height=4, origin_xy=(-0.5, -0.5))
    for i, j in est.cells():
        est.set_cell_state(i, j, CellState.FREE)      # right state, no edges
    pts, exact, partial, total, _ = score_grid(est, truth)
    assert exact == 0
    assert partial == total
    assert pts == pytest.approx(GRID_POINTS * 0.5)


def test_empty_map_scores_zero():
    truth = _grid()
    est = GridMap(width=4, height=4, origin_xy=(-0.5, -0.5))
    pts, _, _, _, notes = score_grid(est, truth)
    assert pts == 0.0
    assert any("grid mapping at 0%" in n for n in notes)


# --------------------------------------------------------------------------- #
#  Full mission
# --------------------------------------------------------------------------- #
def _perfect_result(**overrides) -> MissionResult:
    g = _grid()
    # Six survivors is the scoring cap (240 marks), so a "perfect" run needs six.
    spots = [(0.5, 0.5), (1.5, 0.5), (2.5, 0.5), (0.5, 1.5), (1.5, 1.5), (2.5, 1.5)]
    base = dict(
        detected_survivors=[_survivor(k + 1, x, y) for k, (x, y) in enumerate(spots)],
        ground_truth_survivors=spots,
        estimated_grid=g,
        truth_grid=g,
        gcs_shows_map=True,
        gcs_shows_pose=True,
        gcs_shows_survivor_tags=True,
        gcs_shows_progress=True,
        autonomous_exit=True,
        mission_time_s=700.0,
    )
    base.update(overrides)
    return MissionResult(**base)


def test_perfect_mission_scores_600():
    ms = score_mission(_perfect_result())
    assert ms.total == 600.0
    assert ms.survivor_points == 240.0
    assert ms.grid_points == GRID_POINTS
    assert ms.gcs_points == 50.0
    assert ms.exit_points == 50.0
    assert ms.fast_bonus == 25.0
    assert ms.safe_points == 15.0
    assert ms.penalty == 0.0


def test_gcs_is_all_or_nothing():
    for missing in ("gcs_shows_map", "gcs_shows_pose", "gcs_shows_survivor_tags",
                    "gcs_shows_progress"):
        ms = score_mission(_perfect_result(**{missing: False}))
        assert ms.gcs_points == 0.0
        assert ms.total == 550.0


def test_no_autonomous_exit_costs_50():
    ms = score_mission(_perfect_result(autonomous_exit=False))
    assert ms.exit_points == 0.0
    assert ms.total == 550.0


def test_fast_bonus_requires_half_the_max_time():
    ok = score_mission(_perfect_result(mission_time_s=899.0))
    slow = score_mission(_perfect_result(mission_time_s=901.0))
    assert ok.fast_bonus == 25.0
    assert slow.fast_bonus == 0.0


def test_mission_over_30_minutes_is_disqualified():
    ms = score_mission(_perfect_result(mission_time_s=1801.0))
    assert ms.disqualified is True
    assert ms.total == 0.0


# --------------------------------------------------------------------------- #
#  Penalties
# --------------------------------------------------------------------------- #
def test_crash_costs_50_points_and_the_safety_marks():
    ms = score_mission(_perfect_result(crash=True))
    assert ms.safe_points == 0.0
    assert ms.penalty == 50.0
    assert ms.total == 600 - 15 - 50


def test_manual_input_costs_50_each():
    ms = score_mission(_perfect_result(manual_inputs=2))
    assert ms.penalty == 100.0


def test_geofence_breach_and_repeat():
    once = score_mission(_perfect_result(geofence_breaches=1))
    twice = score_mission(_perfect_result(geofence_breaches=2))
    assert once.penalty == 20.0
    assert twice.penalty == 40.0 + 20.0      # 20 each + 20 repeat penalty


def test_landing_outside_zone_costs_10():
    ms = score_mission(_perfect_result(landing_outside_zone=True))
    assert ms.penalty == 10.0


def test_penalties_are_capped_at_150():
    ms = score_mission(
        _perfect_result(manual_inputs=10, geofence_breaches=3, crash=True)
    )
    assert ms.penalty == 150.0
    assert any("capped" in n for n in ms.notes)


def test_total_never_goes_negative():
    ms = score_mission(_perfect_result(estimated_grid=None, crash=True,
                                      manual_inputs=3, geofence_breaches=2))
    assert ms.total >= 0.0


def test_unsafe_contact_costs_the_safety_marks():
    ms = score_mission(_perfect_result(unsafe_contact=True))
    assert ms.safe_points == 0.0


def test_organiser_intervention_costs_the_safety_marks():
    ms = score_mission(_perfect_result(organiser_intervention=True))
    assert ms.safe_points == 0.0


# --------------------------------------------------------------------------- #
#  Reporting
# --------------------------------------------------------------------------- #
def test_report_contains_every_rubric_line():
    text = score_mission(_perfect_result()).report()
    for needle in ("Survivor detect", "2D grid mapping", "GCS map display",
                   "Autonomous exit", "Fast completion", "Safe mission", "TOTAL"):
        assert needle in text


def test_to_dict_is_serialisable_and_complete():
    import json
    d = score_mission(_perfect_result()).to_dict()
    json.dumps(d)          # must not raise
    assert d["max_possible"] == 600
    assert set(d["breakdown"]) == {
        "survivors", "grid", "gcs", "exit", "fast_bonus", "safe", "penalty"
    }
