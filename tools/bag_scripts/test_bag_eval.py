"""The bag evaluator decides the score, so its arithmetic gets tests.

Two properties matter more than the total: a tag in the *wrong cell* must not count as a
survivor (it is 40 points and, worse, indistinguishable from a false positive), and a run
that ended for the wrong reason must not score the autonomous-exit points.
"""

import importlib.util
import pathlib

import pytest

HERE = pathlib.Path(__file__).resolve().parent


@pytest.fixture(scope="module")
def be():
    spec = importlib.util.spec_from_file_location("bag_eval_under_test",
                                                 HERE / "bag_eval.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture()
def truth(be):
    return dict(be.FIXTURES["ci"])


def tag(ref):
    return {"grid_ref": ref}


def perfect_run(be, truth):
    tags = [tag(r) for r in truth["survivors"]]
    grid = {"cells": "1" * truth["free_cells"]}
    mission = {"phase": "DONE", "exit_reason": "completed", "mission_time_s": 184.0}
    return be.evaluate(truth, tags, grid, mission, gcs_ok=True, sensor_events={})


def test_a_perfect_run_scores_full_marks(be, truth):
    res = perfect_run(be, truth)
    assert res["total"] == res["max"] == 600
    assert res["survivors"]["points"] == 240
    assert res["exit"]["ok"] and res["speed"]["ok"]


def test_a_wrong_cell_is_not_a_survivor(be, truth):
    tags = [tag("A01")] + [tag(r) for r in truth["survivors"] if r != "A07"]
    res = be.evaluate(truth, tags, {"cells": "1" * 41},
                      {"phase": "DONE", "exit_reason": "completed",
                       "mission_time_s": 300.0}, gcs_ok=True, sensor_events={})
    assert "A01" in res["survivors"]["wrong_cell"]
    assert "A07" in res["survivors"]["missed"]
    assert res["survivors"]["points"] == 200
    assert any("wrong cell" in a for a in be.verdict(res))


def test_an_abort_does_not_score_the_exit(be, truth):
    res = be.evaluate(truth, [tag(r) for r in truth["survivors"]],
                      {"cells": "1" * 41},
                      {"phase": "ABORT", "exit_reason": "battery",
                       "mission_time_s": 300.0}, gcs_ok=True, sensor_events={})
    assert res["exit"]["ok"] is False
    assert res["total"] == 600 - 50


def test_a_slow_run_loses_only_the_bonus(be, truth):
    res = be.evaluate(truth, [tag(r) for r in truth["survivors"]], {"cells": "1" * 41},
                      {"phase": "DONE", "exit_reason": "completed",
                       "mission_time_s": 1200.0}, gcs_ok=True, sensor_events={})
    assert res["speed"]["ok"] is False
    assert res["total"] == 600 - 25


def test_a_manual_override_costs_fifty_and_the_safety_points(be, truth):
    res = be.evaluate(truth, [tag(r) for r in truth["survivors"]], {"cells": "1" * 41},
                      {"phase": "DONE", "exit_reason": "completed",
                       "mission_time_s": 300.0}, gcs_ok=True,
                      sensor_events={"manual_override": 1})
    assert res["penalties"] == -50
    assert res["safety"]["points"] == 0
    assert res["total"] == 600 - 50 - 15


def test_no_gcs_evidence_scores_zero_for_it(be, truth):
    res = be.evaluate(truth, [tag(r) for r in truth["survivors"]], {"cells": "1" * 41},
                      {"phase": "DONE", "exit_reason": "completed",
                       "mission_time_s": 300.0}, gcs_ok=False, sensor_events={})
    assert res["gcs"]["points"] == 0
    assert res["total"] == 600 - 50


def test_a_partial_grid_scales_the_mapping_points(be, truth):
    res = be.evaluate(truth, [tag(r) for r in truth["survivors"]], {"cells": "1" * 20},
                      {"phase": "DONE", "exit_reason": "completed",
                       "mission_time_s": 300.0}, gcs_ok=True, sensor_events={})
    assert res["mapping"]["points"] == pytest.approx(220 * 20 / 41, abs=1)


def test_advice_points_at_the_most_expensive_problem_first(be, truth):
    res = be.evaluate(truth, [], None, {}, gcs_ok=False, sensor_events={})
    advice = be.verdict(res)
    assert "missed" in advice[0]
