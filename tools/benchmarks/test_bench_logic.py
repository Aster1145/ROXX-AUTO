"""The bench scripts decide things ("is this pipeline fast enough?"), so those decisions
get tests. Run by tools/run_all_tests.sh; no hardware needed.
"""

import importlib.util
import pathlib

import pytest

HERE = pathlib.Path(__file__).resolve().parent


def load(name, where=None):
    spec = importlib.util.spec_from_file_location(name.replace(".py", "_t"),
                                                 (where or HERE) / name)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def bench():
    return load("myriadx_fps_latency.py")


def uniform(fps, seconds, start=0.0):
    n = int(fps * seconds)
    return [start + i * (1000.0 / fps) for i in range(n)]


def test_a_healthy_pipeline_passes(bench):
    out = bench.summarise(uniform(15, 30), nominal_fps=15, window_m=0.30)
    assert out["fps_effective"] == pytest.approx(15.0, rel=0.01)
    v = bench.verdict(out)
    assert v["ok"], v["why"]
    # 0.30 m window, 66.7 ms period -> 4.5 m/s of headroom against a 0.45 m/s cruise
    assert out["max_safe_speed_mps"] > 0.45


def test_drops_are_reported_as_drops(bench):
    stamps = uniform(15, 30)
    thinned = [s for i, s in enumerate(stamps) if i % 5]
    out = bench.summarise(thinned, nominal_fps=15)
    assert out["drop_fraction"] > 0.15
    assert not bench.verdict(out)["ok"], "a 20 % drop rate must not pass quietly"


def test_a_stall_shows_up_in_the_tail(bench):
    stamps = uniform(15, 30)
    # one 400 ms stall
    stamps = [s + (400 if s > 10_000 else 0) for s in stamps]
    out = bench.summarise(stamps, nominal_fps=15)
    assert out["inter_arrival_ms"]["max"] >= 400
    assert out["inter_arrival_ms"]["p50"] < 100


def test_a_slow_pipeline_fails_the_cruise_speed_test(bench):
    # 4 fps effective: 250 ms period, so 0.30 m / (0.25 + 0.25) = 0.6 m/s ...
    out = bench.summarise(uniform(4, 30), nominal_fps=15, window_m=0.30)
    # ... which is still above cruise, but the drop fraction is what should fail here
    assert out["drop_fraction"] > 0.5
    assert not bench.verdict(out)["ok"]


def test_degenerate_input_does_not_crash(bench):
    assert "error" in bench.summarise([], nominal_fps=15)
    assert "error" in bench.summarise([1000.0, 1000.0, 1000.0], nominal_fps=15)


def test_non_monotonic_timestamps_are_rejected(bench):
    # A replay of a bag with a clock jump: the honest answer is "cannot measure", not a
    # negative period that makes fps look enormous.
    out = bench.summarise([100, 90, 80, 70], nominal_fps=15)
    assert "error" in out


def test_blackbox_summary_parses_a_truncated_record(tmp_path):
    bb = load("blackbox_summary.py", HERE.parent / "bag_scripts")
    p = tmp_path / "b.jsonl"
    p.write_text(
        '{"t":0.0,"decision":"ok","battery_pct":96.0}\n'
        '{"t":1.0,"decision":"rth","battery_pct":31.5}\n'
        '{"t":2.0,"decision":"la')
    rows, bad = bb.load(str(p))
    assert len(rows) == 2
    assert bad == 1
    lines = bb.transitions(rows, ["decision"])
    assert any("rth" in ln for ln in lines)
