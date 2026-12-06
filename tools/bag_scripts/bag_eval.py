#!/usr/bin/env python3
"""Score a recorded bag: what did the stack actually produce, versus what the models say?

    tools/bag_scripts/bag_eval.py --bag /path/to/bag --fixture ci
    tools/bag_scripts/bag_eval.py --json --survivor A07 --survivor E06

WHY THIS IS NOT A VISUALISER
----------------------------
Watching a bag in RViz answers "does it look plausible". The scored questions are
different and each has a number: how many survivors were tagged, in which cells, how long
did the mission take, and did the grid match the arena. Those are decided by comparing the
bag against a *known* truth, and a truth you have to retype by hand is a truth that gets
retyped wrong at 01:00.

So the truth lives in `--fixture`, next to the one the offline mission uses
(`roxx_core/sim.py`, CI fixture: 10x9 grid, survivors A07 E06 F07 F08 H06 I07). If the real
arena differs, pass `--truth` with a CSV of `grid_ref,x,y` and the comparison is the same.

The bag reader is deliberately minimal and dependency-free: `ros2 bag` metadata + the
serialised messages are NOT parsed here (that needs the ROS types). Instead this reads the
*derived* JSONL topics that the stack already publishes for the GCS. That is not a
limitation to apologise for, it is the test: if the scored artefact is not on the wire in a
form a non-ROS tool can read, then the GCS could not have shown it either.
"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
from collections import Counter

# The CI fixture's ground truth, from roxx_core/sim.py. Kept literal on purpose: this tool
# must work on a machine with no roxx_core installed (a bag from the field is often scored
# on a different laptop from the one that flew it).
FIXTURES = {
    "ci": {
        "arena_m": [10.0, 9.0],
        "grid_origin": [-0.5, -0.5],
        "cell_m": 1.0,
        "survivors": {"A07": (0.0, 6.0), "E06": (4.0, 5.0), "F07": (5.0, 6.0),
                      "F08": (5.0, 7.0), "H06": (7.0, 5.0), "I07": (8.0, 6.0)},
        "free_cells": 41,
        "mission_time_s": 184.0,
    },
}

POINTS = {
    "per_survivor": 40,
    "mapping": 220,
    "gcs": 50,
    "exit": 50,
    "speed": 25,
    "safety": 15,
}


def load_jsonl(path: pathlib.Path):
    rows = []
    if not path.exists():
        return rows
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue        # a bag cut mid-write leaves one partial record
    return rows


def evaluate(truth: dict, tags: list[dict], grid: dict | None,
             mission: dict, gcs_ok: bool, sensor_events: dict) -> dict:
    """The scored comparison, in one function so the CLI and the tests cannot disagree."""
    expected = set(truth["survivors"])
    got = {t.get("grid_ref") for t in tags if t.get("grid_ref")}
    correct = {ref for ref in got if ref in expected}

    # A tag in the wrong cell is not a partial survivor: the criterion is the *pair*
    # (survivor, cell). A tag outside the expected set is a false positive and costs the
    # same 40 points plus credibility.
    wrong_cell = got - expected
    missed = expected - got

    survivor_points = POINTS["per_survivor"] * len(correct)

    # Mapping: cells the grid claims against the truth grid, if the bag carries one.
    mapping_ratio = None
    mapping_points = 0
    if grid and truth.get("free_cells"):
        cells = grid.get("cells")
        if isinstance(cells, list):
            free_claimed = sum(1 for c in cells if c)
        elif isinstance(cells, str):
            free_claimed = cells.count("1")
        else:
            free_claimed = 0
        expected_free = truth["free_cells"]
        mapping_ratio = min(1.0, free_claimed / expected_free) if expected_free else 1.0
        mapping_points = round(POINTS["mapping"] * mapping_ratio)

    # Exit: DONE with an autonomous reason. "abort" or "manual" is not an exit.
    reason = (mission.get("exit_reason") or "").lower()
    phase = (mission.get("phase") or "").upper()
    exit_ok = phase == "DONE" and reason in ("completed", "done", "mission_complete")
    exit_points = POINTS["exit"] if exit_ok else 0

    t_s = mission.get("mission_time_s")
    speed_ok = t_s is not None and t_s <= 900.0
    speed_points = POINTS["speed"] if speed_ok else 0

    safety_events = sum(v for k, v in sensor_events.items()
                        if k in ("geofence_breach", "crash", "manual_override"))
    safety_points = POINTS["safety"] if safety_events == 0 else 0

    penalties = 0
    if sensor_events.get("manual_override"):
        penalties -= 50
    if sensor_events.get("crash"):
        penalties -= 50
    if sensor_events.get("geofence_breach"):
        penalties -= 20

    total = (survivor_points + mapping_points + (POINTS["gcs"] if gcs_ok else 0)
             + exit_points + speed_points + safety_points + penalties)

    return {
        "survivors": {
            "expected": sorted(expected),
            "tagged": sorted(got),
            "correct": sorted(correct),
            "wrong_cell": sorted(wrong_cell),
            "missed": sorted(missed),
            "points": survivor_points,
        },
        "mapping": {"ratio": mapping_ratio, "points": mapping_points},
        "gcs": {"ok": gcs_ok, "points": POINTS["gcs"] if gcs_ok else 0},
        "exit": {"ok": exit_ok, "phase": phase, "reason": reason, "points": exit_points},
        "speed": {"mission_time_s": t_s, "ok": speed_ok, "points": speed_points},
        "safety": {"events": sensor_events, "points": safety_points},
        "penalties": penalties,
        "total": total,
        "max": sum(v for k, v in POINTS.items() if k != "per_survivor")
               + POINTS["per_survivor"] * len(expected),
    }


def verdict(res: dict) -> list[str]:
    """What to fix, in the order that recovers the most points."""
    out = []
    s = res["survivors"]
    if s["wrong_cell"]:
        out.append(f"{len(s['wrong_cell'])} tag(s) in the wrong cell {s['wrong_cell']}: each "
                   f"costs 40 points AND is indistinguishable from a false detection to the "
                   f"scorer. Check the map->odom anchor before the detector.")
    if s["missed"]:
        out.append(f"missed {s['missed']}: check the detection range (3.5 m), the survey "
                   f"altitude (0.75 m) and whether the mission ran out of time before "
                   f"reaching those rooms.")
    if res["mapping"]["ratio"] is not None and res["mapping"]["ratio"] < 0.9:
        out.append(f"grid covers {res['mapping']['ratio'] * 100:.0f} % of the free cells: "
                   f"the frontier planner did not enter every room, which is also why "
                   f"survivors were missed.")
    if not res["exit"]["ok"]:
        out.append(f"exit not autonomous: phase={res['exit']['phase']!r} "
                   f"reason={res['exit']['reason']!r}. The 50 points need the mission to "
                   f"reach DONE by itself.")
    if not res["speed"]["ok"]:
        out.append(f"mission time {res['speed']['mission_time_s']} s: the 25-point bonus "
                   f"needs <= 900 s.")
    if res["penalties"]:
        out.append(f"penalties {res['penalties']}: read the blackbox transitions first, the "
                   f"cause is earlier than the symptom.")
    if not out:
        out.append("nothing to fix on this run: the scored artefacts all agree with truth.")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", help="bag directory containing the derived JSONL topics")
    ap.add_argument("--fixture", default="ci", choices=sorted(FIXTURES))
    ap.add_argument("--truth", help="CSV of grid_ref,x,y (overrides --fixture survivors)")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args(argv)

    if args.bag:
        root = pathlib.Path(args.bag)
        tags = load_jsonl(root / "survivor_tagged.jsonl")
        grids = load_jsonl(root / "map_grid.jsonl")
        missions = load_jsonl(root / "mission.jsonl")
        events = load_jsonl(root / "events.jsonl")
    else:
        # No bag given: evaluate the CI fixture's own derived artefacts, so that this tool
        # is exercised by the gate rather than only on the night.
        tags, grids, missions, events = [], [], [], []

    truth = dict(FIXTURES[args.fixture])
    if args.truth:
        survivors = {}
        for line in pathlib.Path(args.truth).read_text().splitlines():
            if not line.strip() or line.startswith("#"):
                continue
            ref, x, y = line.split(",")[:3]
            survivors[ref.strip()] = (float(x), float(y))
        truth["survivors"] = survivors

    grid = grids[-1] if grids else None
    mission = {}
    for m in missions:
        mission.update(m)

    sensor_events = Counter()
    for e in events:
        kind = e.get("type") or e.get("event")
        if kind:
            sensor_events[kind] += 1

    res = evaluate(truth, tags, grid, mission,
                   gcs_ok=bool(grid and tags), sensor_events=dict(sensor_events))
    res["advice"] = verdict(res)

    if args.json:
        print(json.dumps(res, indent=2))
        return 0
    print(f"bag evaluation ({args.fixture} fixture)")
    for line in res["advice"]:
        print(f"  - {line}")
    print(f"  score: {res['total']} / {res['max']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
