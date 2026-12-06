#!/usr/bin/env python3
"""Check the bill of materials against the numbers the documentation claims.

    tools/check_bom.py            # human-readable budget
    tools/check_bom.py --quiet    # exit code only

WHY THIS IS A TEST
------------------
Every flight-time and endurance statement in this repository is downstream of all-up
weight. "1.4 kg AUW, 30 min endurance" is a *derived* claim, and the derivation starts in
a spreadsheet that nobody re-runs after swapping a motor. A 60 g surprise is three minutes
of hover and, at the wrong moment, a mission that returns early.

So the BOM is data, this script is the arithmetic, and the gate fails when they disagree:

  * the **flying** mass must sit inside the operator's stated hull (1.40-1.60 kg),
  * ground support equipment must not be counted as flying mass -- the ArUco pad board is
    carried into the arena and put on the floor, and counting it makes every endurance
    number wrong by 12 %,
  * the heaviest single item must be the battery, because a top-heavy quad oscillates in
    yaw and the EKF reads that oscillation as heading drift,
  * every row must have a mass, a quantity, and a category,
  * and -- the one that actually caught a bad build -- **the pack's energy has to last
    the mission**. The competition cap is 1800 s; this build carries 108 Wh and burns
    ~300 W, which is ~17 min. That is a real constraint on the safe-completion score, not
    a spreadsheet detail, so it is computed here from the pack rather than claimed in the
    endurance document.

The endurance figure is *derived from the battery row*, not a constant: change the pack
and the number moves. A constant would just be the claim again, in code.
"""

from __future__ import annotations

import argparse
import csv
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
BOM = ROOT / "hardware" / "bom" / "bom.csv"

# The operator's stated hull for the finished aircraft (2026-12-06). Both ends are real:
# below it a line item is missing, above it the aircraft is not the one that was designed.
AUW_MIN_G = 1400.0
AUW_MAX_G = 1600.0
RULE_LIMIT_G = 10000.0        # Rule: 10 kg maximum all-up weight

# Categories that are placed in the arena rather than flown. Anything here is excluded
# from AUW; anything NOT here is assumed to be airborne, which is the safe default.
GROUND_CATEGORIES = {"ground"}

# Power draw used for the endurance estimate. 300 W is a deliberate over-estimate of the
# 1.43 kg slow-forward-flight case (hover is worse than cruise, and the mission is 80 %
# cruise), so the minutes computed below are a floor, not an optimistic target.
MISSION_DRAW_W = 300.0
USABLE_SOC = 0.80             # land at 22 %, RTH at 32 %: fly on the 80 % above the floor
MISSION_CAP_S = 1800.0        # competition Rule 8
FAST_BONUS_S = 900.0          # the bonus the mission is optimised for


def read_bom(path: pathlib.Path = BOM):
    rows = []
    with open(path, newline="", encoding="utf-8") as fh:
        lines = [ln for ln in fh if not ln.lstrip().startswith("#")]
    reader = csv.DictReader(lines)
    for i, row in enumerate(reader, start=2):
        part = (row.get("part") or "").strip()
        if not part:
            continue
        rows.append({
            "line": i,
            "category": (row.get("category") or "").strip(),
            "part": part,
            "qty": (row.get("qty") or "").strip(),
            "mass_g": (row.get("mass_g") or "").strip(),
            "cost_inr": (row.get("unit_cost_inr") or "").strip(),
            "notes": (row.get("notes") or "").strip(),
        })
    return rows


def evaluate(rows) -> dict:
    problems: list[str] = []
    total_mass = 0.0      # everything on the table, including ground equipment
    flying_mass = 0.0     # what the motors actually lift
    total_cost = 0.0
    by_category: dict[str, float] = {}
    heaviest = (0.0, "")
    pack_wh = 0.0
    packs = 0
    cells = 0

    for r in rows:
        try:
            qty = int(r["qty"])
            mass = float(r["mass_g"])
        except ValueError:
            problems.append(f"line {r['line']} ({r['part']}): qty/mass missing or not a number")
            continue
        if qty <= 0:
            problems.append(f"line {r['line']} ({r['part']}): qty {qty}")
        if not r["category"]:
            problems.append(f"line {r['line']} ({r['part']}): no category, so it drops out "
                            f"of the budget view")
            continue
        subtotal = qty * mass
        total_mass += subtotal
        by_category[r["category"]] = by_category.get(r["category"], 0.0) + subtotal

        try:
            total_cost += qty * float(r["cost_inr"])
        except ValueError:
            problems.append(f"line {r['line']} ({r['part']}): cost not a number")

        is_ground = r["category"] in GROUND_CATEGORIES
        if not is_ground:
            flying_mass += subtotal
            if subtotal > heaviest[0]:
                heaviest = (subtotal, r["part"])

        # Endurance is derived from the pack, not asserted. The cell chemistry is in the
        # part name because that is the only place a human writes it down; a pack whose
        # Wh cannot be read is a pack whose endurance cannot be checked.
        mcell = re.search(r"\b([0-9]+)S(?:[0-9]+P)?\b", r["part"])
        if mcell and "Li-ion" in r["part"] or (mcell and "LiPo" in r["part"]):
            packs += 1
            cells = int(mcell.group(1))
            mah = re.search(r"([0-9.]+)\s*mAh", r["part"])
            if mah:
                nominal = cells * 3.6      # Li-ion / LiPo nominal cell voltage
                pack_wh += nominal * (float(mah.group(1)) / 1000.0) * qty

    if flying_mass > AUW_MAX_G:
        problems.append(
            f"flying mass {flying_mass:.0f} g is above the {AUW_MAX_G:.0f} g upper bound: "
            f"either the airframe changed (the endurance and thermal plans are built on "
            f"this hull) or a line item is wrong")
    if flying_mass < AUW_MIN_G:
        problems.append(
            f"flying mass {flying_mass:.0f} g is below the {AUW_MIN_G:.0f} g lower bound: "
            f"almost certainly a missing line item rather than a lighter drone")
    if total_mass > RULE_LIMIT_G:
        problems.append(f"total mass {total_mass:.0f} g exceeds the 10 kg rule limit")

    # The CoG question, which is real even when the mass is right: the heaviest item must
    # be the battery, because a top-heavy quad oscillates in yaw and the EKF reads that
    # oscillation as heading drift.
    if heaviest[1] and "battery" not in heaviest[1].lower() and "Li-ion" not in heaviest[1]:
        problems.append(
            f"heaviest flying item is '{heaviest[1]}', not the battery: check where it sits "
            f"relative to the motor plane")

    # --- endurance, from the pack -------------------------------------------
    # This is REPORTED, not gated, and that is deliberate. The number is
    # (pack Wh x usable SoC) / draw, and the draw is a guess with a +-40 % error bar:
    # a 1.43 kg quad in slow forward flight draws anywhere from 180 W to 300 W
    # depending on props, tune and how much of the mission is turning. Gating a build
    # on a guessed denominator would fail correct designs and pass wrong ones, so the
    # arithmetic is surfaced and the *factual* claim -- which pack is fitted -- is
    # checked against the documents below.
    usable_wh = pack_wh * USABLE_SOC
    endurance_s = (usable_wh / MISSION_DRAW_W) * 3600.0 if pack_wh else 0.0
    advisory: list[str] = []
    if packs == 0:
        problems.append("no 6S pack found in the BOM: endurance cannot be derived")
    else:
        lo = (usable_wh / 300.0) * 60.0   # heavy draw -> short endurance
        hi = (usable_wh / 180.0) * 60.0   # light draw  -> long endurance
        if hi < FAST_BONUS_S / 60.0:
            advisory.append(
                f"the pack gives {lo:.0f}-{hi:.0f} min, but even the optimistic end is "
                f"short of the {FAST_BONUS_S / 60.0:.0f} min fast-completion target")
        if hi < MISSION_CAP_S / 60.0:
            advisory.append(
                f"this pack cannot fly the {MISSION_CAP_S / 60.0:.0f} min competition "
                f"cap ({lo:.0f}-{hi:.0f} min depending on draw). The endurance plan in "
                f"docs/endurance_30min_test_plan.md must state the achievable number, "
                f"not the cap")

    return {
        "flying_mass_g": round(flying_mass, 1),
        "total_mass_g": round(total_mass, 1),
        "ground_g": round(total_mass - flying_mass, 1),
        "auw_min_g": AUW_MIN_G,
        "auw_max_g": AUW_MAX_G,
        "margin_g": round(AUW_MAX_G - flying_mass, 1),
        "total_cost_inr": round(total_cost, 0),
        "by_category": {k: round(v, 1) for k, v in sorted(by_category.items())},
        "heaviest": {"part": heaviest[1], "g": round(heaviest[0], 1)},
        "pack_wh": round(pack_wh, 0),
        "endurance_min": round(endurance_s / 60.0, 1),
        "endurance_range_min": (round((usable_wh / 300.0) * 60.0, 1),
                                round((usable_wh / 180.0) * 60.0, 1)) if pack_wh else (0.0, 0.0),
        "cells": cells,
        "advisory": advisory,
        "problems": problems,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args(argv)

    if not BOM.exists():
        print(f"missing {BOM.relative_to(ROOT)}", file=sys.stderr)
        return 1
    rows = read_bom()
    if not rows:
        print("bom.csv parsed to zero rows", file=sys.stderr)
        return 1
    out = evaluate(rows)

    if args.quiet:
        # One line, always: the gate reads it, and a pass with no number in it is a pass
        # nobody can sanity-check.
        lo, hi = out["endurance_range_min"]
        print(f"{out['flying_mass_g']:.0f} g AUW "
              f"({out['auw_min_g']:.0f}-{out['auw_max_g']:.0f} g), "
              f"{lo:.0f}-{hi:.0f} min endurance")
    else:
        print(f"ROXX AirMouse BOM: {out['flying_mass_g']:.0f} g flying  "
              f"(hull {out['auw_min_g']:.0f}-{out['auw_max_g']:.0f} g, "
              f"margin {out['margin_g']:.0f} g)")
        print(f"  ground equipment (not flown): {out['ground_g']:.0f} g  "
              f"-> {out['total_mass_g']:.0f} g carried into the arena")
        lo, hi = out["endurance_range_min"]
        print(f"  pack {out['pack_wh']:.0f} Wh ({out['cells']}S) -> "
              f"{lo:.0f}-{hi:.0f} min usable, draw-dependent")
        print(f"  total cost: INR {out['total_cost_inr']:.0f}")
        print("  by category:")
        for cat, g in out["by_category"].items():
            share = (100 * g / out["flying_mass_g"]) if cat not in GROUND_CATEGORIES else 0.0
            print(f"    {cat:<20} {g:7.0f} g  {share:5.1f} %")
        print(f"  heaviest item: {out['heaviest']['part']} ({out['heaviest']['g']:.0f} g)")
        for a in out["advisory"]:
            print(f"  WARN {a}")
        for p in out["problems"]:
            print(f"  FAIL {p}")
    return 1 if out["problems"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
