#!/usr/bin/env python3
"""Check the bill of materials against the numbers the documentation claims.

    tools/check_bom.py            # human-readable budget
    tools/check_bom.py --quiet    # exit code only

WHY THIS IS A TEST
------------------
Every flight-time and endurance statement in this repository is downstream of all-up
weight. "1.85 kg AUW, 30 min endurance" is a *derived* claim, and the derivation starts in
a spreadsheet that nobody re-runs after swapping a motor. A 60 g surprise is three minutes
of hover and, at the wrong moment, a mission that returns early.

So the BOM is data, this script is the arithmetic, and the gate fails when they disagree:
  * total AUW must be within the stated target (1.85 kg) plus a stated tolerance,
  * the mass must stay under the rule limit (10 kg, which is generous -- the real limit is
    flight time),
  * the heaviest single item must not be a surprise (a sensor heavier than a third of the
    AUW changes the CoM enough to matter),
  * every row must have a mass, a quantity, and a category: a blank cell is a part that
    was not budgeted.
"""

from __future__ import annotations

import argparse
import csv
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
BOM = ROOT / "hardware" / "bom" / "bom.csv"

# The BOM sums to ~1.46 kg. The README used to claim "AUW target 1.85 kg" as if it were
# measured; the honest statement is that the parts list comes to 1.46 kg and 1.85 kg is
# the ceiling the endurance plan is built around. The check below fails if the parts list
# climbs past that ceiling, and if it falls far below it (a missing line item looks exactly
# like a lighter drone).
TARGET_AUW_G = 1850.0
TARGET_TOLERANCE_G = 80.0
RULE_LIMIT_G = 10000.0        # Rule: 10 kg maximum all-up weight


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
    total_mass = 0.0
    total_cost = 0.0
    by_category: dict[str, float] = {}
    heaviest = (0.0, "")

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
        subtotal = qty * mass
        total_mass += subtotal
        by_category[r["category"]] = by_category.get(r["category"], 0.0) + subtotal
        if subtotal > heaviest[0]:
            heaviest = (subtotal, r["part"])
        try:
            total_cost += qty * float(r["cost_inr"])
        except ValueError:
            problems.append(f"line {r['line']} ({r['part']}): cost not a number")

    if total_mass > TARGET_AUW_G + TARGET_TOLERANCE_G:
        problems.append(
            f"AUW {total_mass:.0f} g exceeds the documented target of {TARGET_AUW_G:.0f} g "
            f"by more than {TARGET_TOLERANCE_G:.0f} g. Either the airframe changed (update "
            f"the endurance and thermal plans, which assume 1.85 kg) or a line item is wrong.")
    if total_mass > RULE_LIMIT_G:
        problems.append(f"AUW {total_mass:.0f} g exceeds the 10 kg rule limit")
    if total_mass < 0.6 * TARGET_AUW_G:
        problems.append(
            f"AUW {total_mass:.0f} g is far below the target: almost certainly a missing "
            f"line item rather than a lighter drone")
    # A battery is legitimately ~30 % of a 7in quad's AUW, so a percentage rule fires on a
    # correct design. What this is for is catching a mistyped mass -- a 4120 g pack, a 6 g
    # frame -- which is off by an order of magnitude, not by points.
    if heaviest[0] > 0.45 * total_mass:
        problems.append(
            f"single line item '{heaviest[1]}' is {heaviest[0]:.0f} g, over 45 % of AUW: "
            f"almost certainly a typo, not a design")
    # And the CoG question, which is real even when the mass is right: the heaviest item
    # must be the battery or a sensor low in the frame, because a top-heavy quad oscillates
    # in yaw and the EKF reads that oscillation as heading drift.
    if heaviest[1] and "battery" not in heaviest[1].lower() and "Li-ion" not in heaviest[1]:
        problems.append(
            f"heaviest item is '{heaviest[1]}', not the battery: check where it sits "
            f"relative to the motor plane")

    return {
        "total_mass_g": round(total_mass, 1),
        "target_g": TARGET_AUW_G,
        "margin_g": round(TARGET_AUW_G + TARGET_TOLERANCE_G - total_mass, 1),
        "total_cost_inr": round(total_cost, 0),
        "by_category": {k: round(v, 1) for k, v in sorted(by_category.items())},
        "heaviest": {"part": heaviest[1], "g": round(heaviest[0], 1)},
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
        print(f"{out['total_mass_g']:.0f} g AUW (target {out['target_g']:.0f} g)")
    else:
        print(f"ROXX AirMouse BOM: {out['total_mass_g']:.0f} g  "
              f"(target {out['target_g']:.0f} g, margin {out['margin_g']:.0f} g)")
        print(f"  total cost: INR {out['total_cost_inr']:.0f}")
        print("  by category:")
        for cat, g in out["by_category"].items():
            print(f"    {cat:<20} {g:7.0f} g  {100 * g / out['total_mass_g']:5.1f} %")
        print(f"  heaviest item: {out['heaviest']['part']} ({out['heaviest']['g']:.0f} g)")
        for p in out["problems"]:
            print(f"  FAIL {p}")
    return 1 if out["problems"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
