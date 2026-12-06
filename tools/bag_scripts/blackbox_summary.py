#!/usr/bin/env python3
"""Turn an append-only blackbox JSONL into something readable 20 minutes after a crash.

    tools/bag_scripts/blackbox_summary.py /var/log/roxx/blackbox.jsonl
    tools/bag_scripts/blackbox_summary.py <file> --last 30 --json

The blackbox is written by `roxx_watchdog_rs` at 50 Hz in the ugly-but-unlosable JSONL
form: one object per line, no header, no footer, appended and never rewritten. That is the
right format for surviving a power cut and the wrong format for a human at 23:40, so this
reads it and prints the parts that answer "why".

WHAT IT PRINTS, AND WHY IN THIS ORDER
-------------------------------------
Symptom order is the wrong order. The cause is almost always earlier: a battery sag reads as
a sensor timeout three seconds later, and a trust flip reads as a controller failure one
second later. So the summary leads with the *transitions* -- the moments something changed
state -- because those are the moments the cause happened.

Everything is defensive about a truncated final line: a blackbox that survived a crash
almost always ends mid-write, and a parser that refuses the file because of its last 40
bytes is a parser that refuses exactly the file you need.
"""

from __future__ import annotations

import argparse
import json
import sys
from typing import Any, Dict, Iterable, List


def load(path: str) -> tuple[List[Dict[str, Any]], int]:
    rows: List[Dict[str, Any]] = []
    bad = 0
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                bad += 1            # almost always the final partial line
    return rows, bad


def _get(row: Dict[str, Any], *names, default=None):
    for n in names:
        if n in row and row[n] is not None:
            return row[n]
    return default


def transitions(rows: Iterable[Dict[str, Any]], keys: Iterable[str]) -> List[str]:
    """Report the first occurrence and every change of each keyed field."""
    last: Dict[str, Any] = {}
    out: List[str] = []
    for row in rows:
        t = _get(row, "t", "time_s", "stamp", default=0.0)
        for k in keys:
            v = _get(row, k)
            if v is None:
                continue
            if k not in last:
                last[k] = v
            elif v != last[k]:
                out.append(f"  t={t:8.2f}  {k}: {last[k]!r} -> {v!r}")
                last[k] = v
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path")
    ap.add_argument("--last", type=float, default=0.0,
                    help="only the final N seconds (0 = whole file)")
    ap.add_argument("--json", action="store_true", help="machine-readable output")
    args = ap.parse_args(argv)

    rows, bad = load(args.path)
    if not rows:
        print(f"{args.path}: no parsable records ({bad} bad lines)", file=sys.stderr)
        return 1

    if args.last > 0:
        t_end = _get(rows[-1], "t", "time_s", "stamp", default=0.0)
        rows = [r for r in rows
                if _get(r, "t", "time_s", "stamp", default=0.0) >= t_end - args.last]

    interesting = ("decision", "watchdog_decision", "battery_pct", "trustworthy",
                   "altitude_m", "phase", "mission_phase", "link_lost", "geofence",
                   "exit_reason")
    trans = transitions(rows, interesting)

    t0 = _get(rows[0], "t", "time_s", "stamp", default=0.0)
    t1 = _get(rows[-1], "t", "time_s", "stamp", default=0.0)

    if args.json:
        print(json.dumps({
            "records": len(rows), "bad_lines": bad,
            "duration_s": round(t1 - t0, 3),
            "first": {k: _get(rows[0], k) for k in interesting},
            "last": {k: _get(rows[-1], k) for k in interesting},
            "transitions": trans,
        }, indent=2))
        return 0

    print(f"blackbox: {args.path}")
    print(f"  {len(rows)} records, {bad} unparsable (a truncated final line is normal)")
    print(f"  span {t0:.2f} .. {t1:.2f} s  ({t1 - t0:.1f} s)")
    print()
    print("first record:")
    for k in interesting:
        v = _get(rows[0], k)
        if v is not None:
            print(f"  {k:<20} {v}")
    print()
    print("last record:")
    for k in interesting:
        v = _get(rows[-1], k)
        if v is not None:
            print(f"  {k:<20} {v}")
    print()
    if trans:
        print(f"{len(trans)} state transitions (read these first; the cause is usually early):")
        for line in trans[:60]:
            print(line)
        if len(trans) > 60:
            print(f"  ... {len(trans) - 60} more")
    else:
        print("no state transitions in this window")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
