"""Publish confirmed survivor tags on a latched topic.

This module exists because of one sentence in the rulebook and one deployment
reality:

> Rule 8.27 / Brief 5 — the GCS must display "tagged locations of detected
> survivors" and "the grid coordinate ... containing each detected survivor".

and

> The judge's GCS will be connected before take-off, but the team's own GCS window
> may be opened at any time during a 30-minute mission.

A *volatile* publisher means a GCS that connects at minute 12 sees no tags at all,
which is zero on a 50-mark criterion that is scored Yes/No.  So this reporter:

1. publishes every tag on ``transient_local`` (latched) QoS, so any late subscriber
   immediately receives the complete set;
2. republishes the full set at 1 Hz regardless, as a second line of defence for any
   consumer that subscribes volatile;
3. keeps the tag list monotonically growing — a tag is never withdrawn.  Retracting a
   survivor because confidence later dipped would take marks away from a run that had
   already earned them.

The reporter publishes ``roxx_interfaces/msg/SurvivorWorldXY``.  When that message is
not built (e.g. a pure-Python test run) it falls back to publishing a JSON string on
``/roxx/survivor/tagged_json`` so the GCS bridge still works.
"""

from __future__ import annotations

import json
from typing import Dict, List, Optional

from roxx_core.grid import GridMap
from roxx_core.survivor import Survivor

__all__ = ["SurvivorMapReporter", "format_tag_json"]


def format_tag_json(survivors: List[Survivor]) -> str:
    """The exact JSON the GCS consumes, also written to the mission log."""
    return json.dumps(
        {
            "count": len(survivors),
            "survivors": [s.to_dict() for s in survivors],
        },
        separators=(",", ":"),
    )


class SurvivorMapReporter:
    """ROS-agnostic reporter core; the node supplies the publishers.

    Keeping the formatting and the "never withdraw" rule here means both the ROS node
    and the offline GCS bridge produce byte-identical output, which makes the
    Phase 4A design-review replay trustworthy.
    """

    def __init__(self, grid: GridMap, *, max_survivors: int = 6) -> None:
        self.grid = grid
        self.max_survivors = max_survivors
        self._published: Dict[int, dict] = {}

    def update(self, survivors: List[Survivor]) -> List[dict]:
        """Fold in the latest confirmed set.  Returns the tags to publish *now*.

        Only newly-tagged survivors are returned, so the caller does not re-publish
        identical messages on the fast path; the 1 Hz republish handles the rest.
        """
        new: List[dict] = []
        for s in survivors:
            if len(self._published) >= self.max_survivors and s.survivor_id not in self._published:
                continue
            ref = s.grid_ref or self.grid.reference(*s.cell(self.grid))
            record = {
                "survivor_id": s.survivor_id,
                "x": round(s.x, 3),
                "y": round(s.y, 3),
                "grid_ref": ref,
                "cell_i": s.cell(self.grid)[0],
                "cell_j": s.cell(self.grid)[1],
                "observations": s.observations,
                "confidence": round(s.confidence, 3),
                "first_seen_s": round(s.first_seen_s, 2),
                "last_seen_s": round(s.last_seen_s, 2),
                "confirmed_in_person": s.observations >= 4,
            }
            prev = self._published.get(s.survivor_id)
            self._published[s.survivor_id] = record
            if prev is None or prev["grid_ref"] != record["grid_ref"]:
                new.append(record)
        return new

    def all_tags(self) -> List[dict]:
        return sorted(self._published.values(), key=lambda r: r["grid_ref"])

    def json(self) -> str:
        return json.dumps(
            {"count": len(self._published), "survivors": self.all_tags()},
            separators=(",", ":"),
        )

    def summary_line(self) -> str:
        tags = self.all_tags()
        if not tags:
            return "no survivors tagged yet"
        return f"{len(tags)}/{self.max_survivors} survivors tagged: " + ", ".join(
            f"{t['grid_ref']}" for t in tags
        )

    def reset(self) -> None:
        self._published.clear()
