"""XY spatial NMS over survivor observations, tuned for a 1 m scoring grid.

The scoring rule is brutal and simple: **40 marks per survivor whose position *and*
grid reference are correct, maximum 6 survivors.**  That makes deduplication a
scoring component, not a cosmetic one, and it fails in two opposite directions:

* **Over-merging** two survivors who stand in adjacent 1 m cells.  The NMS radius
  must therefore stay below the ~1.0 m separation that adjacent cells allow.
* **Under-merging** one survivor seen from four vantage points, which produces four
  tags.  Because the list is capped at six, four tags for one person pushes two real
  survivors off the reported list: 80 marks lost, with no visible symptom in the GCS
  ("we found four survivors" looks correct).

The reconciliation used here is that the two errors have different *shapes*:

* Observations of one person cluster tightly (metres apart at most) and share a
  consistent bearing/depth geometry.
* Two different people are separated by a wall or by a door, and their observations
  never appear in the same frame at a distance that would merge.

So the merge rule is a radius test that is (a) generous, (b) **blocked by walls**, and
(c) requires repeated co-observation before two nearby tracks are merged.  That last
condition is what lets two survivors stand 0.9 m apart in the same room and still be
reported as two.

All the heavy lifting is in :class:`roxx_core.survivor.SurvivorRegistry`; this module
adds the ROS-facing wrapper and the wall test.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from roxx_core.grid import GridMap
from roxx_core.survivor import Survivor, SurvivorRegistry

__all__ = ["SurvivorDeduplicator", "MergeReport"]


@dataclass
class MergeReport:
    """What the deduplicator did to the observation set, for the mission log."""

    merged: int = 0
    created: int = 0
    rejected_low_confidence: int = 0
    rejected_wall_blocked: int = 0
    collapsed_by_cell: int = 0

    def to_dict(self) -> dict:
        return self.__dict__.copy()


class SurvivorDeduplicator:
    """Wraps :class:`SurvivorRegistry` with arena-aware merge rules.

    Parameters
    ----------
    merge_radius_m:
        Two observations closer than this are the same person.  0.6 m is ~2 stereo
        standard deviations at 3 m; two real survivors are never this close in a
        2 m x 2 m room without being the same dummy.
    nms_radius_m:
        The hard cap applied when publishing: any two survivors closer than this are
        collapsed.  0.85 m keeps two people in adjacent 1 m cells apart while still
        collapsing the scatter of one person seen from four viewpoints.
    wall_test:
        Optional ``(a_xy, b_xy) -> True if a wall blocks the line``.  When supplied,
        two observations on opposite sides of a wall are never merged, which is what
        makes the generous radius safe.
    """

    def __init__(
        self,
        *,
        merge_radius_m: float = 0.60,
        nms_radius_m: float = 0.85,
        min_observations: int = 2,
        max_survivors: int = 6,
        min_confidence: float = 0.35,
        wall_test: Optional[Callable[[Tuple[float, float], Tuple[float, float]], bool]] = None,
    ) -> None:
        self.registry = SurvivorRegistry(
            merge_radius_m=merge_radius_m,
            nms_radius_m=nms_radius_m,
            min_observations=min_observations,
            max_survivors=max_survivors,
            min_confidence=min_confidence,
        )
        self.wall_test = wall_test
        self.report = MergeReport()

    # ------------------------------------------------------------------ input
    def observe(
        self, x: float, y: float, confidence: float, t_s: float
    ) -> Optional[Survivor]:
        """Add one map-frame observation and return the track it joined."""
        if confidence < self.registry.min_confidence:
            self.report.rejected_low_confidence += 1
            return None

        # Wall-blocked merge guard: never fold an observation into an existing track
        # that is on the other side of a wall.  Without this, a survivor in room A and
        # one in room B, both 1.2 m from the shared wall, merge into one tag -- and
        # then the cap of six silently drops a real survivor.
        if self.wall_test is not None:
            for s in self.registry.all():
                if math.hypot(x - s.x, y - s.y) > self.registry.merge_radius_m:
                    continue
                if self.wall_test((x, y), (s.x, s.y)):
                    self.report.rejected_wall_blocked += 1
                    return None

        before = len(self.registry.all())
        track = self.registry.add(x, y, confidence, t_s)
        if track is not None:
            if len(self.registry.all()) > before:
                self.report.created += 1
            else:
                self.report.merged += 1
        return track

    # ---------------------------------------------------------------- output
    def tagged(self, grid: GridMap) -> List[Survivor]:
        """Confirmed survivors with grid references assigned, one per cell."""
        out = self.registry.tag_on_grid(grid)
        pre = len(self.registry.confirmed())
        self.report.collapsed_by_cell = max(0, pre - len(out))
        return out

    def confirmed(self) -> List[Survivor]:
        return self.registry.confirmed()

    def reset(self) -> None:
        self.registry.reset()
        self.report = MergeReport()
