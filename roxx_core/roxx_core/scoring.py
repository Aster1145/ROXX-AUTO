"""Phase 4D score + penalty model for NIDAR AirMouse.

This is a *faithful encoding of the rulebook rubric* (Ver 2.1, pages 19-20) so the
team can predict the score before the jury does.  Nothing here is used in flight;
it is used in CI, in the sim, and in the design-review deck to answer "if the map
is 80% right and we tag 5 of 6, what do we get?".

Rubric (verbatim structure)
---------------------------
==============================  =============================================  ======
Criterion                       Method                                          Max
==============================  =============================================  ======
1 Survivor detection + grid tag 40 marks per correctly detected survivor whose     240
                                location is also correctly tagged with the
                                correct grid reference on the 1 m grid. 6 max.
2 2D grid mapping accuracy      per correctly mapped 1 m cell incl. walls,        220
                                openings, corridors, accessible directions
3 GCS / mission planner display Yes/No, all four elements                      50
4 Autonomous exit               Yes/No, no manual intervention                  50
5 Fast completion bonus         Yes/No, mission within half of max time         25
6 Safe mission completion       Yes/No, no crash/unsafe contact/abort           15
==============================  =============================================  ======

Penalties: landing outside zone -10; geofence breach -20/instance; repeat geofence
-20 extra; manual input -50/instance; crash -50/instance.  Capped at -150 except
safety-critical violations.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from .grid import GridMap, compare_cells
from .survivor import Survivor

__all__ = [
    "MAX_SURVIVORS",
    "POINTS_PER_SURVIVOR",
    "GRID_POINTS",
    "GCS_POINTS",
    "EXIT_POINTS",
    "FAST_BONUS_POINTS",
    "SAFE_POINTS",
    "MissionResult",
    "MissionScore",
    "score_mission",
    "score_survivors",
    "score_grid",
]

MAX_SURVIVORS = 6
POINTS_PER_SURVIVOR = 40          # -> 240
GRID_POINTS = 220
GCS_POINTS = 50
EXIT_POINTS = 50
FAST_BONUS_POINTS = 25
SAFE_POINTS = 15
TOTAL_POSSIBLE = 600

PENALTY_LAND_OUTSIDE = 10
PENALTY_GEOFENCE = 20
PENALTY_GEOFENCE_REPEAT = 20
PENALTY_MANUAL_INPUT = 50
PENALTY_CRASH = 50
PENALTY_CAP = 150

MAX_MISSION_TIME_S = 1800.0
FAST_COMPLETION_TIME_S = 900.0


@dataclass
class MissionResult:
    """Everything the jury needs to score one run."""

    # survivors
    detected_survivors: List[Survivor] = field(default_factory=list)
    ground_truth_survivors: List[Tuple[float, float]] = field(default_factory=list)
    # map
    estimated_grid: Optional[GridMap] = None
    truth_grid: Optional[GridMap] = None
    # GCS / behaviour
    gcs_shows_map: bool = False
    gcs_shows_pose: bool = False
    gcs_shows_survivor_tags: bool = False
    gcs_shows_progress: bool = False
    autonomous_exit: bool = False
    crash: bool = False
    unsafe_contact: bool = False
    organiser_intervention: bool = False
    landing_outside_zone: bool = False
    geofence_breaches: int = 0
    manual_inputs: int = 0
    # timing
    mission_time_s: float = MAX_MISSION_TIME_S

    def to_dict(self) -> dict:
        return {
            "detected_survivors": [s.to_dict() for s in self.detected_survivors],
            "ground_truth_survivors": [list(p) for p in self.ground_truth_survivors],
            "gcs": {
                "map": self.gcs_shows_map,
                "pose": self.gcs_shows_pose,
                "survivor_tags": self.gcs_shows_survivor_tags,
                "progress": self.gcs_shows_progress,
            },
            "autonomous_exit": self.autonomous_exit,
            "mission_time_s": self.mission_time_s,
            "events": {
                "crash": self.crash,
                "unsafe_contact": self.unsafe_contact,
                "organiser_intervention": self.organiser_intervention,
                "landing_outside_zone": self.landing_outside_zone,
                "geofence_breaches": self.geofence_breaches,
                "manual_inputs": self.manual_inputs,
            },
        }


@dataclass
class MissionScore:
    survivor_points: float = 0.0
    grid_points: float = 0.0
    gcs_points: float = 0.0
    exit_points: float = 0.0
    fast_bonus: float = 0.0
    safe_points: float = 0.0
    penalty: float = 0.0
    survivor_hits: int = 0
    survivor_misses: int = 0
    false_tags: int = 0
    grid_exact: int = 0
    grid_partial: int = 0
    grid_total: int = 0
    notes: List[str] = field(default_factory=list)
    disqualified: bool = False

    @property
    def total(self) -> float:
        raw = (
            self.survivor_points
            + self.grid_points
            + self.gcs_points
            + self.exit_points
            + self.fast_bonus
            + self.safe_points
            - self.penalty
        )
        return 0.0 if self.disqualified else max(0.0, round(raw, 1))

    def to_dict(self) -> dict:
        return {
            "total": self.total,
            "max_possible": TOTAL_POSSIBLE,
            "breakdown": {
                "survivors": self.survivor_points,
                "grid": self.grid_points,
                "gcs": self.gcs_points,
                "exit": self.exit_points,
                "fast_bonus": self.fast_bonus,
                "safe": self.safe_points,
                "penalty": -self.penalty,
            },
            "survivors": {
                "hits": self.survivor_hits,
                "misses": self.survivor_misses,
                "false_tags": self.false_tags,
            },
            "grid": {
                "exact_cells": self.grid_exact,
                "partial_cells": self.grid_partial,
                "scorable_cells": self.grid_total,
            },
            "disqualified": self.disqualified,
            "notes": self.notes,
        }

    def report(self) -> str:
        d = self.to_dict()
        b = d["breakdown"]
        lines = [
            "=" * 62,
            " NIDAR AirMouse — Phase 4D mission score (predicted)",
            "=" * 62,
            f" 1 Survivor detect + grid tag ... {b['survivors']:6.1f} / 240",
            f"    hits {self.survivor_hits}/{max(1, self.survivor_hits + self.survivor_misses)}"
            f"   false tags {self.false_tags}",
            f" 2 2D grid mapping ............. {b['grid']:6.1f} / 220",
            f"    exact cells {self.grid_exact}  partial {self.grid_partial}"
            f" / {self.grid_total} scorable",
            f" 3 GCS map display ............. {b['gcs']:6.1f} /  50",
            f" 4 Autonomous exit ............. {b['exit']:6.1f} /  50",
            f" 5 Fast completion bonus ....... {b['fast_bonus']:6.1f} /  25",
            f" 6 Safe mission completion ..... {b['safe']:6.1f} /  15",
            f"   penalties ................... {b['penalty']:6.1f}",
            "-" * 62,
            f"   TOTAL ....................... {self.total:6.1f} / 600",
            "=" * 62,
        ]
        if self.notes:
            lines.append(" Notes:")
            lines.extend(f"   - {n}" for n in self.notes)
        return "\n".join(lines)


# --------------------------------------------------------------------------- #
#  Component scorers
# --------------------------------------------------------------------------- #
def score_survivors(
    detected: Sequence[Survivor],
    ground_truth_xy: Sequence[Tuple[float, float]],
    grid: GridMap,
    *,
    match_radius_m: float = 1.0,
) -> Tuple[float, int, int, int, List[str]]:
    """Score survivor detection + grid tagging.

    A survivor earns the full 40 marks only when **both** hold:

    * the drone reported a survivor within ``match_radius_m`` of the true position
      (detection), and
    * the reported **grid reference equals** the grid reference of the true
      position (tagging) — this is the rulebook's wording: "whose location is also
      correctly tagged on the generated 2D map ... with the correct grid reference".

    Returns ``(points, hits, misses, false_tags, notes)``.
    """
    notes: List[str] = []
    used: set = set()
    hits = 0
    best_pairs: List[Tuple[float, int, int]] = []
    for ti, (tx, ty) in enumerate(ground_truth_xy):
        for di, s in enumerate(detected):
            d = ((s.x - tx) ** 2 + (s.y - ty) ** 2) ** 0.5
            if d <= match_radius_m:
                best_pairs.append((d, ti, di))
    best_pairs.sort()
    matched_truth: set = set()
    matched_det: set = set()
    for d, ti, di in best_pairs:
        if ti in matched_truth or di in matched_det:
            continue
        matched_truth.add(ti)
        matched_det.add(di)
        tx, ty = ground_truth_xy[ti]
        truth_ref = grid.reference_of_point(tx, ty)
        det = detected[di]
        det_ref = det.grid_ref or grid.reference_of_point(det.x, det.y)
        if truth_ref is not None and det_ref == truth_ref:
            hits += 1
        else:
            notes.append(
                f"survivor at {truth_ref} detected but tagged {det_ref} "
                f"(off by one cell -> 0 of 40)"
            )
    capped_hits = min(hits, MAX_SURVIVORS)
    if hits > MAX_SURVIVORS:
        notes.append(f"{hits} correct tags but only {MAX_SURVIVORS} are scorable")
    false_tags = max(0, len(detected) - len(matched_det))
    if false_tags:
        notes.append(f"{false_tags} survivor tag(s) with no survivor present")
    misses = max(0, min(len(ground_truth_xy), MAX_SURVIVORS) - capped_hits)
    return capped_hits * POINTS_PER_SURVIVOR, capped_hits, misses, false_tags, notes


def score_grid(
    estimated: Optional[GridMap], truth: GridMap
) -> Tuple[float, int, int, int, List[str]]:
    """Score 1 m grid mapping: 220 marks spread over scorable truth cells."""
    notes: List[str] = []
    if estimated is None:
        return 0.0, 0, 0, 0, ["no map was produced"]
    exact, partial, total = compare_cells(estimated, truth)
    if total == 0:
        return 0.0, 0, 0, 0, ["ground-truth grid has no scorable cells"]
    # Full marks for an exact cell, half marks for a partially correct cell.
    frac = (exact + 0.5 * partial) / total
    pts = GRID_POINTS * frac
    if frac < 0.5:
        notes.append(
            f"grid mapping at {frac*100:.0f}% — check the corridor_map_filter "
            "band and Cartographer submap alignment to the ArUco origin"
        )
    return round(pts, 1), exact, partial, total, notes


def score_mission(result: MissionResult) -> MissionScore:
    """Apply the full Phase 4D rubric + penalty table to one run."""
    ms = MissionScore()
    notes: List[str] = []

    # --- 1. survivors (240) ------------------------------------------------
    if result.truth_grid is not None and result.ground_truth_survivors:
        pts, hits, misses, false_tags, snotes = score_survivors(
            result.detected_survivors,
            result.ground_truth_survivors,
            result.truth_grid,
        )
        ms.survivor_points, ms.survivor_hits = pts, hits
        ms.survivor_misses, ms.false_tags = misses, false_tags
        notes.extend(snotes)
    else:
        notes.append("no ground truth for survivors; survivor score not computed")

    # --- 2. grid mapping (220) --------------------------------------------
    if result.truth_grid is not None:
        pts, exact, partial, total, gnotes = score_grid(
            result.estimated_grid, result.truth_grid
        )
        ms.grid_points, ms.grid_exact, ms.grid_partial, ms.grid_total = (
            pts, exact, partial, total,
        )
        notes.extend(gnotes)

    # --- 3. GCS display (50, all-or-nothing) ------------------------------
    if all(
        (
            result.gcs_shows_map,
            result.gcs_shows_pose,
            result.gcs_shows_survivor_tags,
            result.gcs_shows_progress,
        )
    ):
        ms.gcs_points = GCS_POINTS
    else:
        missing = [
            name
            for name, ok in (
                ("map", result.gcs_shows_map),
                ("pose", result.gcs_shows_pose),
                ("survivor tags", result.gcs_shows_survivor_tags),
                ("mission progress", result.gcs_shows_progress),
            )
            if not ok
        ]
        notes.append(f"GCS missing required element(s): {', '.join(missing)} -> 0 of 50")

    # --- 4. autonomous exit (50) ------------------------------------------
    if result.autonomous_exit:
        ms.exit_points = EXIT_POINTS
    else:
        notes.append("no autonomous exit from the designated exit point -> 0 of 50")

    # --- 5. fast completion bonus (25) ------------------------------------
    if result.mission_time_s <= FAST_COMPLETION_TIME_S:
        ms.fast_bonus = FAST_BONUS_POINTS
    else:
        notes.append(
            f"mission took {result.mission_time_s:.0f}s; bonus needs "
            f"<= {FAST_COMPLETION_TIME_S:.0f}s"
        )

    # --- 6. safe completion (15) ------------------------------------------
    if not (
        result.crash
        or result.unsafe_contact
        or result.organiser_intervention
    ):
        ms.safe_points = SAFE_POINTS
    else:
        notes.append("unsafe event recorded -> 0 of 15 safety marks")

    # --- penalties ---------------------------------------------------------
    pen = 0.0
    if result.landing_outside_zone:
        pen += PENALTY_LAND_OUTSIDE
    if result.geofence_breaches:
        pen += PENALTY_GEOFENCE * result.geofence_breaches
        if result.geofence_breaches > 1:
            pen += PENALTY_GEOFENCE_REPEAT
    pen += PENALTY_MANUAL_INPUT * result.manual_inputs
    if result.crash:
        pen += PENALTY_CRASH
    if pen > PENALTY_CAP:
        notes.append(f"penalties capped at {PENALTY_CAP} (raw {-pen:.0f})")
        pen = PENALTY_CAP
    ms.penalty = pen
    if result.manual_inputs:
        notes.append(
            f"{result.manual_inputs} manual input(s) — every operator action except "
            "START and safety ABORT counts against you"
        )
    if result.mission_time_s > MAX_MISSION_TIME_S:
        ms.disqualified = True
        notes.append("mission exceeded the 30 minute cap")

    ms.notes = notes
    return ms
