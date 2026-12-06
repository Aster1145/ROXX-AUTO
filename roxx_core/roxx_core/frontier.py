"""Frontier extraction, clustering and FUEL-style TSP tour ordering.

Blueprint reference: ``layer4_exploration/roxx_frontier_planner``
(``frontier_extractor.cpp``, ``reactive_selector.cpp``, ``fuel_tsp_tour.cpp``).

The scoring consequence is the **fast-completion bonus** (25 pts for finishing in
under 15 min) and, indirectly, survival of the 30 min cap.  Flight time indoors is
dominated by how many times the drone doubles back, so the tour ordering matters
more than raw speed.

Strategy
--------
1. :func:`extract_frontiers` — cluster raw frontier cells into *frontier
   centroids*, one per room opening rather than one per 5 cm cell.
2. :func:`fuel_tsp_tour` — a nearest-neighbour + 2-opt tour over the frontier
   centroids (FUEL's "TSP over frontiers" idea).  Using an *open* tour from the
   current pose, not a closed loop, because the drone does not need to return
   between frontiers.
3. :func:`reactive_selector` — during corridor flight, ignore frontiers that are
   behind the drone / across a wall, and prefer the one closest to the current
   heading.  This is what stops oscillation at junctions, which is the classic
   indoor-exploration time sink.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from .occupancy import LogOddsMap

__all__ = [
    "Frontier",
    "extract_frontiers",
    "frontier_gain",
    "fuel_tsp_tour",
    "reactive_selector",
    "tour_length",
]

Point = Tuple[float, float]


@dataclass
class Frontier:
    """A cluster of frontier cells with a centroid and an information gain proxy."""

    x: float
    y: float
    size_cells: int
    cells: List[Tuple[int, int]] = field(default_factory=list)

    @property
    def xy(self) -> Point:
        return (self.x, self.y)

    def to_dict(self) -> dict:
        return {
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "size_cells": self.size_cells,
        }


def extract_frontiers(
    fine: LogOddsMap,
    *,
    min_cluster_cells: int = 6,
    max_frontiers: int = 40,
    radius: float = 0.0,
) -> List[Frontier]:
    """Cluster frontier cells into frontier centroids, largest first."""
    cells = fine.frontier_cells(min_cluster=min_cluster_cells)
    if not cells:
        return []
    remaining = set(cells)
    clusters: List[List[Tuple[int, int]]] = []
    while remaining:
        seed = remaining.pop()
        cluster = [seed]
        stack = [seed]
        while stack:
            cx, cy = stack.pop()
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)):
                nb = (cx + dx, cy + dy)
                if nb in remaining:
                    remaining.remove(nb)
                    cluster.append(nb)
                    stack.append(nb)
        clusters.append(cluster)

    out: List[Frontier] = []
    for cluster in clusters:
        xs = [fine.to_world(cx, cy)[0] for cx, cy in cluster]
        ys = [fine.to_world(cx, cy)[1] for cx, cy in cluster]
        out.append(
            Frontier(
                x=sum(xs) / len(xs),
                y=sum(ys) / len(ys),
                size_cells=len(cluster),
                cells=cluster,
            )
        )
    out.sort(key=lambda f: -f.size_cells)
    out = out[:max_frontiers]
    if radius > 0:
        out = _merge_close(out, radius)
    return out


def _merge_close(frontiers: Sequence[Frontier], radius: float) -> List[Frontier]:
    kept: List[Frontier] = []
    for f in frontiers:
        for k in kept:
            if math.hypot(f.x - k.x, f.y - k.y) <= radius:
                k.size_cells += f.size_cells
                k.cells.extend(f.cells)
                break
        else:
            kept.append(Frontier(f.x, f.y, f.size_cells, list(f.cells)))
    return kept


def frontier_gain(f: Frontier, travel_distance_m: float, *, gain_weight: float = 1.0,
                  travel_weight: float = 0.35) -> float:
    """Utility of a frontier: information per metre travelled.

    ``size_cells`` is proportional to the undiscovered boundary length, which is a
    good cheap proxy for how much room is behind it.
    """
    return (gain_weight * f.size_cells) - (travel_weight * travel_distance_m)


# --------------------------------------------------------------------------- #
#  Tour ordering
# --------------------------------------------------------------------------- #
def _dist(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def tour_length(start: Point, tour: Sequence[Point]) -> float:
    total = 0.0
    cur = start
    for p in tour:
        total += _dist(cur, p)
        cur = p
    return total


def fuel_tsp_tour(
    start: Point,
    frontiers: Sequence[Frontier],
    *,
    max_targets: int = 12,
    two_opt_passes: int = 12,
) -> List[Frontier]:
    """Order frontiers as an open nearest-neighbour tour, then 2-opt it.

    Deterministic, O(n^2) per pass, n <= 12 — microseconds on a Pi 5.  Returns
    the ordered frontier list (the exploration node pops from the front).
    """
    if not frontiers:
        return []
    pool = list(frontiers)[:max_targets]
    # Nearest neighbour
    remaining = pool[:]
    tour: List[Frontier] = []
    cur = start
    while remaining:
        nxt = min(remaining, key=lambda f: _dist(cur, f.xy))
        remaining.remove(nxt)
        tour.append(nxt)
        cur = nxt.xy

    # 2-opt improvement (open tour: compare against start-anchored cost)
    improved = True
    passes = 0
    while improved and passes < two_opt_passes:
        improved = False
        passes += 1
        for i in range(len(tour) - 1):
            for k in range(i + 1, len(tour)):
                new = tour[:i] + tour[i : k + 1][::-1] + tour[k + 1 :]
                if tour_length(start, [f.xy for f in new]) + 1e-6 < tour_length(
                    start, [f.xy for f in tour]
                ):
                    tour = new
                    improved = True
    return tour


def reactive_selector(
    pose: Point,
    heading_rad: float,
    frontiers: Sequence[Frontier],
    *,
    max_range_m: float = 6.0,
    heading_weight: float = 0.25,
    size_weight: float = 0.9,
) -> Optional[Frontier]:
    """Pick the next frontier for reactive corridor flight.

    Score = size_weight * log(1 + size) - distance - heading_weight * |angle error|.
    Frontiers farther than ``max_range_m`` are ignored so the drone commits to the
    nearest unexplored opening instead of chasing a big room two corridors away and
    flying into a wall on the way.
    """
    best: Optional[Frontier] = None
    best_score = -math.inf
    for f in frontiers:
        d = _dist(pose, f.xy)
        if d > max_range_m:
            continue
        ang = math.atan2(f.y - pose[1], f.x - pose[0])
        err = abs(_wrap(ang - heading_rad))
        score = (
            size_weight * math.log1p(f.size_cells)
            - d
            - heading_weight * err
        )
        if score > best_score:
            best, best_score = f, score
    return best


def _wrap(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a
