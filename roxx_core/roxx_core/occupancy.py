"""Occupancy mapping with log-odds ray casting, plus 1 m grid consolidation.

Purpose
-------
The scored artefact is a **1 m reference grid** (``grid.GridMap``), but a drone
senses a continuously-valued 2D occupancy grid (or a Cartographer submap).  This
module bridges the two:

1. :class:`LogOddsMap` — a fine occupancy grid (5 cm default, matching the
   Cartographer submap resolution used by ``roxx_cartographer``) updated by
   inverse sensor model ray casting on each LaserScan.
2. :class:`CellVoter` — accumulates free/wall evidence on each of the four edges of
   every 1 m cell, then commits an edge to OPEN/WALL only when the evidence ratio
   is decisive.  This is what stops a single noisy beam from drawing a phantom wall
   that would cost grid-mapping marks.

Everything is integer-keyed dict / list based so it runs on the Q6A at 10 Hz without
numpy, and is trivially unit-testable.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from .grid import (
    CELL_SIZE,
    Edge,
    GridMap,
    CellState,
    ORIENT_H,
    ORIENT_V,
)

__all__ = [
    "LogOddsMap",
    "CellVoter",
    "bresenham",
    "MISS_LOG_ODDS",
    "HIT_LOG_ODDS",
    "L_CLAMP",
]

MISS_LOG_ODDS = -0.40
HIT_LOG_ODDS = 0.85
L_CLAMP = 3.5          # |log-odds| clamp => occupancy in [0.03, 0.97]
# A single clean beam (one miss = -0.40, one return = +0.85) must already register
# on the fine map, otherwise the frontier extractor lags a full scan behind the
# drone.  The conservative filtering happens in CellVoter, not here.
FREE_THRESHOLD = -0.35
OCC_THRESHOLD = 0.35


def bresenham(x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
    """Integer line walk between two grid cells (inclusive of both ends)."""
    pts: List[Tuple[int, int]] = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        pts.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return pts


@dataclass
class LogOddsMap:
    """Fine-resolution occupancy grid in the ``map`` frame.

    ``resolution`` is metres per cell.  Unlike ``GridMap`` this is *not* the
    scoring grid; it is what the planner and frontier extractor consume.
    """

    resolution: float = 0.05
    origin_xy: Tuple[float, float] = (0.0, 0.0)
    width: int = 400
    height: int = 400
    logodds: Dict[Tuple[int, int], float] = field(default_factory=dict, repr=False)

    # ------------------------------------------------------------ coordinates
    def to_cell(self, x: float, y: float) -> Tuple[int, int]:
        return (
            int(math.floor((x - self.origin_xy[0]) / self.resolution)),
            int(math.floor((y - self.origin_xy[1]) / self.resolution)),
        )

    def to_world(self, cx: int, cy: int) -> Tuple[float, float]:
        return (
            self.origin_xy[0] + (cx + 0.5) * self.resolution,
            self.origin_xy[1] + (cy + 0.5) * self.resolution,
        )

    def in_bounds(self, cx: int, cy: int) -> bool:
        return 0 <= cx < self.width and 0 <= cy < self.height

    # ------------------------------------------------------------- log-odds
    def value(self, cx: int, cy: int) -> float:
        return self.logodds.get((cx, cy), 0.0)

    def probability(self, cx: int, cy: int) -> float:
        v = self.value(cx, cy)
        return 1.0 / (1.0 + math.exp(-v))

    def is_occupied(self, cx: int, cy: int) -> bool:
        return self.value(cx, cy) >= OCC_THRESHOLD

    def is_free(self, cx: int, cy: int) -> bool:
        return self.value(cx, cy) <= FREE_THRESHOLD

    def is_known(self, cx: int, cy: int) -> bool:
        return (cx, cy) in self.logodds

    def _add(self, cx: int, cy: int, delta: float) -> None:
        if not self.in_bounds(cx, cy):
            return
        v = self.logodds.get((cx, cy), 0.0) + delta
        self.logodds[(cx, cy)] = max(-L_CLAMP, min(L_CLAMP, v))

    # ------------------------------------------------------------- sensing
    def integrate_scan(
        self,
        pose_xy: Tuple[float, float],
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        range_max: float = 12.0,
        range_min: float = 0.10,
    ) -> int:
        """Fuse one 2-D LaserScan.  Returns the number of beams integrated.

        Beams outside ``[range_min, range_max]`` are dropped: a 360-degree RPLIDAR A1
        returns ``inf``/``0`` for "no return", and fusing those as free space would
        erase real walls one corridor ahead.
        """
        n = 0
        for k, r in enumerate(ranges):
            if not (range_min < r < range_max):
                continue
            a = angle_min + k * angle_increment
            ex = pose_xy[0] + r * math.cos(a)
            ey = pose_xy[1] + r * math.sin(a)
            x0, y0 = self.to_cell(*pose_xy)
            x1, y1 = self.to_cell(ex, ey)
            line = bresenham(x0, y0, x1, y1)
            for cx, cy in line[:-1]:
                self._add(cx, cy, MISS_LOG_ODDS)
            self._add(x1, y1, HIT_LOG_ODDS)
            n += 1
        return n

    # ------------------------------------------------------------- queries
    def frontier_cells(self, min_cluster: int = 3) -> List[Tuple[int, int]]:
        """Free cells with at least one unknown 4-neighbour (raw frontier)."""
        out: List[Tuple[int, int]] = []
        for (cx, cy), v in self.logodds.items():
            if v > FREE_THRESHOLD:
                continue
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nb = (cx + dx, cy + dy)
                if not self.in_bounds(*nb) or nb not in self.logodds:
                    out.append((cx, cy))
                    break
        if min_cluster > 1:
            return self._filter_small(out, min_cluster)
        return out

    def _filter_small(self, cells: Sequence[Tuple[int, int]], min_size: int):
        remaining = set(cells)
        keep: List[Tuple[int, int]] = []
        while remaining:
            seed = remaining.pop()
            cluster = [seed]
            stack = [seed]
            while stack:
                cx, cy = stack.pop()
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    nb = (cx + dx, cy + dy)
                    if nb in remaining:
                        remaining.remove(nb)
                        cluster.append(nb)
                        stack.append(nb)
            if len(cluster) >= min_size:
                keep.extend(cluster)
        return keep

    def known_count(self) -> int:
        return len(self.logodds)


# --------------------------------------------------------------------------- #
#  1 m cell voting
# --------------------------------------------------------------------------- #
class CellVoter:
    """Decide 1 m grid edges from laser evidence.

    The distinction that decides the 220-point mapping score is **wall vs opening**
    on a 1 m boundary.  Counting "free" and "occupied" samples in a band around the
    edge does not work: along a 1 m corridor the free samples and the wall samples
    both crowd the same boundary, and the vote becomes a coin toss.

    Instead we use the two physically unambiguous events a lidar gives us:

    * **BLOCKED** — a beam *terminated* on this edge (the ray endpoint lies within
      ``band`` of the edge, measured perpendicular).  Nothing behind it was seen.
    * **PASSABLE** — a beam *crossed* this edge and kept going at least
      ``pass_through_m`` past it.  The gap is physically wide enough for the beam,
      so a 220 mm drone with guards fits.

    An edge is then:

    ==========  =====================================================
    WALL        blocked >= min_hits and blocked > passable * ratio
    OPEN        passable >= min_hits and passable > blocked * ratio
    UNKNOWN     anything else (deliberately: never guess a wall)
    ==========  =====================================================

    ``pass_through_m`` defaults to 0.35 m: a beam grazing a door jamb can "pass"
    by a few centimetres, and that must not open an edge that is really a wall.

    This is also a safety property, not just a scoring one: the navigator will only
    plan through an edge this voter has marked OPEN, so a false opening would put
    the drone into a wall.
    """

    def __init__(
        self,
        cell_size: float = CELL_SIZE,
        origin_xy: Tuple[float, float] = (0.0, 0.0),
        width: int = 15,
        height: int = 15,
        band: float = 0.14,
        pass_through_m: float = 0.35,
        min_hits: int = 3,
        decisive_ratio: float = 1.5,
        open_min_hits: int = 6,
        open_decisive_ratio: float = 2.5,
    ) -> None:
        self.cell_size = cell_size
        self.origin_xy = origin_xy
        self.width = width
        self.height = height
        self.band = band
        self.pass_through_m = pass_through_m
        self.min_hits = min_hits
        self.decisive_ratio = decisive_ratio
        # Opening an edge is the dangerous direction (it lets the planner through),
        # so it needs strictly more evidence than closing one.
        self.open_min_hits = open_min_hits
        self.open_decisive_ratio = open_decisive_ratio
        self.blocked: Dict[Tuple[str, int, int], float] = {}
        self.passable: Dict[Tuple[str, int, int], float] = {}
        self.traversed: Dict[Tuple[str, int, int], int] = {}
        self.visited: Dict[Tuple[int, int], int] = {}
        # A ray that crosses a cell boundary within this radius of a cell CORNER
        # is ambiguous: the four cells meeting there may have any combination of
        # open/wall, and diagonal rays leak through the corner.  Such crossings
        # are discarded rather than voted on.
        self.corner_guard = 0.10

    # ------------------------------------------------------------- geometry
    def _nearest_v_edge(self, x: float) -> int:
        return int(round((x - self.origin_xy[0]) / self.cell_size))

    def _nearest_h_edge(self, y: float) -> int:
        return int(round((y - self.origin_xy[1]) / self.cell_size))

    def _edge_of_point(self, x: float, y: float) -> Optional[Tuple[str, int, int]]:
        """Nearest cell boundary to a world point, if within ``band``."""
        s = self.cell_size
        ox, oy = self.origin_xy
        iv = self._nearest_v_edge(x)
        jv = int(math.floor((y - oy) / s))
        ih = int(math.floor((x - ox) / s))
        jh = self._nearest_h_edge(y)
        best = None
        best_d = self.band
        # vertical candidate
        dx = abs(x - (ox + iv * s))
        if 0 <= iv <= self.width and 0 <= jv < self.height and dx <= best_d:
            best, best_d = (ORIENT_V, iv, jv), dx
        dy = abs(y - (oy + jh * s))
        if 0 <= ih < self.width and 0 <= jh <= self.height and dy <= best_d:
            best, best_d = (ORIENT_H, ih, jh), dy
        return best

    def _bump(self, store: Dict, key: Tuple[str, int, int], w: float = 1.0) -> None:
        store[key] = store.get(key, 0.0) + w

    # ---------------------------------------------------------------- input
    def observe_scan(
        self,
        pose_xy: Tuple[float, float],
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        range_max: float = 12.0,
        range_min: float = 0.12,
    ) -> int:
        """Fuse one LaserScan into the 1 m edge evidence.  Returns beams used."""
        used = 0
        ox, oy = self.origin_xy
        s = self.cell_size
        for k, r in enumerate(ranges):
            if not (range_min < r < range_max):
                continue
            used += 1
            a = angle_min + k * angle_increment
            ca, sa = math.cos(a), math.sin(a)
            ex = pose_xy[0] + r * ca
            ey = pose_xy[1] + r * sa

            # 1. the beam terminated here -> this edge is blocked
            key = self._edge_of_point(ex, ey)
            if key is not None:
                self._bump(self.blocked, key)

            # 2. which edges did this beam cross, and did it continue past them?
            #    Only crossings at least pass_through_m before the endpoint count,
            #    so a beam ending on a wall never "opens" that wall.
            if r > self.pass_through_m + 0.2:
                t_cross_max = r - self.pass_through_m
                for key2, t in self._crossings(pose_xy, ca, sa, t_cross_max):
                    self._bump(self.passable, key2)
        return used

    def _crossings(
        self, pose: Tuple[float, float], ca: float, sa: float, t_max: float
    ) -> List[Tuple[Tuple[str, int, int], float]]:
        """All cell-boundary crossings of a ray up to ``t_max``."""
        ox, oy = self.origin_xy
        s = self.cell_size
        out: List[Tuple[Tuple[str, int, int], float]] = []

        # vertical lines x = ox + n*s
        px, py = pose
        if abs(ca) > 1e-9:
            n0 = (px - ox) / s
            step = 1 if ca > 0 else -1
            n = (math.floor(n0) + 1) if ca > 0 else math.ceil(n0 - 1e-9) - 1
            n = int(n)
            while True:
                x_cross = ox + n * s
                t = (x_cross - px) / ca
                if t < 0 or t > t_max:
                    break
                y_cross = py + sa * t
                j = int(math.floor((y_cross - oy) / s))
                if 0 <= n <= self.width and 0 <= j < self.height:
                    # discard near-corner crossings (see corner_guard)
                    dy = (y_cross - oy) - round((y_cross - oy) / s) * s
                    if abs(dy) > self.corner_guard:
                        out.append(((ORIENT_V, n, j), t))
                n += step
                if len(out) > 200:
                    break
        if abs(sa) > 1e-9:
            n0 = (py - oy) / s
            step = 1 if sa > 0 else -1
            m = (math.floor(n0) + 1) if sa > 0 else math.ceil(n0 - 1e-9) - 1
            m = int(m)
            while True:
                y_cross = oy + m * s
                t = (y_cross - py) / sa
                if t < 0 or t > t_max:
                    break
                x_cross = px + ca * t
                i = int(math.floor((x_cross - ox) / s))
                if 0 <= m <= self.height and 0 <= i < self.width:
                    dx = (x_cross - ox) - round((x_cross - ox) / s) * s
                    if abs(dx) > self.corner_guard:
                        out.append(((ORIENT_H, i, m), t))
                m += step
                if len(out) > 400:
                    break
        return out

    def observe_pose(
        self, pose_xy: Tuple[float, float], prev_xy: Optional[Tuple[float, float]] = None
    ) -> None:
        """A cell the drone physically occupies is certainly free space.

        If ``prev_xy`` is supplied and the drone changed cell, the shared boundary
        is recorded as *traversed*.  The drone flew through it, so it is OPEN with
        certainty — lidar evidence cannot override that.
        """
        i = int(math.floor((pose_xy[0] - self.origin_xy[0]) / self.cell_size))
        j = int(math.floor((pose_xy[1] - self.origin_xy[1]) / self.cell_size))
        if 0 <= i < self.width and 0 <= j < self.height:
            self.visited[(i, j)] = self.visited.get((i, j), 0) + 1
        if prev_xy is None:
            return
        pi = int(math.floor((prev_xy[0] - self.origin_xy[0]) / self.cell_size))
        pj = int(math.floor((prev_xy[1] - self.origin_xy[1]) / self.cell_size))
        if (pi, pj) == (i, j):
            return
        key = None
        if abs(pi - i) == 1 and pj == j:
            key = (ORIENT_V, max(pi, i), j)
        elif abs(pj - j) == 1 and pi == i:
            key = (ORIENT_H, i, max(pj, j))
        if key is not None:
            self.traversed[key] = self.traversed.get(key, 0) + 1

    # ------------------------------------------------------------- commit
    def resolve(self) -> Dict[Tuple[str, int, int], Edge]:
        keys = set(self.blocked) | set(self.passable) | set(self.traversed)
        out: Dict[Tuple[str, int, int], Edge] = {}
        for key in keys:
            if self.traversed.get(key, 0) > 0:
                # The airframe physically passed through this boundary.
                out[key] = Edge.OPEN
                continue
            b = self.blocked.get(key, 0.0)
            p = self.passable.get(key, 0.0)
            if b >= self.min_hits and b > p * self.decisive_ratio:
                out[key] = Edge.WALL
            elif p >= self.open_min_hits and p > b * self.open_decisive_ratio:
                out[key] = Edge.OPEN
        return out

    def apply_to(self, grid: GridMap) -> GridMap:
        """Write resolved edges plus visited-cell knowledge into ``grid``."""
        for (orient, i, j), state in self.resolve().items():
            grid.set_edge(orient, i, j, state)
        for i, j in grid.cells():
            edges = list(grid.cell_edges(i, j).values())
            n_open = sum(1 for e in edges if e is Edge.OPEN)
            n_wall = sum(1 for e in edges if e is Edge.WALL)
            visited = self.visited.get((i, j), 0) > 0
            if visited or n_open >= 2:
                grid.set_cell_state(i, j, CellState.FREE)
            elif n_wall == 4:
                grid.set_cell_state(i, j, CellState.WALL)
        return grid

    def stats(self) -> dict:
        return {
            "edges_blocked": len(self.blocked),
            "edges_passable": len(self.passable),
            "edges_traversed": len(self.traversed),
            "cells_visited": len(self.visited),
        }
