"""1 m x 1 m reference grid for the NIDAR AirMouse arena.

Rule references
---------------
* Rule 8.22 / Brief §3 — arena <= 15 m x 15 m, modular grid, corridors >= 1 m clear,
  rooms 2 m x 2 m.  That is exactly a *1 m lattice*: every 1 m cell is either free
  (corridor / room / junction) or structural (wall block).
* Phase 4D item 2 (220 pts) — "For each grid cell, the team must correctly map the
  presence of walls, openings, corridors or accessible directions adjoining that grid
  cell."  So the scoring unit is a **cell with four adjoining edges**, not pixels.
* Phase 4D item 1 (240 pts) — survivor localisation is scored by *grid reference*, so
  this module also owns the reference <-> world mapping.

Design
------
The grid is a lattice of ``width x height`` cells of ``cell_size`` metres.

Cell ``(i, j)`` spans world ``[origin_x + i*s, origin_x + (i+1)*s]`` x
``[origin_y + j*s, origin_y + (j+1)*s]``.

Edges are stored once, in canonical form, so two adjacent cells cannot disagree:

    ("V", i, j)   vertical edge at x = origin_x + i*s, spanning y in [j, j+1)
    ("H", i, j)   horizontal edge at y = origin_y + j*s, spanning x in [i, i+1)

Cell ``(i, j)`` therefore owns west=("V", i, j), east=("V", i+1, j),
south=("H", i, j), north=("H", i, j+1).

Reference labels
----------------
Columns are letters ``A..O`` (x), rows are two-digit numbers ``01..15`` (y), so cell
(0, 0) is ``A01``.  This is the string the GCS shows and the string a rescue team
reads off the map.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Dict, Iterable, Iterator, List, Optional, Sequence, Set, Tuple

__all__ = [
    "Edge",
    "CellState",
    "GridMap",
    "GRID_SIZE",
    "CELL_SIZE",
    "ORIENT_V",
    "ORIENT_H",
]

GRID_SIZE = 15          # Rule 8.22: arena <= 15 m x 15 m
CELL_SIZE = 1.0         # reference grid resolution (Phase 4D item 1 & 2)

ORIENT_V = "V"
ORIENT_H = "H"

_COL_LETTERS = "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
_MAX_COLS = len(_COL_LETTERS)


class Edge(IntEnum):
    """State of one 1 m cell boundary."""

    UNKNOWN = 0
    OPEN = 1
    WALL = 2

    def __str__(self) -> str:  # pragma: no cover - display helper
        return {0: "?", 1: ".", 2: "#"}[int(self)]


class CellState(IntEnum):
    """Whether the 1 m cell itself is free space or structural."""

    UNKNOWN = 0
    FREE = 1
    WALL = 2


class CellKind(str):
    """Human-facing classification of a free cell."""

    CORRIDOR = "corridor"
    ROOM = "room"
    JUNCTION = "junction"
    DEAD_END = "dead_end"
    UNKNOWN = "unknown"


# --------------------------------------------------------------------------- #
#  Reference labels
# --------------------------------------------------------------------------- #
def make_reference(i: int, j: int) -> str:
    """Return the arena grid reference for cell ``(i, j)``, e.g. ``(2, 6) -> "C07"``."""
    if not (0 <= i < _MAX_COLS):
        raise ValueError(f"column index out of range for reference: {i}")
    if j < 0:
        raise ValueError(f"row index out of range for reference: {j}")
    return f"{_COL_LETTERS[i]}{j + 1:02d}"


def parse_reference(ref: str) -> Tuple[int, int]:
    """Inverse of :func:`make_reference`."""
    ref = ref.strip().upper()
    if len(ref) not in (3, 4) or not ref[0].isalpha() or not ref[1:].isdigit():
        raise ValueError(f"bad grid reference: {ref!r}")
    i = _COL_LETTERS.index(ref[0])
    j = int(ref[1:]) - 1
    return i, j


# --------------------------------------------------------------------------- #
#  Grid
# --------------------------------------------------------------------------- #
@dataclass
class GridMap:
    """A 1 m reference grid of a 15 m x 15 m (or smaller) arena.

    Parameters
    ----------
    width, height:
        Extent in cells.  Defaults to 15 x 15 (the rule maximum).
    cell_size:
        Metres per cell; keep at 1.0 for scoring.
    origin_xy:
        World (map frame, metres) coordinate of the *corner* of cell (0, 0).
        This is how the arena is registered against the ArUco origin at (0, 0, 0):
        the ArUco sits inside the exit room, so the grid origin is normally a
        negative offset.  See ``roxx_gtsam_align`` / ``aruco_origin_anchor``.
    """

    width: int = GRID_SIZE
    height: int = GRID_SIZE
    cell_size: float = CELL_SIZE
    origin_xy: Tuple[float, float] = (0.0, 0.0)
    _edges: Dict[Tuple[str, int, int], Edge] = field(default_factory=dict, repr=False)
    _cells: Dict[Tuple[int, int], CellState] = field(default_factory=dict, repr=False)

    # ------------------------------------------------------------------ basics
    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("grid must be non-empty")
        if self.cell_size <= 0:
            raise ValueError("cell_size must be positive")

    def in_bounds(self, i: int, j: int) -> bool:
        return 0 <= i < self.width and 0 <= j < self.height

    def cells(self) -> Iterator[Tuple[int, int]]:
        for j in range(self.height):
            for i in range(self.width):
                yield i, j

    # ---------------------------------------------------------- coordinates
    def world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        """Floor world (x, y) to a cell index.  May be outside the grid."""
        return (
            int(math.floor((x - self.origin_xy[0]) / self.cell_size)),
            int(math.floor((y - self.origin_xy[1]) / self.cell_size)),
        )

    def cell_to_world_center(self, i: int, j: int) -> Tuple[float, float]:
        return (
            self.origin_xy[0] + (i + 0.5) * self.cell_size,
            self.origin_xy[1] + (j + 0.5) * self.cell_size,
        )

    def cell_to_world_corner(self, i: int, j: int) -> Tuple[float, float]:
        return (
            self.origin_xy[0] + i * self.cell_size,
            self.origin_xy[1] + j * self.cell_size,
        )

    def reference(self, i: int, j: int) -> str:
        return make_reference(i, j)

    def reference_of_point(self, x: float, y: float) -> Optional[str]:
        """Grid reference containing world point, or ``None`` if outside the arena."""
        i, j = self.world_to_cell(x, y)
        if not self.in_bounds(i, j):
            return None
        return make_reference(i, j)

    # ---------------------------------------------------------------- edges
    def edge(self, orient: str, i: int, j: int) -> Edge:
        return self._edges.get((orient, i, j), Edge.UNKNOWN)

    def set_edge(self, orient: str, i: int, j: int, state: Edge) -> None:
        if orient not in (ORIENT_V, ORIENT_H):
            raise ValueError(f"bad orientation {orient!r}")
        self._edges[(orient, i, j)] = Edge(state)

    def set_walls(self, i: int, j: int, *, n=None, e=None, s=None, w=None) -> None:
        """Convenience: set any of the four edges of cell (i, j)."""
        if w is not None:
            self.set_edge(ORIENT_V, i, j, w)
        if e is not None:
            self.set_edge(ORIENT_V, i + 1, j, e)
        if s is not None:
            self.set_edge(ORIENT_H, i, j, s)
        if n is not None:
            self.set_edge(ORIENT_H, i, j + 1, n)

    def cell_edges(self, i: int, j: int) -> Dict[str, Edge]:
        return {
            "west": self.edge(ORIENT_V, i, j),
            "east": self.edge(ORIENT_V, i + 1, j),
            "south": self.edge(ORIENT_H, i, j),
            "north": self.edge(ORIENT_H, i, j + 1),
        }

    def edge_count(self) -> int:
        return len(self._edges)

    # ---------------------------------------------------------------- cells
    def cell_state(self, i: int, j: int) -> CellState:
        return self._cells.get((i, j), CellState.UNKNOWN)

    def set_cell_state(self, i: int, j: int, state: CellState) -> None:
        self._cells[(i, j)] = CellState(state)

    def known_cells(self) -> Set[Tuple[int, int]]:
        """Cells for which we have *any* information (edges or state)."""
        known: Set[Tuple[int, int]] = set(self._cells.keys())
        for (orient, i, j), state in self._edges.items():
            if state is Edge.UNKNOWN:
                continue
            if orient == ORIENT_V:
                # edge at x=i borders cells (i-1, j) and (i, j)
                known.add((i - 1, j))
                known.add((i, j))
            else:
                known.add((i, j - 1))
                known.add((i, j))
        return {c for c in known if self.in_bounds(*c)}

    def is_fully_known(self, i: int, j: int) -> bool:
        """True if the cell's own state and all four edges are known."""
        if self.cell_state(i, j) is CellState.UNKNOWN:
            return False
        return all(e is not Edge.UNKNOWN for e in self.cell_edges(i, j).values())

    def kind_of(self, i: int, j: int) -> str:
        """Classify a free cell for GCS display (corridor vs room vs junction)."""
        if self.cell_state(i, j) is CellState.WALL:
            return "wall"
        if self.cell_state(i, j) is CellState.UNKNOWN:
            return CellKind.UNKNOWN
        open_dirs = [
            name
            for name, e in self.cell_edges(i, j).items()
            if e is Edge.OPEN
        ]
        n_open = len(open_dirs)
        if n_open == 0:
            return CellKind.UNKNOWN
        if n_open == 1:
            return CellKind.DEAD_END
        if n_open == 2:
            opposite = {frozenset(("north", "south")), frozenset(("east", "west"))}
            if frozenset(open_dirs) in opposite:
                return CellKind.CORRIDOR
            return "corner"
        if n_open >= 3:
            return CellKind.JUNCTION
        return CellKind.UNKNOWN

    def free_neighbours(self, i: int, j: int) -> List[Tuple[int, int]]:
        """Neighbouring cells reachable from (i, j) through an OPEN edge."""
        out: List[Tuple[int, int]] = []
        mapping = {
            "west": (ORIENT_V, i, j, -1, 0),
            "east": (ORIENT_V, i + 1, j, 1, 0),
            "south": (ORIENT_H, i, j, 0, -1),
            "north": (ORIENT_H, i, j + 1, 0, 1),
        }
        for name, (orient, ei, ej, di, dj) in mapping.items():
            if self.edge(orient, ei, ej) is not Edge.OPEN:
                continue
            ni, nj = i + di, j + dj
            if self.in_bounds(ni, nj) and self.cell_state(ni, nj) is not CellState.WALL:
                out.append((ni, nj))
        return out

    # ------------------------------------------------------------------ io
    def to_dict(self) -> dict:
        return {
            "width": self.width,
            "height": self.height,
            "cell_size": self.cell_size,
            "origin_xy": list(self.origin_xy),
            "cells": {
                self.reference(i, j): int(state)
                for (i, j), state in sorted(self._cells.items())
            },
            "edges": {
                f"{orient}{i},{j}": int(state)
                for (orient, i, j), state in sorted(self._edges.items())
            },
        }

    @classmethod
    def from_dict(cls, data: dict) -> "GridMap":
        gm = cls(
            width=data.get("width", GRID_SIZE),
            height=data.get("height", GRID_SIZE),
            cell_size=data.get("cell_size", CELL_SIZE),
            origin_xy=tuple(data.get("origin_xy", (0.0, 0.0))),
        )
        for ref, state in data.get("cells", {}).items():
            gm.set_cell_state(*parse_reference(ref), CellState(state))
        for key, state in data.get("edges", {}).items():
            orient, rest = key[0], key[1:]
            i_s, j_s = rest.split(",")
            gm.set_edge(orient, int(i_s), int(j_s), Edge(state))
        return gm

    def to_json(self, **kwargs) -> str:
        return json.dumps(self.to_dict(), **kwargs)

    @classmethod
    def from_json(cls, blob: str) -> "GridMap":
        return cls.from_dict(json.loads(blob))

    # --------------------------------------------------------------- display
    def ascii_art(self, drone_cell: Optional[Tuple[int, int]] = None,
                  survivor_cells: Iterable[Tuple[int, int]] = ()) -> str:
        """Render the grid with box drawing, marking the drone and survivors.

        Unknown edges are drawn as a gap so an incompletely explored map is
        visually obvious — exactly what the GCS should never hide.
        """
        surv = set(survivor_cells)
        lines: List[str] = []
        for j in range(self.height - 1, -1, -1):
            top = []
            for i in range(self.width):
                e = self.edge(ORIENT_H, i, j + 1)
                top.append("+")
                top.append({"?" : "   ", "#": "---", ".": "   "}[str(e)])
            top.append("+")
            lines.append("".join(top))

            mid = []
            for i in range(self.width):
                w = self.edge(ORIENT_V, i, j)
                mid.append({"?" : " ", "#": "|", ".": " "}[str(w)])
                if (i, j) == tuple(drone_cell or ()):  # type: ignore[arg-type]
                    body = " @ "
                elif (i, j) in surv:
                    body = " S "
                elif self.cell_state(i, j) is CellState.WALL:
                    body = "###"
                elif self.cell_state(i, j) is CellState.UNKNOWN:
                    body = " ? "
                else:
                    body = "   "
                mid.append(body)
            last = self.edge(ORIENT_V, self.width, j)
            mid.append({"?" : " ", "#": "|", ".": " "}[str(last)])
            lines.append("".join(mid))
        bottom = []
        for i in range(self.width):
            e = self.edge(ORIENT_H, i, 0)
            bottom.append("+")
            bottom.append({"?" : "   ", "#": "---", ".": "   "}[str(e)])
        bottom.append("+")
        lines.append("".join(bottom))
        return "\n".join(lines)


# --------------------------------------------------------------------------- #
#  Comparison helpers (used by scoring.py)
# --------------------------------------------------------------------------- #
def compare_cells(
    estimate: GridMap, truth: GridMap, *, reward_unknown: bool = False
) -> Tuple[int, int, int]:
    """Compare an estimated grid against ground truth cell by cell.

    Returns ``(exact_cells, partial_cells, total_cells)`` where

    * ``exact_cells`` — cells whose own state *and* all four adjoining edges match;
    * ``partial_cells`` — cells where some but not all of that matches.

    ``total_cells`` counts ground-truth cells that are worth scoring: every cell that
    is either free or a structural boundary of free space.  Fully interior wall blocks
    are excluded because no sensor can be expected to see them and the rulebook asks
    for "walls, openings, corridors or accessible directions **adjoining**" a cell.
    """
    total = exact = partial = 0
    for i, j in truth.cells():
        t_state = truth.cell_state(i, j)
        if t_state is CellState.UNKNOWN:
            continue
        t_edges = truth.cell_edges(i, j)
        # Only score cells that touch free space.
        if t_state is CellState.WALL and all(e is Edge.WALL for e in t_edges.values()):
            continue
        total += 1
        e_state = estimate.cell_state(i, j)
        e_edges = estimate.cell_edges(i, j)

        state_ok = e_state is t_state
        edge_hits = sum(
            1 for name, te in t_edges.items() if e_edges[name] is te
        )
        edge_total = len(t_edges)
        if state_ok and edge_hits == edge_total:
            exact += 1
            partial += 0
        elif state_ok or edge_hits > 0:
            partial += 1
        if reward_unknown and e_state is CellState.UNKNOWN:
            # Unknown cells never earn exact credit; handled above, kept explicit.
            pass
    return exact, partial, total
