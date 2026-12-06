"""Raycasting maze simulator — the offline regression harness.

This is the pure-python twin of ``simulation/worlds/corridor_1m_maze.sdf``.  It
exists so that the scoring pipeline (grid mapping + survivor tagging + rubric) can
be validated on every commit without a GPU, a GPU-less Gazebo, or a drone.

It is *not* a flight dynamics model.  It models the three things that decide the
score:

1. what a 360-degree 2-D lidar sees inside a 1 m corridor;
2. where survivors stand and whether the camera can see them from the flight path;
3. how long the path takes, which decides fast-completion and the 30 min cap.

Arena layout follows Rule 8.22 exactly: 15 m x 15 m envelope, 1 m corridors,
2 m x 2 m rooms, single entry/exit at the ArUco origin.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from .grid import CELL_SIZE, CellState, Edge, GridMap, ORIENT_H, ORIENT_V
from .occupancy import CellVoter, LogOddsMap
from .survivor import SurvivorRegistry, CameraIntrinsics

__all__ = [
    "Arena",
    "SurvivorPlacement",
    "LaserSim",
    "build_default_arena",
    "run_mission_sim",
]


# --------------------------------------------------------------------------- #
#  Arena
# --------------------------------------------------------------------------- #
@dataclass
class SurvivorPlacement:
    x: float
    y: float
    label: str = "survivor"


@dataclass
class Arena:
    """Rectangular 1 m-cell maze with explicit walls, openings and survivors."""

    grid: GridMap
    survivors: List[SurvivorPlacement] = field(default_factory=list)
    start_xy: Tuple[float, float] = (0.5, 0.5)
    start_cell: Tuple[int, int] = (0, 0)

    # ---------------------------------------------------------------- geometry
    def is_free_world(self, x: float, y: float) -> bool:
        """True if the point is inside a free (flyable) cell."""
        i, j = self.grid.world_to_cell(x, y)
        if not self.grid.in_bounds(i, j):
            return False
        return self.grid.cell_state(i, j) is not CellState.WALL

    def raycast(
        self,
        origin: Tuple[float, float],
        angle: float,
        max_range: float = 12.0,
    ) -> float:
        """Distance to the first wall along ``angle``, honouring cell **edges**.

        A digital-differential-analyser walk over the cell lattice.  Crucially this
        consults the *edge* state, not just the destination cell: two free cells
        can share a solid wall (a corridor running alongside a room), and a naive
        "is this point free?" marcher would leak a beam straight through it.  The
        competitor's lidar does not leak, so neither may the simulator.
        """
        g = self.grid
        s = g.cell_size
        ox, oy = g.origin_xy
        ca, sa = math.cos(angle), math.sin(angle)
        px, py = origin

        i = int(math.floor((px - ox) / s))
        j = int(math.floor((py - oy) / s))
        if not g.in_bounds(i, j) or g.cell_state(i, j) is CellState.WALL:
            return 0.0

        # DDA setup
        step_i = 1 if ca > 0 else -1
        step_j = 1 if sa > 0 else -1
        if abs(ca) > 1e-12:
            next_x = ox + (i + (1 if ca > 0 else 0)) * s
            t_max_x = (next_x - px) / ca
            t_delta_x = abs(s / ca)
        else:
            t_max_x = float("inf")
            t_delta_x = float("inf")
        if abs(sa) > 1e-12:
            next_y = oy + (j + (1 if sa > 0 else 0)) * s
            t_max_y = (next_y - py) / sa
            t_delta_y = abs(s / sa)
        else:
            t_max_y = float("inf")
            t_delta_y = float("inf")

        t = 0.0
        guard = 0
        while t < max_range and guard < 4096:
            guard += 1
            if t_max_x < t_max_y:
                t = t_max_x
                ni, nj = i + step_i, j
                key = (ORIENT_V, ni if step_i > 0 else i, j)
                t_max_x += t_delta_x
                if step_i > 0:
                    i += 1
                else:
                    i -= 1
            else:
                t = t_max_y
                ni, nj = i, j + step_j
                key = (ORIENT_H, i, nj if step_j > 0 else j)
                t_max_y += t_delta_y
                if step_j > 0:
                    j += 1
                else:
                    j -= 1
            if t >= max_range:
                break
            if not g.in_bounds(ni, nj):
                return min(t, max_range)
            if g.edge(*key) is not Edge.OPEN:
                return t
            if g.cell_state(ni, nj) is CellState.WALL:
                return t
        return max_range if t >= max_range else max_range

    def segment_hits_wall(self, a: Tuple[float, float], b: Tuple[float, float]) -> bool:
        """True if the wall blocks line of sight from ``a`` to ``b``."""
        dx = b[0] - a[0]
        dy = b[1] - a[1]
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            return False
        hit = self.raycast(a, math.atan2(dy, dx), max_range=dist + 1.0)
        return hit < dist - 1e-3

    def cell_center(self, i: int, j: int) -> Tuple[float, float]:
        return self.grid.cell_to_world_center(i, j)

    def free_cells(self) -> List[Tuple[int, int]]:
        return [
            (i, j) for i, j in self.grid.cells()
            if self.grid.cell_state(i, j) is CellState.FREE
        ]


# --------------------------------------------------------------------------- #
#  Arena builders
# --------------------------------------------------------------------------- #
def _open_cell(g: GridMap, i: int, j: int, *, n=False, e=False, s=False, w=False) -> None:
    g.set_cell_state(i, j, CellState.FREE)
    g.set_walls(
        i, j,
        n=Edge.OPEN if n else Edge.WALL,
        e=Edge.OPEN if e else Edge.WALL,
        s=Edge.OPEN if s else Edge.WALL,
        w=Edge.OPEN if w else Edge.WALL,
    )


def _link(g: GridMap, i1: int, j1: int, i2: int, j2: int) -> None:
    """Open the shared edge between two cells."""
    if i2 == i1 + 1:
        g.set_edge(ORIENT_V, i1 + 1, j1, Edge.OPEN)
    elif i2 == i1 - 1:
        g.set_edge(ORIENT_V, i1, j1, Edge.OPEN)
    elif j2 == j1 + 1:
        g.set_edge(ORIENT_H, i1, j1 + 1, Edge.OPEN)
    elif j2 == j1 - 1:
        g.set_edge(ORIENT_H, i1, j1, Edge.OPEN)
    else:
        raise ValueError("cells are not adjacent")


def _mark_wall_blocks(g: GridMap, free: Iterable[Tuple[int, int]]) -> None:
    """Every non-free cell inside the envelope becomes a WALL block."""
    free = set(free)
    for i, j in g.cells():
        if (i, j) in free:
            continue
        g.set_cell_state(i, j, CellState.WALL)
        # Any edge that is still unknown and faces free space is a wall.
        for orient, ei, ej in (
            (ORIENT_V, i, j), (ORIENT_V, i + 1, j),
            (ORIENT_H, i, j), (ORIENT_H, i, j + 1),
        ):
            if g.edge(orient, ei, ej) is Edge.UNKNOWN:
                g.set_edge(orient, ei, ej, Edge.WALL)


def build_default_arena() -> Arena:
    """The CI arena: a corridor maze inside the 15 x 15 envelope.

    Layout (x right, y up).  Corridors are 1 m, rooms are 2 m x 2 m, the launch
    area and the ArUco origin (0,0,0) are at cell A01, which is also the single
    access point used for entry *and* exit (Rule 8.21)::

        y=8  . . . . . . . . . .
        y=7  . . # # # # # . . .     north corridor, survivor S6
        y=6  R R . . R R . . R R .    rooms A, B, C (2x2 each)
        y=5  R R . . R R . . R R .
        y=4  . . # # # # # . . .     mid corridor
        y=3  . . # . . . # . . .
        y=2  . . # . . . # . . .
        y=1  . . # . . . # . . .
        y=0  E # # # # # # # # .     entry/exit corridor, E = launch + ArUco

    (``#`` corridor, ``R`` room, ``E`` launch/exit).  Cells not listed are
    structural blocks and are mapped as walls.
    """
    g = GridMap(width=10, height=9, cell_size=CELL_SIZE, origin_xy=(-0.5, -0.5))

    # --- free cells -------------------------------------------------------
    corridors: List[Tuple[int, int]] = []
    # entry/exit corridor along y = 0
    corridors += [(x, 0) for x in range(0, 9)]
    # spine x = 2 from the entry corridor up to the north corridor
    corridors += [(2, y) for y in range(1, 8)]
    # north corridor y = 7
    corridors += [(x, 7) for x in range(3, 8)]
    # mid corridor y = 4
    corridors += [(x, 4) for x in range(3, 6)]
    # right corridor x = 6
    corridors += [(6, y) for y in (1, 2, 3, 5, 6)]

    room_a = [(0, 5), (1, 5), (0, 6), (1, 6)]
    room_b = [(4, 5), (5, 5), (4, 6), (5, 6)]
    room_c = [(7, 5), (8, 5), (7, 6), (8, 6)]

    free = corridors + room_a + room_b + room_c
    for (i, j) in free:
        _open_cell(g, i, j)

    # --- openings (adjacent free-cell links) ------------------------------
    links = [
        # entry corridor
        *[((x, 0), (x + 1, 0)) for x in range(0, 8)],
        # spine
        ((2, 0), (2, 1)), ((2, 1), (2, 2)), ((2, 2), (2, 3)), ((2, 3), (2, 4)),
        ((2, 4), (2, 5)), ((2, 5), (2, 6)), ((2, 6), (2, 7)),
        # north corridor
        *[((x, 7), (x + 1, 7)) for x in range(2, 7)],
        # mid corridor
        ((2, 4), (3, 4)), ((3, 4), (4, 4)), ((4, 4), (5, 4)), ((5, 4), (6, 4)),
        # right corridor
        ((6, 0), (6, 1)), ((6, 1), (6, 2)), ((6, 2), (6, 3)), ((6, 3), (6, 4)),
        ((6, 4), (6, 5)), ((6, 5), (6, 6)), ((6, 6), (6, 7)),
        # room A interior + door onto the spine
        ((0, 5), (1, 5)), ((0, 5), (0, 6)), ((1, 5), (1, 6)), ((0, 6), (1, 6)),
        ((1, 5), (2, 5)),
        # room B interior + door onto the north corridor
        ((4, 5), (5, 5)), ((4, 5), (4, 6)), ((5, 5), (5, 6)), ((4, 6), (5, 6)),
        ((4, 6), (4, 7)),
        # room C interior + door onto the right corridor
        ((7, 5), (8, 5)), ((7, 5), (7, 6)), ((8, 5), (8, 6)), ((7, 6), (8, 6)),
        ((6, 6), (7, 6)),
    ]
    for a, b in links:
        _link(g, a[0], a[1], b[0], b[1])

    free_set = set(free)
    # Any edge still marked OPEN that does not separate two free cells is a wall.
    for (orient, ei, ej) in list(g._edges.keys()):
        if g.edge(orient, ei, ej) is not Edge.OPEN:
            continue
        if orient == ORIENT_V:
            a, b = (ei - 1, ej), (ei, ej)
        else:
            a, b = (ei, ej - 1), (ei, ej)
        if not (a in free_set and b in free_set):
            g.set_edge(orient, ei, ej, Edge.WALL)

    _mark_wall_blocks(g, free_set)

    survivors = [
        SurvivorPlacement(*g.cell_to_world_center(0, 6), "S1"),   # room A
        SurvivorPlacement(*g.cell_to_world_center(4, 5), "S2"),   # room B
        SurvivorPlacement(*g.cell_to_world_center(5, 6), "S3"),   # room B
        SurvivorPlacement(*g.cell_to_world_center(7, 5), "S4"),   # room C
        SurvivorPlacement(*g.cell_to_world_center(8, 6), "S5"),   # room C
        SurvivorPlacement(*g.cell_to_world_center(5, 7), "S6"),   # north corridor
    ]
    return Arena(
        grid=g,
        survivors=survivors,
        start_xy=g.cell_to_world_center(0, 0),
        start_cell=(0, 0),
    )


# --------------------------------------------------------------------------- #
#  Sensor model
# --------------------------------------------------------------------------- #
@dataclass
class LaserSim:
    """Ideal 360-degree lidar with configurable beams, noise and dropouts."""

    arena: Arena
    n_beams: int = 360
    max_range_m: float = 8.0
    range_sigma_m: float = 0.01
    seed: int = 7
    _rng: random.Random = field(init=False, repr=False)

    def __post_init__(self) -> None:
        self._rng = random.Random(self.seed)

    def scan(self, pose_xy: Tuple[float, float], yaw: float) -> Tuple[List[float], float, float]:
        """Return ``(ranges, angle_min, angle_increment)`` for one revolution."""
        inc = 2 * math.pi / self.n_beams
        ranges: List[float] = []
        for k in range(self.n_beams):
            a = yaw + k * inc
            r = self._ray(pose_xy, a)
            if r is not None:
                r += self._rng.gauss(0.0, self.range_sigma_m)
            ranges.append(r if r is not None else float("inf"))
        return ranges, yaw, inc

    def _ray(self, origin: Tuple[float, float], angle: float) -> Optional[float]:
        """Range along one beam, or ``None`` if nothing was hit within max range."""
        d = self.arena.raycast(origin, angle, max_range=self.max_range_m)
        if d >= self.max_range_m:
            return None
        return d


# --------------------------------------------------------------------------- #
#  Mission simulation
# --------------------------------------------------------------------------- #
def _bfs_path(arena: Arena, start: Tuple[int, int], goal: Tuple[int, int]) -> List[Tuple[int, int]]:
    from collections import deque

    if start == goal:
        return [start]
    seen = {start: None}
    q = deque([start])
    while q:
        cur = q.popleft()
        for nb in arena.grid.free_neighbours(*cur):
            if nb not in seen:
                seen[nb] = cur
                if nb == goal:
                    path = [goal]
                    while seen[path[-1]] is not None:
                        path.append(seen[path[-1]])
                    return list(reversed(path))
                q.append(nb)
    return []


_SURVEY_SWEEPS = 6   # camera positions per survey revolution


def run_mission_sim(
    arena: Optional[Arena] = None,
    *,
    speed_mps: float = 0.45,
    scan_every_m: float = 0.25,
    include_detections: bool = True,
    seed: int = 7,
) -> dict:
    """Fly a coverage path and build the map exactly as the online stack does.

    Returns the estimated 1 m grid, the survivor registry, the truth grid, the
    flight time and the frames processed — everything ``scoring.py`` needs.
    """
    arena = arena or build_default_arena()
    g_truth = arena.grid
    laser = LaserSim(arena=arena, seed=seed)
    voter = CellVoter(
        cell_size=g_truth.cell_size,
        origin_xy=g_truth.origin_xy,
        width=g_truth.width,
        height=g_truth.height,
    )
    registry = SurvivorRegistry(min_observations=2)
    # OAK-D Lite RGB at 640x480 (crop of the 1280x720 sensor).
    K = CameraIntrinsics(width=640, height=480, fx=440.0, fy=440.0, cx=320.0, cy=240.0)
    hfov_half = math.atan(K.cx / K.fx)      # ~36 deg -> 72 deg HFOV

    # ---- coverage path: greedy nearest-unvisited over free cells ----------
    unvisited = set(arena.free_cells())
    pos_cell = arena.start_cell
    path: List[Tuple[int, int]] = []
    while unvisited:
        target = min(
            unvisited, key=lambda c: (abs(c[0] - pos_cell[0]) + abs(c[1] - pos_cell[1]))
        )
        leg = _bfs_path(arena, pos_cell, target)
        if not leg:
            unvisited.discard(target)
            continue
        path.extend(leg[1:])
        unvisited -= set(leg)
        pos_cell = leg[-1]

    t = 0.0
    travelled = 0.0
    frames = 0
    last_scan_at = -1e9
    yaw = 0.0
    pose = arena.start_xy
    voter.observe_pose(pose)

    for cell in path:
        nxt = arena.cell_center(*cell)
        seg = math.hypot(nxt[0] - pose[0], nxt[1] - pose[1])
        if seg > 1e-6:
            yaw = math.atan2(nxt[1] - pose[1], nxt[0] - pose[0])
        travelled += seg
        t += seg / speed_mps
        prev_pose = pose
        pose = nxt
        voter.observe_pose(pose, prev_pose)

        if travelled - last_scan_at >= scan_every_m:
            ranges, amin, inc = laser.scan(pose, yaw)
            voter.observe_scan(pose, ranges, amin, inc, range_max=laser.max_range_m)
            last_scan_at = travelled
            frames += 1

            if include_detections:
                # A real SAR drone surveys: at each scan point the camera sweeps a
                # full revolution (gimbal servo on the OAK-D, or the drone yaws at
                # waypoints).  Detection therefore does not depend on the travel
                # heading — only on line of sight and range.
                for sweep_i in range(_SURVEY_SWEEPS):
                    survey_off = 2 * math.pi * sweep_i / _SURVEY_SWEEPS
                    for sp in arena.survivors:
                        obs = _simulate_detection(
                            arena, K, hfov_half, pose, yaw, survey_off,
                            sp.x, sp.y, seed, t,
                        )
                        if obs is not None:
                            wx, wy = obs
                            registry.add(wx, wy, 0.82, t)

    est = GridMap(
        width=g_truth.width,
        height=g_truth.height,
        cell_size=g_truth.cell_size,
        origin_xy=g_truth.origin_xy,
    )
    voter.apply_to(est)

    tagged = registry.tag_on_grid(est)
    return {
        "arena": arena,
        "estimated_grid": est,
        "truth_grid": g_truth,
        "voter": voter,
        "survivors": tagged,
        "registry": registry,
        "mission_time_s": t,
        "travelled_m": travelled,
        "frames": frames,
        "ground_truth_survivors": [(s.x, s.y) for s in arena.survivors],
    }


def _simulate_detection(
    arena: Arena,
    K: CameraIntrinsics,
    hfov_half: float,
    pose: Tuple[float, float],
    drone_yaw: float,
    survey_offset: float,
    sx: float,
    sy: float,
    seed: int,
    t: float,
    *,
    person_height_m: float = 1.60,
    max_detect_range_m: float = 4.5,
    altitude_m: float = 0.75,
    pitch_down_deg: float = 0.0,
) -> Optional[Tuple[float, float]]:
    """Simulate OAK-D + YOLO + depth projection for one survivor.

    Runs the *same* forward model the FLIR/OAK-D would: project the survivor's
    feet (and head) through :func:`roxx_core.survivor.world_to_pixel` using the
    full 6-DoF camera pose (mount offset, yaw, and the flat 0 deg mount tilt), reject anything
    outside the image, then corrupt the depth with range-dependent stereo noise
    and invert with :func:`roxx_core.survivor.pixel_to_world`.

    This means the simulator cannot be "easier" than hardware: any projection bug
    shows up as a missed or misplaced survivor in CI.
    """
    from .survivor import CameraPose, pixel_to_world, world_to_pixel

    cam = CameraPose.from_drone(
        pose,
        _wrap(drone_yaw + survey_offset),
        altitude_m=altitude_m,
        pitch_down_rad=math.radians(pitch_down_deg),
    )

    # --- visibility: line of sight and range ------------------------------
    d = math.hypot(sx - cam.x, sy - cam.y)
    if d < 0.4 or d > max_detect_range_m:
        return None
    if arena.segment_hits_wall((cam.x, cam.y), (sx, sy)):
        return None

    # --- the person as a vertical segment on the floor --------------------
    feet = (sx, sy, 0.0)
    head = (sx, sy, person_height_m)
    pf = world_to_pixel(feet, cam, K)
    ph = world_to_pixel(head, cam, K)
    if pf is None:
        return None
    u_f, v_f, Z_f = pf

    def _in_image(u: float, v: float) -> bool:
        return 0 <= u < K.width and 0 <= v < K.height

    if not _in_image(u_f, v_f):
        # feet may be below the frame at long range, even with a flat mount; the
        # detector can still fire on the visible torso, so accept if the torso
        # centre is inside the image and the feet are only slightly outside.
        if ph is None or not _in_image(ph[0], ph[1]):
            return None
        if v_f > K.height * 1.35 or v_f < 0:
            return None

    rng = random.Random(seed + int(t * 1000) + int(sx * 97) + int(sy * 131))
    # Stereo Z noise: OAK-D Lite at 800P is ~1% of range at 1 m, worse at the
    # edges of the disparity range.  Model it as 1% of Z + 20 mm.
    Z_noisy = max(0.2, Z_f + rng.gauss(0.0, 0.01 * Z_f + 0.02))
    pt = pixel_to_world(u_f, v_f, Z_noisy, cam, K)
    return (pt[0], pt[1])


def _wrap(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a
