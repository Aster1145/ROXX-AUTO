"""Exploration policy and the mission state machine.

Blueprint reference: ``layer6_nav_planning/behavior_trees/roxx_sar_mission.xml``
implemented in Python so the whole mission can be regression-tested offline.

Mission graph (from the blueprint):

    Anchor(0,0,0) -> Explore -> LogHuman(X,Y) -> ReturnToOrigin -> Land

State machine (deliberately explicit, no magic):

    IDLE -> ANCHOR -> EXPLORE -> (EXIT_SEARCH | SURVIVORS_COMPLETE)
         -> RETURN -> LAND -> DONE
    any  -> ABORT  (safety: e-stop, comms loss, geofence, low battery)

Why a state machine *and* a behaviour tree
------------------------------------------
The BT is the execution detail the jury inspects; this state machine is the
contract the mission manager enforces (and the thing we unit-test).  In ROS the BT
runs inside ``roxx_mission_manager`` and this module generates the goal sequence,
so a bug in the BT cannot silently skip the exit.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Sequence, Tuple

from .frontier import Frontier, extract_frontiers, fuel_tsp_tour, reactive_selector
from .grid import GridMap, CellState, Edge
from .occupancy import LogOddsMap
from .survivor import Survivor, SurvivorRegistry

__all__ = [
    "MissionState",
    "MissionConfig",
    "MissionController",
    "ExplorationPolicy",
]


class MissionState(str, Enum):
    IDLE = "IDLE"
    ANCHOR = "ANCHOR"
    EXPLORE = "EXPLORE"
    RETURN = "RETURN"
    LAND = "LAND"
    DONE = "DONE"
    ABORT = "ABORT"


@dataclass
class MissionConfig:
    """Tunables that map 1:1 onto ROS parameters and the rulebook numbers."""

    # Rule 8.29 / Brief §4: 30 minute max mission time.
    max_mission_time_s: float = 1800.0
    # Fast-completion bonus: finish within half the maximum permitted time.
    fast_bonus_time_s: float = 900.0
    # Reserve kept for return + landing; exploration stops this early.
    return_reserve_s: float = 240.0
    # Battery guard (battery_endurance_guard.py).  4S 8500 mAh on this airframe.
    battery_land_threshold_pct: float = 25.0
    battery_return_threshold_pct: float = 32.0
    # Rule 8.21: enter and exit through the *same* designated access point,
    # which is also where the ArUco origin sits (0,0,0).
    entry_exit_xy: Tuple[float, float] = (0.0, 0.0)
    # Exploration stops when all 6 survivors are confirmed (score is capped at 6).
    target_survivors: int = 6
    # Stop exploring once the mapped free area stops growing (diminishing returns).
    stagnation_s: float = 90.0
    min_gain_cells: int = 4
    # Safety envelope (geofence, Rule 8.18 / penalty table item 2).
    geofence_radius_m: float = 11.0


@dataclass
class MissionController:
    """Authoritative mission sequencing.

    Feed it pose updates, survivor confirmations and time; it tells you what to do.
    """

    config: MissionConfig = field(default_factory=MissionConfig)
    state: MissionState = MissionState.IDLE
    t_start_s: float = 0.0
    now_s: float = 0.0
    exit_latched: bool = False
    abort_reason: Optional[str] = None
    history: List[Tuple[float, MissionState]] = field(default_factory=list)
    _explored_cells: int = 0
    _last_gain_t: float = 0.0

    # ------------------------------------------------------------------ helpers
    @property
    def elapsed_s(self) -> float:
        return max(0.0, self.now_s - self.t_start_s)

    @property
    def time_left_s(self) -> float:
        return self.config.max_mission_time_s - self.elapsed_s

    def _transition(self, new: MissionState) -> None:
        if new is self.state:
            return
        self.state = new
        self.history.append((self.now_s, new))

    # ------------------------------------------------------------------ events
    def start(self, t_s: float) -> None:
        """Operator presses START.  The *only* allowed operator input (Brief §4)."""
        if self.state is not MissionState.IDLE:
            raise RuntimeError(f"cannot start from {self.state}")
        self.t_start_s = t_s
        self.now_s = t_s
        self._last_gain_t = t_s
        self._transition(MissionState.ANCHOR)

    def abort(self, reason: str, t_s: Optional[float] = None) -> None:
        """Safety abort / e-stop / comms loss / geofence.  Never scored as manual input."""
        if t_s is not None:
            self.now_s = t_s
        self.abort_reason = reason
        self._transition(MissionState.ABORT)

    def anchor_complete(self, t_s: float) -> None:
        """ArUco origin fixed at (0,0,0); VIO/GTSAM world origin is now defined."""
        self.now_s = t_s
        if self.state is MissionState.ANCHOR:
            self._transition(MissionState.EXPLORE)

    # ------------------------------------------------------------------- tick
    def tick(
        self,
        *,
        t_s: float,
        pose_xy: Tuple[float, float],
        battery_pct: float,
        survivors: SurvivorRegistry,
        grid: GridMap,
        link_ok: bool = True,
    ) -> MissionState:
        """Advance the mission state machine one control cycle (10 Hz in ROS)."""
        self.now_s = t_s
        if self.state in (MissionState.ABORT, MissionState.DONE, MissionState.IDLE):
            return self.state

        # ---- safety overrides, highest priority first ------------------------
        if not link_ok:
            self.abort("comms_loss", t_s)
            return self.state
        if math.hypot(pose_xy[0], pose_xy[1]) > self.config.geofence_radius_m:
            self.abort("geofence_breach", t_s)
            return self.state
        if battery_pct <= self.config.battery_land_threshold_pct:
            self.abort("low_battery", t_s)
            return self.state

        confirmed = len(survivors.confirmed())

        if self.state is MissionState.ANCHOR:
            # The anchor step is driven by anchor_complete(); if the marker was
            # never seen we still must fly, so time out into EXPLORE with a warning.
            if self.elapsed_s > 20.0:
                self._transition(MissionState.EXPLORE)
            return self.state

        if self.state is MissionState.EXPLORE:
            known = len(grid.known_cells())
            if known > self._explored_cells + self.config.min_gain_cells:
                self._explored_cells = known
                self._last_gain_t = t_s
            reasons: List[str] = []
            if confirmed >= self.config.target_survivors:
                reasons.append("survivors_complete")
            if battery_pct <= self.config.battery_return_threshold_pct:
                reasons.append("battery_return")
            if self.time_left_s <= self.config.return_reserve_s:
                reasons.append("time_budget")
            if t_s - self._last_gain_t > self.config.stagnation_s:
                reasons.append("stagnation")
            if reasons:
                self.exit_latched = True
                self._transition(MissionState.RETURN)
            return self.state

        if self.state is MissionState.RETURN:
            # Nav2 drives to entry_exit_xy; L5 landing SM takes over at < 1.0 m.
            d = math.hypot(
                pose_xy[0] - self.config.entry_exit_xy[0],
                pose_xy[1] - self.config.entry_exit_xy[1],
            )
            if d < 1.0:
                self._transition(MissionState.LAND)
            return self.state

        if self.state is MissionState.LAND:
            # landing_sm_node.py completes this via the PrecisionLand action.
            return self.state

        return self.state

    def landing_done(self, t_s: float) -> None:
        self.now_s = t_s
        if self.state in (MissionState.LAND, MissionState.RETURN):
            self.exit_latched = self.exit_latched or True
            self._transition(MissionState.DONE)

    def on_ground(self) -> bool:
        return self.state in (MissionState.DONE, MissionState.ABORT)

    # ------------------------------------------------------------- reporting
    def summary(self) -> dict:
        return {
            "state": self.state.value,
            "elapsed_s": round(self.elapsed_s, 2),
            "time_left_s": round(self.time_left_s, 2),
            "abort_reason": self.abort_reason,
            "exit_latched": self.exit_latched,
            "transitions": [
                {"t_s": round(t, 2), "state": s.value} for t, s in self.history
            ],
        }


# --------------------------------------------------------------------------- #
#  Exploration policy (wraps frontier module for the ROS node)
# --------------------------------------------------------------------------- #
class ExplorationPolicy:
    """Chooses the next exploration goal from the live fine map.

    Two modes, matching the blueprint's L4 split:

    * ``tsp``     — recompute a FUEL TSP tour every ``replan_s`` and follow it
                    (good for room-to-room search, minimises doubling back);
    * ``reactve`` — steer at the best nearby frontier (good in 1 m corridors where
                    a full tour replan would oscillate).
    """

    def __init__(
        self,
        fine: LogOddsMap,
        *,
        replan_s: float = 3.0,
        corridor_mode_range_m: float = 2.5,
        max_frontiers: int = 24,
    ) -> None:
        self.fine = fine
        self.replan_s = replan_s
        self.corridor_mode_range_m = corridor_mode_range_m
        self.max_frontiers = max_frontiers
        self._tour: List[Frontier] = []
        self._last_plan_t = -1e9

    def next_goal(
        self,
        pose_xy: Tuple[float, float],
        heading_rad: float,
        t_s: float,
        *,
        greedy: bool = False,
    ) -> Optional[Frontier]:
        frontiers = extract_frontiers(self.fine, max_frontiers=self.max_frontiers)
        if not frontiers:
            return None

        near = [
            f for f in frontiers
            if math.hypot(f.x - pose_xy[0], f.y - pose_xy[1]) <= self.corridor_mode_range_m
        ]
        if greedy or (near and len(self._tour) == 0):
            return reactive_selector(pose_xy, heading_rad, near or frontiers)

        if t_s - self._last_plan_t >= self.replan_s:
            self._tour = fuel_tsp_tour(pose_xy, frontiers)
            self._last_plan_t = t_s

        # pop any tour entry we are already standing on
        while self._tour and math.hypot(
            self._tour[0].x - pose_xy[0], self._tour[0].y - pose_xy[1]
        ) < 0.5:
            self._tour.pop(0)
        if self._tour:
            return self._tour[0]
        return reactive_selector(pose_xy, heading_rad, frontiers)
