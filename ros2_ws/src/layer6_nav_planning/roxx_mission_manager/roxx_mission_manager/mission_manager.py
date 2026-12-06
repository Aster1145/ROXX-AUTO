"""Mission state machine for the ROXX AirMouse.

The mission manager is the only node that decides *when* to change phase.  Every other
node answers a question ("where should I go next?", "is that a survivor?"); this one
owns the mission clock, the phase transitions, and the one irreversible decision that
determines whether the run is scored at all: **when to stop exploring and go home**.

Why a single owner
------------------
The 600-point rubric has a hard failure mode that dwarfs the others: leaving the arena
extension unfinished and still running exploration past the point where a legal return
is possible.  A 50-point autonomous-exit item plus a 50-point autonomous-exit *penalty
symmetry* means the last 2 minutes of the sortie are worth more than the first 20.  If
several nodes each decided "a bit longer", they would agree each other into a
timeout.  One clock, one owner.

The phases
----------
``PREFLIGHT``
    Waiting for the anchor.  Nothing may be commanded until ``map`` is defined by the
    ArUco, because every later goal is expressed in that frame.

``TAKEOFF``
    Climb to the survey altitude.  Bounded by a timeout: a takeoff that does not
    report altitude is a hardware fault, and the mission must abort to LAND rather
    than wait forever.

``EXPLORE``
    Frontier exploration under the FUEL tour.  Runs until any exit condition in
    :meth:`MissionManager.explore_exit_reason` fires.

``RETURN``
    A Nav2 goal at the ArUco origin, which is (0,0,0) in ``map``.  This *is* the exit
    criterion; there is no separate "exit" phase because there is no separate exit
    point.

``ALIGN``
    Hover over the marker, let the detector settle, then command the descent.  The
    settle time exists because the detector needs ~0.5 s of frames for a confident
    PnP solve, and commanding a descent on the first detection is how drones drift
    off the pad.

``LAND``
    Descend and disarm.

``ABORT``
    Land in place, then report.  Reached from any phase on a watchdog escalation or a
    fatal fault.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Optional


class Phase(str, Enum):
    PREFLIGHT = "preflight"
    TAKEOFF = "takeoff"
    EXPLORE = "explore"
    RETURN = "return"
    ALIGN = "align"
    LAND = "land"
    ABORT = "abort"
    DONE = "done"


class ExitReason(str, Enum):
    """Why exploration stopped.

    Kept as an enum, and printed in the flight report, because "why did it come home"
    is the first question after every run and the answer should not be a guess.
    """

    COMPLETE = "complete"              # no frontiers left: map is as full as it gets
    TIME_BUDGET = "time_budget"        # hit the exploration deadline, not the hard limit
    LOW_BATTERY = "low_battery"        # RTH band from the watchdog
    LINK_LOSS = "link_loss"
    GEO_FENCE = "geofence"
    MANUAL = "manual"                  # operator pressed abort (never during scoring)
    WATCHDOG = "watchdog"              # any other watchdog escalation
    FAULT = "fault"
    SURVIVORS_FOUND = "survivors_found"  # all 6 possible survivors tagged


@dataclass
class MissionParams:
    """Timing budget for a 30-minute sortie.

    The numbers are the ones the offline predictor in ``roxx_core.sim`` uses, which is
    the only reason the predicted phase-4D report means anything: the simulator and the
    mission manager must agree about how long things take.
    """

    survey_altitude_m: float = 0.75
    takeoff_timeout_s: float = 25.0
    #: Hard mission limit from Rule 8 / Brief 4.
    mission_max_s: float = 1800.0
    #: Stop exploring this long before the mission limit.
    #:
    #: The return leg from the far corner of a 15 m arena is ~21 m of path at
    #: 0.45 m/s = 47 s, plus 20 s of alignment settling, plus 15 s of descent, plus
    #: 10 s of slop for a re-plan around an unexpected obstacle: 92 s.  Budgeting
    #: 240 s is 2.6x margin, which is the right amount for a one-shot attempt.
    explore_budget_s: float = 1200.0
    #: Minimum time worth starting a new frontier for.
    #:
    #: If less than this remains, the drone would arrive at the frontier and
    #: immediately turn around, so it is better to go home with a clean exit than to
    #: be caught mid-corridor when the clock runs out.
    min_explore_s: float = 90.0
    align_settle_s: float = 4.0
    align_timeout_s: float = 30.0
    land_timeout_s: float = 40.0
    #: Total survivors possible in the arena (rubric: max 6).
    max_survivors: int = 6


@dataclass
class MissionState:
    phase: Phase = Phase.PREFLIGHT
    t_phase_enter_s: float = 0.0
    t_mission_s: float = 0.0
    exit_reason: Optional[ExitReason] = None
    survivors_tagged: int = 0
    frontiers_remaining: int = 0
    #: True once the planner has reported at least once.  Before that,
    #: ``frontiers_remaining == 0`` means "unknown", not "map is complete" -- treating
    #: the default as complete would end the mission on the first tick.
    frontiers_known: bool = False
    anchored: bool = False
    altitude_m: float = 0.0
    landed: bool = False
    events: list[str] = field(default_factory=list)


class MissionManager:
    """Pure state machine; no ROS imports, so it is unit-testable and replayable.

    The node wrapper in ``mission_manager_node.py`` feeds it observations and executes
    the actions it returns.  Keeping the logic pure is what lets ``test_mission_manager
    .py`` drive an entire 30-minute sortie in a few milliseconds and assert on the
    phase sequence — including the transitions that are too dangerous to test by
    flying.
    """

    def __init__(self, params: Optional[MissionParams] = None) -> None:
        self.p = params or MissionParams()
        self.s = MissionState()
        #: Mission time at which EXPLORE began, or None before it does.
        self._t_explore_start: Optional[float] = None
        #: Exploration time banked at the moment EXPLORE was left.
        self._explore_banked_s: float = 0.0

    # ------------------------------------------------------------------ helpers
    @property
    def phase(self) -> Phase:
        return self.s.phase

    @property
    def elapsed_s(self) -> float:
        return self.s.t_mission_s

    @property
    def explore_elapsed_s(self) -> float:
        """Time actually spent exploring, excluding preflight and takeoff.

        Takeoff is excluded because it is not the drone's fault, and the mission
        budget is about how much arena the drone can cover, not how fast its ESCs
        spool up.  Takeoff is bounded separately by ``takeoff_timeout_s``.
        """
        if self._t_explore_start is None:
            return 0.0
        if self.s.phase is Phase.EXPLORE:
            return max(0.0, self.s.t_mission_s - self._t_explore_start)
        return self._explore_banked_s

    @property
    def explore_remaining_s(self) -> float:
        return max(0.0, self.p.explore_budget_s - self.explore_elapsed_s)

    def _log(self, msg: str) -> None:
        self.s.events.append(f"[{self.s.t_mission_s:7.1f}s {self.s.phase.value:9s}] {msg}")

    def _enter(self, phase: Phase) -> None:
        if phase is self.s.phase:
            return
        # Start / bank the exploration clock so the budget excludes takeoff.
        if phase is Phase.EXPLORE:
            self._t_explore_start = self.s.t_mission_s
        elif self.s.phase is Phase.EXPLORE:
            self._explore_banked_s = max(0.0, self.s.t_mission_s - self._t_explore_start)
        self._log(f"{self.s.phase.value} -> {phase.value}")
        self.s.phase = phase
        self.s.t_phase_enter_s = self.s.t_mission_s

    def _phase_age_s(self) -> float:
        return self.s.t_mission_s - self.s.t_phase_enter_s

    # ------------------------------------------------------------------- inputs
    def tick(self, dt: float) -> None:
        """Advance the mission clock.  Called at a fixed rate by the node."""
        if dt < 0:
            raise ValueError("time cannot run backwards")
        self.s.t_mission_s += dt

    def on_anchor(self) -> None:
        """The ArUco origin is known; map is now defined and takeoff may begin."""
        if self.s.anchored:
            return
        self.s.anchored = True
        self._log("origin anchored at ArUco (0,0,0); grid registration frozen")
        # The transition itself happens in step(), so that *every* phase change has a
        # single owner and every one of them appears in the same place in the log.

    def on_altitude(self, altitude_m: float) -> None:
        self.s.altitude_m = altitude_m

    def on_survivors(self, tagged: int) -> None:
        self.s.survivors_tagged = tagged

    def on_frontiers(self, remaining: int) -> None:
        self.s.frontiers_remaining = max(0, int(remaining))
        self.s.frontiers_known = True

    def on_landed(self) -> None:
        self.s.landed = True

    def abort(self, reason: ExitReason) -> None:
        """Fatal: land in place, do not attempt a return leg."""
        if self.s.phase in (Phase.ABORT, Phase.DONE):
            return
        self.s.exit_reason = reason
        self._enter(Phase.ABORT)
        self._log(f"ABORT: {reason.value}")

    # ----------------------------------------------------------------- decisions
    def explore_exit_reason(self) -> Optional[ExitReason]:
        """Should exploration stop?  Returns the reason, or ``None`` to continue.

        Order matters: the checks run from "most certain the run is over" to "least",
        so the reported reason is the most informative one available.
        """
        if self.s.survivors_tagged >= self.p.max_survivors:
            # Every survivor the arena can contain is tagged.  Anything further is
            # pure risk: more flight time, more chance of a geofence penalty, and no
            # further points available.
            return ExitReason.SURVIVORS_FOUND
        if self.s.frontiers_known and self.s.frontiers_remaining <= 0:
            return ExitReason.COMPLETE
        if self.s.t_mission_s >= self.p.mission_max_s:
            # Should be unreachable: the budget check below fires first.  Kept as a
            # belt-and-braces rule so a clock bug cannot turn into a timeout.
            return ExitReason.TIME_BUDGET
        if self.explore_remaining_s <= self.p.min_explore_s:
            return ExitReason.TIME_BUDGET
        return None

    def step(self) -> Optional[str]:
        """Advance the state machine one decision.  Returns a command, if any."""
        ph = self.s.phase

        if ph is Phase.PREFLIGHT:
            if not self.s.anchored:
                return None
            self._enter(Phase.TAKEOFF)
            return "takeoff"

        if ph is Phase.TAKEOFF:
            if self.s.altitude_m >= self.p.survey_altitude_m - 0.05:
                self._enter(Phase.EXPLORE)
                return "explore"
            if self._phase_age_s() > self.p.takeoff_timeout_s:
                self.abort(ExitReason.FAULT)
                self._log(
                    f"takeoff did not reach {self.p.survey_altitude_m:.2f} m in "
                    f"{self.p.takeoff_timeout_s:.0f} s (at {self.s.altitude_m:.2f} m)")
                return "abort"
            return None

        if ph is Phase.EXPLORE:
            reason = self.explore_exit_reason()
            # Hard mission timeout also forces the return, whatever the budget says.
            if reason is None and self.s.t_mission_s >= (
                    self.p.mission_max_s - 120.0):
                reason = ExitReason.TIME_BUDGET
            if reason is not None:
                self.s.exit_reason = reason
                self._log(
                    f"exploration complete: {reason.value} "
                    f"(t={self.s.t_mission_s:.0f}s, {self.s.survivors_tagged} tagged, "
                    f"{self.s.frontiers_remaining} frontiers left, "
                    f"{self.explore_remaining_s:.0f}s budget left)")
                self._enter(Phase.RETURN)
                return "return_home"
            return "explore"

        if ph is Phase.RETURN:
            # The node watches Nav2 for arrival; here we only bound the escape.
            # If the return leg cannot be flown (blocked corridor, localisation
            # loss, a door that closed), land in place rather than circle.
            if self._phase_age_s() > self.p.land_timeout_s + 200.0:
                self.abort(ExitReason.FAULT)
                return "abort"
            return "return_home"

        if ph is Phase.ALIGN:
            if self._phase_age_s() >= self.p.align_settle_s:
                self._enter(Phase.LAND)
                return "land"
            if self._phase_age_s() > self.p.align_timeout_s:
                # Marker never became confident.  Descend anyway: we are over the
                # exit point, and a slow descent from 0.75 m is survivable even if
                # it is 10 cm off.  Not descending means timing out on the clock.
                self._log("align timed out; descending without confirmation")
                self._enter(Phase.LAND)
                return "land"
            return "hold"

        if ph is Phase.LAND:
            if self.s.landed:
                self._enter(Phase.DONE)
                return "disarm"
            if self._phase_age_s() > self.p.land_timeout_s:
                self._log("land timeout: assuming ground contact and disarming")
                self._enter(Phase.DONE)
                return "disarm"
            return "descend"

        if ph is Phase.ABORT:
            if self.s.landed:
                self._enter(Phase.DONE)
                return "disarm"
            return "land_in_place"

        return None

    def on_nav_arrived(self) -> None:
        """Nav2 says we are within tolerance of the ArUco origin."""
        if self.s.phase is Phase.RETURN:
            self._log("arrived at ArUco origin (0,0,0)")
            self._enter(Phase.ALIGN)

    # ------------------------------------------------------------------ reporting
    def report(self) -> dict:
        """Machine-readable summary, printed at the end of every mission."""
        return {
            "phase": self.s.phase.value,
            "exit_reason": self.s.exit_reason.value if self.s.exit_reason else None,
            "mission_time_s": round(self.s.t_mission_s, 1),
            "explore_time_s": round(self.explore_elapsed_s, 1),
            "survivors_tagged": self.s.survivors_tagged,
            "frontiers_remaining": self.s.frontiers_remaining,
            "landed": self.s.landed,
            "events": list(self.s.events),
        }

    def format_report(self) -> str:
        lines = ["", "=" * 72, "ROXX AirMouse mission report", "=" * 72]
        r = self.report()
        lines.append(f"final phase      : {r['phase']}")
        lines.append(f"exit reason      : {r['exit_reason']}")
        lines.append(f"mission time     : {r['mission_time_s']:.0f} s")
        lines.append(f"exploration time : {r['explore_time_s']:.0f} s")
        lines.append(f"survivors tagged : {r['survivors_tagged']}/{self.p.max_survivors}")
        lines.append(f"landed           : {r['landed']}")
        lines.append("-" * 72)
        lines.extend(r["events"])
        lines.append("=" * 72)
        return "\n".join(lines)


def _self_test() -> int:
    """Run the state machine through a nominal sortie, then print the report."""
    import random

    rng = random.Random(4)
    mm = MissionManager()
    dt = 0.1
    # Sit in preflight for 3 s, then anchor.
    for _ in range(30):
        mm.tick(dt)
    mm.on_anchor()

    cmd = None
    for _ in range(int(30 * 60 / dt)):
        mm.tick(dt)
        # Synthetic altitude ramp
        if mm.phase is Phase.TAKEOFF:
            mm.on_altitude(min(0.75, mm.s.altitude_m + 0.03))
        if mm.phase is Phase.EXPLORE:
            # Frontiers decrease, survivors accumulate — a plausible sortie.
            if rng.random() < 0.004 and mm.s.frontiers_remaining > 0:
                mm.on_frontiers(mm.s.frontiers_remaining - 1)
            if rng.random() < 0.0009 and mm.s.survivors_tagged < 6:
                mm.on_survivors(mm.s.survivors_tagged + 1)
        if mm.phase is Phase.RETURN and mm._phase_age_s() > 40:
            mm.on_nav_arrived()
        if mm.phase is Phase.LAND and mm._phase_age_s() > 20:
            mm.on_landed()
        cmd = mm.step() or cmd
        if mm.phase is Phase.DONE:
            break

    print(mm.format_report())
    return 0 if mm.phase is Phase.DONE else 1


if __name__ == "__main__":
    raise SystemExit(_self_test())
