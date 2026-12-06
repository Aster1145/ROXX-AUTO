#!/usr/bin/env python3
"""The airframe's dimensions, in one place, as arithmetic.

    from roxx_airframe import AIRFRAME, geometry_report

WHY THIS MODULE EXISTS
----------------------
The old airframe had one number that mattered -- "0.17 m half extent" -- and it was
copied by hand into six files: the URDF generator, the Nav2 costmap footprint (twice),
the inflation radius, the landing controller's pad geometry, and the LIDAR self-filter
radius. Every one of those copies carried a *different* justification comment, and none
of them could be checked against a drawing.

This build has three numbers that interact, and they cannot be chosen independently:

    motor diagonal L, prop diameter D, duct size S

    prop tips sit at (L/2 + D/2) from the centre along each motor's radial axis,
    so the tightest bounding box across the prop tips is L/sqrt(2) + D.

If an airframe is specified as "260 mm motor-to-motor, 5 inch props, 300 mm duct",
that is three constraints on two free parameters and the three don't have to agree.
Here they **don't**: 5 in props on a 260 mm diagonal need a 310.8 mm duct. Rather than
pick two and quietly drop the third, this module computes the residues so the gate can
report them and a human can decide which constraint moves.

The alternative -- letting each consumer hard-code its own rounded constant -- is how
a drone ends up with a costmap that thinks it is 40 mm narrower than it is.

UNITS
-----
Millimetres throughout, because that is how airframes and props are sold. Everything
returning metres is named `_m`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

INCH_MM = 25.4


@dataclass(frozen=True)
class Airframe:
    """Everything about the physical envelope. Construct with `AIRFRAME`."""

    # --- drive train -------------------------------------------------------
    motor_diagonal_mm: float          # motor centre to opposite motor centre
    prop_diameter_mm: float           # one prop, tip to tip

    # --- protective duct ---------------------------------------------------
    # The duct is the outer moulding that the props turn inside. `duct_mm` is the
    # width of the whole aircraft in plan view, prop tips and duct walls included.
    duct_mm: float
    duct_fitted: bool

    # --- vertical ----------------------------------------------------------
    # Distance from the CoM to the LIDAR scan plane. The LIDAR is mast-mounted above
    # the deck; this is the number the TF tree and the self-filter both depend on.
    lidar_height_m: float

    # --- derived -----------------------------------------------------------
    @property
    def adjacent_motor_mm(self) -> float:
        """Centre-to-centre distance between two motors on the same side.

        Four motors on a square: the diagonal is L, so the side is L/sqrt(2).
        """
        return self.motor_diagonal_mm / math.sqrt(2.0)

    @property
    def prop_radius_mm(self) -> float:
        return self.prop_diameter_mm / 2.0

    @property
    def prop_tip_clearance_mm(self) -> float:
        """Gap between adjacent prop tips at their closest approach.

        Positive means the props can spin without striking each other. This is the
        number that decides whether a frame is flyable at all, and it is independent
        of the duct: a tight frame with a huge duct still has props that hit.
        """
        return self.adjacent_motor_mm - self.prop_diameter_mm

    @property
    def prop_envelope_mm(self) -> float:
        """Width of the square bounding all four prop discs.

        A prop's disc reaches L/sqrt(2)/2 + D/2 from the centre on each axis.
        """
        return self.adjacent_motor_mm + self.prop_diameter_mm

    @property
    def prop_disc_radius_m(self) -> float:
        """Radius from the airframe centre to the outermost prop tip."""
        return 0.5 * math.hypot(self.motor_diagonal_mm / 2.0, self.motor_diagonal_mm / 2.0) \
            + self.prop_radius_mm

    @property
    def half_extent_m(self) -> float:
        """Half-width of the aircraft in plan view, including the duct if fitted.

        This is the number Nav2's footprint and the landing controller's pad test
        want: `x + half_extent <= pad_radius` is the "everything is over the pad"
        condition. With a duct the duct is the widest thing; without one it is the
        prop tips.
        """
        if self.duct_fitted:
            return self.duct_mm / 2000.0
        return 0.5 * self.prop_envelope_mm / 1000.0

    @property
    def wash_margin_m(self) -> float:
        """Downwash and mounting-bolt margin added outside the physical envelope.

        The LIDAR is mounted *on* the airframe, so it sees the deck, the standoffs and
        the prop wash. This margin covers what the plan-view envelope does not: the
        wash cone flares wider than the disc at low altitude, and the mounting plate
        is usually a few millimetres proud of the duct.
        """
        return 0.15

    @property
    def self_filter_radius_m(self) -> float:
        """Anything closer than this to the LIDAR is the aircraft itself."""
        return self.half_extent_m + self.wash_margin_m

    @property
    def max_motor_diagonal_for_duct_mm(self) -> float:
        """Largest motor diagonal whose props still turn inside the duct."""
        return (self.duct_mm - self.prop_diameter_mm) * math.sqrt(2.0)

    @property
    def max_prop_diameter_for_duct_mm(self) -> float:
        """Largest prop that turns inside the duct at this motor spacing."""
        return self.duct_mm - self.adjacent_motor_mm

    # --- the check ---------------------------------------------------------
    @property
    def problems(self) -> list[str]:
        """Every way this airframe contradicts itself, in plain language."""
        out: list[str] = []

        if self.prop_tip_clearance_mm <= 0.0:
            out.append(
                f"props collide: {self.prop_diameter_mm:.1f} mm props on "
                f"{self.adjacent_motor_mm:.1f} mm adjacent centres leaves "
                f"{self.prop_tip_clearance_mm:.1f} mm of tip clearance (need > 0)")

        if self.duct_fitted:
            overhang = self.prop_envelope_mm - self.duct_mm
            if overhang > 0.0:
                out.append(
                    f"props overhang the duct: the prop envelope is "
                    f"{self.prop_envelope_mm:.1f} mm but the duct is only "
                    f"{self.duct_mm:.1f} mm, so each prop tip clears the duct wall by "
                    f"{-overhang / 2.0:.1f} mm (i.e. {overhang:.1f} mm proud in "
                    f"total). Options: motor diagonal <= "
                    f"{self.max_motor_diagonal_for_duct_mm:.1f} mm, props <= "
                    f"{self.max_prop_diameter_for_duct_mm:.1f} mm "
                    f"({self.max_prop_diameter_for_duct_mm / INCH_MM:.2f} in), or a "
                    f"duct >= {self.prop_envelope_mm:.1f} mm")
            # A duct this tight against the tips is a shroud, not a guard: the tip
            # vortex is what produces most of the thrust, so the clearance is a
            # design number, not just a fit number.
            tip_gap = (self.duct_mm - self.prop_envelope_mm) / 2.0
            if 0.0 < tip_gap < 5.0:
                out.append(
                    f"duct tip clearance is {tip_gap:.1f} mm: below ~5 mm the duct "
                    f"wall interferes with the tip vortex and costs thrust")

        return out

    @property
    def ok(self) -> bool:
        return not self.problems


# The build as specified by the operator on 2026-12-06.
#
# These four numbers are the ones that were *stated*. Everything else in the module is
# derived from them, so if a stated number changes, every consumer changes with it.
AIRFRAME = Airframe(
    motor_diagonal_mm=260.0,   # "motor to motor is 260 x 260 mm"
    prop_diameter_mm=127.0,    # 5 inch
    duct_mm=300.0,             # "total drone size with protective duct is 300 x 300 mm"
    duct_fitted=True,
    lidar_height_m=0.055,      # mast height; re-measure when the stack is built
)


def geometry_report() -> str:
    """Human-readable summary, for the gate and for `python3 -m`."""
    a = AIRFRAME
    lines = [
        f"motor diagonal        {a.motor_diagonal_mm:8.1f} mm",
        f"adjacent centres      {a.adjacent_motor_mm:8.1f} mm",
        f"prop diameter         {a.prop_diameter_mm:8.1f} mm "
        f"({a.prop_diameter_mm / INCH_MM:.2f} in)",
        f"prop tip clearance    {a.prop_tip_clearance_mm:8.1f} mm",
        f"prop envelope         {a.prop_envelope_mm:8.1f} mm",
        f"duct                  {a.duct_mm:8.1f} mm",
        f"half extent           {a.half_extent_m * 1000.0:8.1f} mm",
        f"self-filter radius    {a.self_filter_radius_m * 1000.0:8.1f} mm",
    ]
    if a.problems:
        lines.append("")
        lines += [f"PROBLEM: {p}" for p in a.problems]
    return "\n".join(lines)


if __name__ == "__main__":
    print(geometry_report())
