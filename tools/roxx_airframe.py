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

This build has several numbers that interact and cannot be chosen independently:

    motor diagonal L, prop diameter D, per-prop duct bore B, overall envelope E

A prop disc is a circle. Each prop turns inside its OWN round duct, so the clearance
that matters is the **per-prop tip gap**, `(B - D)/2` -- not the distance to some outer
wall. The outermost extent of the aircraft is then fixed by the outermost point of the
ducts, which must equal the stated overall size.

HISTORY, because it is why the checks exist
-------------------------------------------
* First stated as a 260 mm diagonal: 5 in props need a 310.8 mm envelope, 10.8 mm of
  overhang. Caught by this module, corrected to 234 mm.
* Then modelled as ONE square shroud. That was wrong: the aircraft has four individual
  131 mm ducts. The single-shroud model happened to give the same half-extent (0.150 m)
  so the Nav2 numbers were right by accident, but it reported a 3.8 mm "tip clearance to
  the duct wall" that does not exist. The real figure is a 2.0 mm per-prop gap.

Both are the same lesson: a number that is plausible is not a number that is checked.

UNITS
-----
Millimetres throughout, because that is how airframes, props and ducts are sold.
Anything named `_m` returns metres.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

INCH_MM = 25.4

# Per-prop tip gap as a fraction of prop diameter, and the thrust penalty measured for
# each. Source: DJI's ducted-propeller patent tests (US20170217303A1), which is the only
# public curve of its kind and the one every ducted-microdrone design cites.
#
#   gap 0.3 % of diameter -> ~3 % thrust loss   (a well-designed duct)
#   gap 3.8 % of diameter -> ~16 % thrust loss  (the duct starts to block, not shroud)
#
# Between and beyond these the curve is interpolated/extrapolated, which is stated here
# rather than buried, because an interpolated number is an estimate and must be read as
# one. The point of the check is not the third significant figure: it is that a 2 mm gap
# is ~5x tighter than a well-designed duct and that this shows up as minutes of flight.
GAP_GOOD_FRAC = 0.003
GAP_GOOD_LOSS = 0.03
GAP_BAD_FRAC = 0.038
GAP_BAD_LOSS = 0.16


@dataclass(frozen=True)
class Airframe:
    """Everything about the physical envelope. Construct with `AIRFRAME`."""

    # --- drive train -------------------------------------------------------
    motor_diagonal_mm: float          # motor centre to opposite motor centre
    prop_diameter_mm: float           # one prop, tip to tip

    # --- enclosure ---------------------------------------------------------
    # Total width of the aircraft in plan view, duct walls included.
    overall_mm: float
    # Inner diameter of the shroud around each prop. Each prop gets its own round duct.
    duct_bore_mm: float

    # --- vertical ----------------------------------------------------------
    # Distance from the CoM to the LIDAR scan plane. The LIDAR is mast-mounted above
    # the deck; this is the number the TF tree and the self-filter both depend on.
    lidar_height_m: float

    # --- measured from the CAD (NIDAR Drone/Drone V.4.stl) -----------------
    # These are not design choices, they are what the printed parts are. They live here
    # so the TF tree can be checked against them instead of being guessed, which is
    # exactly how rplidar_link ended up 1.6 mm inside the electronics box.
    #
    # Datum: the deck that the ducts and the electronics box bolt to. All Z below is
    # relative to that deck, in millimetres.
    # The honeycomb box body ends at CAD Z 64; the cap (radax box cap.stl) tops out at
    # CAD Z 66.4. So the box+cap stack is 36.4 mm above the deck.
    box_top_mm: float = 36.4

    # The camera mount bracket, in FRONT of the box at CAD Y +46.4..+56.0, top
    # Z 83.4. (Called "rear" in an earlier revision because +Y was assumed to be aft;
    # the camera is at +Y, so +Y is FORWARD. See `forward_axis`.)
    camera_bracket_top_mm: float = 53.4
    camera_bracket_y_mm: float = 51.0

    # The C1's scan window above its own base. MEASURED from Final Drone Assembly.stl:
    # the tower spans CAD Z 66.35..107.65 (41.30 mm, matching the 41.3 mm datasheet),
    # and its aperture lip -- the band that steps out to the widest radius, which is the
    # window the beam leaves through -- is at CAD Z 89.2..89.6, i.e. 23.05 mm above the
    # base. Do not read this off the busiest band: the mounting flange at Z 68 has ten
    # times the surface of the window and sits 21 mm lower.
    c1_scan_above_base_mm: float = 23.05
    box_footprint_mm: float = 91.0  # box width (X); it is 97.0 deep in Y

    # The LIDAR does NOT sit on top of the honeycomb box and it is not on a rear
    # bracket. It mounts on `radax box cap.stl`, a 58 x 94 x 4.4 mm plate that sits
    # ABOVE the receiver, ON THE CENTRELINE, whose top face is 36.4 mm above the deck
    # (CAD Z 66.4). The cap carries a central hole and four bolt holes at
    # (+-21.0, +-21.0) -- a 42 x 42 mm pattern -- which is the LIDAR's mount.
    #
    # The 83.4 mm "top" of radax box.stl is NOT the box: it is a bracket at CAD
    # Y +46.4..+56.0, i.e. 46-56 mm BEHIND the centreline. Reading it as the LIDAR
    # mount put the frame 51 mm off in Y and on the wrong structure entirely.
    lidar_mount_x_mm: float = 0.0
    lidar_mount_y_mm: float = 0.0        # centreline, on the cap
    lidar_mount_z_mm: float = 36.4       # cap top face, above the deck
    lidar_bolt_pattern_mm: float = 42.0  # 4 holes at +-21.0 (1.65 in)

    # The OAK-D Lite is bolted to a bracket on the FRONT of the box, flat, no tilt.
    # MEASURED from Final Drone Assembly.stl, where it is modelled:
    #   X -45.50..45.68 (91.18)   Y +55.96..+73.90 (17.95)   Z +55.40..+83.80 (28.40)
    # which matches the OAK-D Lite's 91 x 17.5 x 28 mm to within 0.5 mm. Its 91 x 28 mm
    # optical face is at Y +73.90 and points along +Y.
    oakd_mount_z_mm: float = 39.6        # body centre, above the deck
    oakd_forward_mm: float = 73.9        # optical face, forward of the centre
    oakd_depth_mm: float = 17.5
    oakd_tilt_deg: float = 0.0           # measured flat: no tilt in the CAD

    # Which CAD axis is forward. The camera is at CAD +Y, so +Y is forward and
    # base_link +X maps to CAD +Y. An earlier revision assumed -Y and put every
    # forward offset on the wrong side of the aircraft.
    forward_axis: str = "+Y"

    # DUCT-1.stl spans CAD Z -3..+40; the deck the box bolts to is CAD Z +30. So the
    # rims stand 10 mm PROUD of the deck, not level with it.
    duct_rim_above_deck_mm: float = 10.0
    # Signed the same way as every other height in this file and in measurements.json:
    # relative to the deck, positive up. So the underside of the duct is NEGATIVE.
    duct_bottom_below_deck_mm: float = -33.0

    # --- derived: drive train ----------------------------------------------
    @property
    def adjacent_motor_mm(self) -> float:
        """Centre-to-centre distance between two motors on the same side.

        Four motors on a square: the diagonal is L, so the side is L/sqrt(2).
        """
        return self.motor_diagonal_mm / math.sqrt(2.0)

    @property
    def motor_offset_mm(self) -> float:
        """Per-axis offset of a motor from the centre (the `rotor_*` frame position)."""
        return self.adjacent_motor_mm / 2.0

    @property
    def prop_radius_mm(self) -> float:
        return self.prop_diameter_mm / 2.0

    @property
    def prop_tip_clearance_mm(self) -> float:
        """Gap between ADJACENT prop tips at their closest approach.

        Independent of any duct: two discs that overlap in plan view hit each other
        whatever is wrapped around them.
        """
        return self.adjacent_motor_mm - self.prop_diameter_mm

    @property
    def prop_disc_radius_m(self) -> float:
        """Radius from the airframe centre to the outermost prop tip.

        The motor sits `L/2` from the centre along its radial axis; the disc adds `D/2`.
        """
        return (self.motor_diagonal_mm + self.prop_diameter_mm) / 2000.0

    @property
    def prop_envelope_mm(self) -> float:
        """Width of the square that bounds all four prop discs (ignoring the duct)."""
        return self.adjacent_motor_mm + self.prop_diameter_mm

    # --- derived: enclosure ------------------------------------------------
    @property
    def duct_tip_gap_mm(self) -> float:
        """Clearance between a prop tip and its OWN duct wall, all round.

        This is the number the tip-vortex interference depends on.
        """
        return (self.duct_bore_mm - self.prop_diameter_mm) / 2.0

    @property
    def duct_tip_gap_frac(self) -> float:
        return self.duct_tip_gap_mm / self.prop_diameter_mm

    @property
    def duct_envelope_mm(self) -> float:
        """Width of the square that bounds the outer surface of the four ducts.

        Each duct is a circle of diameter `B` centred on a motor, so its outermost point
        is `motor_offset + B/2` from the centre along X and Y.
        """
        return 2.0 * (self.motor_offset_mm + self.duct_bore_mm / 2.0)

    @property
    def duct_wall_mm(self) -> float:
        """Wall thickness at the outermost point, per side.

        `overall/2` is where the outer surface is stated to be; the bore surface is
        `motor_offset + B/2` out. The difference is the material.
        """
        return (self.overall_mm - self.duct_envelope_mm) / 2.0

    @property
    def duct_clearance_between_mm(self) -> float:
        """Gap between two adjacent duct bores.

        Negative means the bores intersect: the four ducts would merge into one shroud,
        which is a different aircraft from the one specified.
        """
        return self.adjacent_motor_mm - self.duct_bore_mm

    @property
    def tip_gap_thrust_loss(self) -> float:
        """Estimated thrust loss from the tip gap, as a fraction.

        Linear interpolation between two measured points (see the constants at the top).
        An estimate, not a measurement: it exists to turn "2 mm sounds fine" into
        "2 mm costs you a couple of minutes of flight".
        """
        f = self.duct_tip_gap_frac
        if f <= 0.0:
            return 1.0                     # the duct is the prop
        if f <= GAP_GOOD_FRAC:
            return GAP_GOOD_LOSS
        if f <= GAP_BAD_FRAC:
            t = (f - GAP_GOOD_FRAC) / (GAP_BAD_FRAC - GAP_GOOD_FRAC)
            return GAP_GOOD_LOSS + t * (GAP_BAD_LOSS - GAP_GOOD_LOSS)
        return GAP_BAD_LOSS                # beyond here the duct blocks rather than shrouds

    # --- derived: consumers ------------------------------------------------
    @property
    def oakd_top_mm(self) -> float:
        """Top of the camera body above the deck. Measured: body is 28.4 mm tall."""
        return self.oakd_mount_z_mm + self.oakd_body_height_mm / 2.0

    oakd_body_height_mm: float = 28.4

    @property
    def lidar_scan_height_mm(self) -> float:
        """Scan-plane height above the deck, derived from the mount rather than typed.

        Cap top (36.4) + the C1's scan window above its base. Deriving it means the
        number moves if the cap or the sensor changes, instead of silently disagreeing.
        """
        return self.lidar_mount_z_mm + self.c1_scan_above_base_mm

    @property
    def half_extent_m(self) -> float:
        """Half-width of the aircraft in plan view.

        The outermost surface is the duct, at `overall_mm/2`. This is what Nav2's
        footprint and the landing controller's pad test want: `x + half_extent <=
        pad_radius` is the "everything is over the pad" condition.
        """
        return self.overall_mm / 2000.0

    @property
    def wash_margin_m(self) -> float:
        """Downwash and mounting margin added outside the physical envelope.

        The LIDAR is mounted *on* the airframe, so it sees the deck, the standoffs and
        the prop wash. This covers what the plan-view envelope does not: the wash cone
        flares wider than the disc at low altitude.
        """
        return 0.15

    @property
    def self_filter_radius_m(self) -> float:
        """Anything closer than this to the LIDAR is the aircraft itself."""
        return self.half_extent_m + self.wash_margin_m

    # --- the checks --------------------------------------------------------
    @property
    def problems(self) -> list[str]:
        """Ways this airframe CONTRADICTS itself. These stop the build.

        A contradiction is structural: parts that cannot be assembled, or a dimension
        that cannot exist. It is not a margin.
        """
        return [msg for msg, fatal in self._findings() if fatal]

    @property
    def warnings(self) -> list[str]:
        """Margins worth knowing about that do not make the aircraft unbuildable.

        Kept separate from `problems` on purpose. Lumping "a 2 mm gap costs you thrust"
        in with "the props foul the duct" makes the error list useless -- a list that is
        never empty is a list nobody reads.
        """
        return [msg for msg, fatal in self._findings() if not fatal]

    def _findings(self) -> list[tuple[str, bool]]:
        out: list[tuple[str, bool]] = []

        # --- props against each other ---
        if self.prop_tip_clearance_mm <= 0.0:
            out.append((
                f"props collide: {self.prop_diameter_mm:.1f} mm props on "
                f"{self.adjacent_motor_mm:.1f} mm adjacent centres leaves "
                f"{self.prop_tip_clearance_mm:.1f} mm between adjacent tips (need > 0)",
                True))

        # --- props against their own duct ---
        if self.duct_bore_mm <= self.prop_diameter_mm:
            out.append((
                f"props foul their own duct: a {self.duct_bore_mm:.0f} mm bore cannot "
                f"contain a {self.prop_diameter_mm:.0f} mm prop "
                f"({self.duct_tip_gap_mm:.1f} mm gap)", True))

        # --- the four ducts against each other ---
        if self.duct_clearance_between_mm < 0.0:
            out.append((
                f"adjacent duct bores overlap by "
                f"{-self.duct_clearance_between_mm:.1f} mm: four "
                f"{self.duct_bore_mm:.0f} mm ducts on {self.adjacent_motor_mm:.1f} mm "
                f"centres merge into a single shroud, which is a different airframe "
                f"(and would need a round shroud of >= "
                f"{2 * self.prop_disc_radius_m * 1000.0:.0f} mm)", True))

        # --- the ducts inside the stated overall size ---
        if self.duct_envelope_mm > self.overall_mm:
            out.append((
                f"ducts do not fit: the four bores need a "
                f"{self.duct_envelope_mm:.1f} mm overall width but the aircraft is "
                f"stated at {self.overall_mm:.0f} mm "
                f"({self.duct_wall_mm:.1f} mm per side)", True))
        elif self.duct_wall_mm < 1.0:
            out.append((
                f"duct wall is {self.duct_wall_mm:.1f} mm at the outermost point: under "
                f"1 mm will not survive a landing on the duct, even at this scale", False))

        # --- the LIDAR must see over its own aircraft ---
        # The LIDAR sits on the cap, centrally, above the honeycomb box. The scan plane
        # has to clear the box top or the box shadows a forward wedge of every scan --
        # and that wedge rotates with the aircraft, which reads as a rotating map.
        scan_mm = self.lidar_scan_height_mm
        # The two things that sit just under the scan plane: the camera (top 53.8) and
        # its bracket (53.4). Both must stay below it or they shadow a forward wedge
        # that rotates with the aircraft.
        for name, top in (("OAK-D Lite", self.oakd_top_mm),
                          ("camera bracket", self.camera_bracket_top_mm)):
            if scan_mm <= top:
                out.append((
                    f"LIDAR scan plane at {scan_mm:.1f} mm does not clear the {name} "
                    f"({top:.1f} mm above the deck): it shadows a forward wedge of every "
                    f"scan, and the wedge rotates with the aircraft", True))
            elif scan_mm - top < 3.0:
                out.append((
                    f"only {scan_mm - top:.1f} mm between the scan plane and the top of "
                    f"the {name}: any nose-down pitch puts it back in the scan", False))
        if scan_mm <= self.box_top_mm:
            out.append((
                f"LIDAR scan plane at {scan_mm:.1f} mm is not above the honeycomb box "
                f"({self.box_top_mm:.1f} mm): the box shadows a forward wedge of every "
                f"scan, and the wedge rotates with the aircraft", True))
        elif scan_mm < self.box_top_mm + 10.0:
            out.append((
                f"LIDAR scan plane is only {scan_mm - self.box_top_mm:.1f} mm above the "
                f"box top: the beam has to clear the box edge, and any nose-down pitch "
                f"puts the box back in the scan", False))

        # The duct rims stand above the deck, so "above the deck" is not enough -- the
        # scan plane has to clear the rims too.
        if scan_mm < self.duct_rim_above_deck_mm:
            out.append((
                f"LIDAR scan plane at {scan_mm:.1f} mm is below the duct rims "
                f"({self.duct_rim_above_deck_mm:.1f} mm above the deck): the ducts "
                f"would occlude a large part of every scan", True))

        # --- the gap that costs thrust ---
        # 2 mm on a 127 mm prop is 1.6 % of diameter: ~5x tighter than a well-designed
        # duct (0.3 %) and well short of the 3.8 % at which the duct blocks rather than
        # shrouds. Published figures put that at ~8 % thrust loss.
        if self.duct_tip_gap_mm > 0.0:
            loss = self.tip_gap_thrust_loss
            if loss > 0.05:
                out.append((
                    f"per-prop tip gap is {self.duct_tip_gap_mm:.1f} mm "
                    f"({self.duct_tip_gap_frac * 100:.1f} % of prop diameter); the "
                    f"published duct curve puts that at ~{loss * 100:.0f} % thrust loss "
                    f"(0.3 % of diameter gives ~3 %, 3.8 % gives ~16 %). On this build "
                    f"that is roughly {loss * 17:.1f} min of a 17 min flight. Flyable "
                    f"— this is a performance cost, not a fault", False))

        return out

    @property
    def ok(self) -> bool:
        """True when nothing structural is wrong (warnings are allowed)."""
        return not self.problems


# The build as specified by the operator on 2026-12-06.
#
# These four numbers are the ones that were *stated*. Everything else is derived, so if a
# stated number changes, every consumer changes with it.
AIRFRAME = Airframe(
    motor_diagonal_mm=234.0,   # "motor to motor is 234 mm in diagonal"
    prop_diameter_mm=127.0,    # 5 inch
    overall_mm=300.0,          # "total drone size with protective duct is 300 x 300 mm"
    duct_bore_mm=131.0,        # "duct inner diameter is 131 mm" -> 2 mm each side
    # Scan-plane height above the deck. The mount plate is Z +70.1..+83.4 in CAD, where
    # the deck is Z +30, so the plate spans 40.1..53.4 mm above the deck and the C1's
    # scan plane sits ~75 mm up (plate top + the C1's housing to its optical centre).
    # Above the 53.4 mm box top by ~22 mm: enough to see over the box.
    lidar_height_m=0.0594,
)


def geometry_report() -> str:
    """Human-readable summary, for the gate and for `python3 tools/roxx_airframe.py`."""
    a = AIRFRAME
    lines = [
        f"motor diagonal          {a.motor_diagonal_mm:8.1f} mm",
        f"adjacent motor centres  {a.adjacent_motor_mm:8.1f} mm",
        f"motor offset per axis   {a.motor_offset_mm:8.1f} mm",
        f"prop diameter           {a.prop_diameter_mm:8.1f} mm "
        f"({a.prop_diameter_mm / INCH_MM:.2f} in)",
        f"adjacent tip clearance  {a.prop_tip_clearance_mm:8.1f} mm",
        f"duct bore (per prop)    {a.duct_bore_mm:8.1f} mm",
        f"per-prop tip gap        {a.duct_tip_gap_mm:8.1f} mm "
        f"({a.duct_tip_gap_frac * 100:.1f} % of diameter)",
        f"duct bore envelope      {a.duct_envelope_mm:8.1f} mm",
        f"overall envelope        {a.overall_mm:8.1f} mm",
        f"duct wall (per side)    {a.duct_wall_mm:8.1f} mm",
        f"bore gap between ducts  {a.duct_clearance_between_mm:8.1f} mm",
        f"est. thrust loss        {a.tip_gap_thrust_loss * 100:7.0f} %  (interpolated)",
        f"electronics box top     {a.box_top_mm:8.1f} mm  (above the deck)",
        f"LIDAR scan plane       {a.lidar_scan_height_mm:8.1f} mm  "
        f"(cap + {a.c1_scan_above_base_mm:.2f} mm, MEASURED aperture lip)",
        f"camera top             {a.oakd_top_mm:8.1f} mm  "
        f"({a.lidar_scan_height_mm - a.oakd_top_mm:+.1f} mm vs scan)",
        f"LIDAR mount            cap top {a.lidar_mount_z_mm:.1f} mm above deck, "
        f"centreline, {a.lidar_bolt_pattern_mm:.0f} mm bolt pattern",
        f"OAK-D optical face     {a.oakd_forward_mm:.1f} mm fwd, tilt {a.oakd_tilt_deg:.0f} deg",
        f"half extent             {a.half_extent_m * 1000.0:8.1f} mm",
        f"self-filter radius      {a.self_filter_radius_m * 1000.0:8.1f} mm",
    ]
    if a.warnings:
        lines.append("")
        lines += [f"WARN: {w}" for w in a.warnings]
    if a.problems:
        lines.append("")
        lines += [f"PROBLEM: {p}" for p in a.problems]
    return "\n".join(lines)


if __name__ == "__main__":
    print(geometry_report())
