# Airframe geometry: resolved

**Status: resolved 2026-12-06.** The build closes in a square duct. One thrust-margin
warning remains and is recorded below; it does not block the build.

`tools/roxx_airframe.py` is the single source of truth for the airframe dimensions, and
`tools/test_airframe.py` checks that every derived constant in the stack (Nav2 footprint,
inflation radius, landing half-extent, LIDAR self-filter, rotor frames) agrees with it.

```
$ python3 tools/roxx_airframe.py
motor diagonal           234.0 mm
adjacent centres         165.5 mm
prop diameter            127.0 mm (5.00 in)
prop tip clearance        38.5 mm
prop envelope            292.5 mm
duct (square)            300.0 mm
half extent              150.0 mm
self-filter radius       300.0 mm

WARN: tip clearance to the square duct wall is 3.8 mm, under the ~5 mm at which the
wall starts to interfere with the tip vortex. Flyable; expect a small thrust penalty.
A square duct needs >= 292.5 mm side
```

## The constraints, and how they now agree

| Constraint | Value | Source |
|---|---|---|
| Overall size including the protective duct | 300 × 300 mm | operator |
| Motor-to-motor, diagonal | **234 mm** | operator, corrected from 260 mm |
| Prop size | 5 in (127 mm) | operator |

For four motors on a square whose diagonal is `L`, adjacent centres are `L/√2` =
**165.5 mm**. Each prop disc extends `D/2` from its motor, so the tightest bounding box
across all four discs is

```
prop envelope = L/√2 + D = 165.5 + 127 = 292.5 mm   <   300 mm duct   ✓
```

7.5 mm of margin, **3.8 mm per side**. Adjacent props clear each other by 38.5 mm.

## What the first pass got wrong, and why it was worth catching

The build was first stated as a **260 mm** diagonal. That needs a 310.8 mm duct for 5 in
props — 10.8 mm of overhang, each tip 5.4 mm proud of the wall. The check in
`roxx_airframe.py` reported it rather than rounding it away, and correcting the diagonal to
234 mm closed it. The check stays so the next dimension change is caught the same way.

## The remaining warning: 3.8 mm tip clearance

This is a **thrust** margin, not a collision. A duct that close to the prop tips
interferes with the tip vortex, which is where a small prop makes a disproportionate share
of its lift. Expect a few percent of thrust — which in this build is endurance, already the
tightest constraint (`docs/endurance_30min_test_plan.md`).

It is a `warning` and not a `problem` because the aircraft assembles and flies. The module
keeps the two lists separate deliberately: a list that is never empty is a list nobody
reads.

If the bench run shows more thrust loss than predicted, the options are a slightly larger
duct (~310 mm) or 4.8 in props, neither of which changes the 300 mm stated envelope much.

## Duct shape matters — do not build a round shroud

A prop disc is a **circle**. A square duct only has to contain the axis-aligned bounding
box, because the flat walls are the nearest surface and the corners are empty. A **round**
duct has to clear the disc in every direction, and the disc reaches its maximum along the
motor's radial axis:

```
disc radius from centre = (L + D)/2 = (234 + 127)/2 = 180.5 mm
-> a round duct needs >= 361.0 mm diameter
```

Same airframe, same props: **fits a 300 mm square duct, fouls a 300 mm round one by
30.5 mm.** `Airframe.duct_shape` therefore has no default that can be wrong silently — it
is a required decision in the model, and the check reports which surface it measured
against.

## What this resolves in the software

Unchanged by the 234 mm correction, because with a duct fitted the **duct** is the widest
thing in plan view and the duct is still 300 mm:

* Nav2 footprint half-extent: **0.150 m** (both costmaps)
* `inflation_radius`: **0.30 m** (half-extent + 0.15 m clearance)
* `airframe_half_extent_m` in the landing controller: **0.150 m** → 0.155 m of allowed
  offset onto the 0.61 m pad
* `self_filter_radius_m`: **0.30 m** (half-extent + 0.15 m wash margin)

Changed by it: the **rotor frames** in the URDF. They were previously placed at
`half_extent` (the duct wall), which is not where a motor is. They are now at the motor
offset, `L/(2√2)` = **82.7 mm** per axis.

## Second finding: the pack does not cover the mission cap

Not a geometry issue, but found by the same re-spec and recorded here because both are
"the build is not what the documents assumed":

The 6S1P 5000 mAh pack is 108 Wh. At 80 % usable and a 180–300 W draw that is
**17–29 min (1020–1740 s)**; the competition cap is 1800 s. `tools/check_bom.py` prints the
range and warns. The planning number for this aircraft is the **900 s fast-completion
target**, and `docs/endurance_30min_test_plan.md` now states that instead of the cap.
