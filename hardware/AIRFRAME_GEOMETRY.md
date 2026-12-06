# Airframe geometry: resolved

**Status: resolved 2026-12-06.** The build closes. One thrust-performance warning remains
and is quantified below; it does not block the build.

`tools/roxx_airframe.py` is the single source of truth for the airframe dimensions, and
`tools/test_airframe.py` checks that every derived constant in the stack (Nav2 footprint,
inflation radius, landing half-extent, LIDAR self-filter, rotor frames) agrees with it.

```
$ python3 tools/roxx_airframe.py
motor diagonal             234.0 mm
adjacent motor centres     165.5 mm
motor offset per axis       82.7 mm
prop diameter              127.0 mm (5.00 in)
adjacent tip clearance      38.5 mm
duct bore (per prop)       131.0 mm
per-prop tip gap             2.0 mm (1.6 % of diameter)
duct bore envelope         296.5 mm
overall envelope           300.0 mm
duct wall (per side)         1.8 mm
bore gap between ducts      34.5 mm
est. thrust loss              8 %  (interpolated)
half extent                150.0 mm
self-filter radius         300.0 mm

WARN: per-prop tip gap is 2.0 mm (1.6 % of prop diameter); the published duct curve
puts that at ~8 % thrust loss ...
```

## The constraints, and how they agree

| Constraint | Value | Source |
|---|---|---|
| Overall size including ducting | 300 × 300 mm | operator |
| Motor-to-motor, diagonal | 234 mm | operator |
| Prop size | 5 in (127 mm) | operator |
| Duct inner diameter, per prop | **131 mm** | operator |

The airframe has **four individual ducts**, one per prop — not a single shroud. Each duct
is a circle of 131 mm bore centred on a motor, so its outermost point is
`motor_offset + bore/2 = 82.7 + 65.5 = 148.2 mm` from the centre, and the four of them
need a **296.5 mm** envelope against the stated 300 mm:

```
duct wall at the outermost point = (300 - 296.5) / 2 = 1.8 mm per side
```

The bores do not touch: adjacent motors are 165.5 mm apart and the bores are 131 mm, so
there is **34.5 mm** of material between them. Adjacent *prop tips* clear by 38.5 mm.

## The warning: a 2 mm tip gap costs thrust

For a ducted prop, **a tighter tip gap is better** — the duct is acting as a shroud, and
the shroud is where the ducted design gets its efficiency. The published curve (DJI's
ducted-propeller patent tests, the one every ducted-microdrone design cites):

| Tip gap, % of diameter | Thrust loss |
|---|---|
| 0.3 % | ~3 % |
| 3.8 % | ~16 % |

This build's 2 mm gap is **1.6 % of diameter**, which interpolates to **~8 % thrust loss**
— about **1.3 minutes of a 17 minute flight**. It is a performance cost, not a fault: the
aircraft flies.

It is a `warning` rather than a `problem` because the two lists mean different things.
`problems` are contradictions that stop the build; `warnings` are margins. A list that is
never empty is a list nobody reads.

**If the thrust loss turns out to matter on the bench**, the lever is the bore: 129 mm
(1 mm gap, 0.8 %) would cut the loss roughly in half, and it still fits the 1.8 mm wall
budget — 129 mm bores need a 294.5 mm envelope, leaving 2.8 mm of wall.

## Two modelling errors this build shook out

Both were caught by the module, and both are recorded because they are the reason it
exists.

**1. The first diagonal was wrong.** The build was first stated as a **260 mm** diagonal.
5 in props on that need a 310.8 mm envelope — 10.8 mm of overhang beyond the 300 mm duct.
Corrected to 234 mm, which closed it.

**2. The duct was modelled as one square shroud, and the tip-gap direction was
backwards.** The first model treated "tip clearance to the duct wall" as a safety
margin — *more is better*. That is backwards for a ducted prop: more gap means the duct
has stopped shrouding and is just blocking flow. It also computed the gap against a
notional outer wall rather than the actual 131 mm bore, and it derived `prop_disc_radius`
as `hypot(L/2, L/2) + D/2`, which is an axis-aligned bounding box dressed up as a radius.

The corrected model measures `(bore − D)/2`, gets the direction right, and reports the
thrust cost. The test that caught the direction error is
`test_thrust_loss_increases_with_tip_gap` — it asserts monotonicity, so if the physics is
inverted again the suite fails instead of quietly producing a plausible number.

## What the software consumes

* Nav2 footprint half-extent: **0.150 m** (both costmaps)
* `inflation_radius`: **0.30 m** (half-extent + 0.15 m clearance)
* `airframe_half_extent_m` in the landing controller: **0.150 m** → 0.155 m of allowed
  offset onto the 0.61 m pad
* `self_filter_radius_m`: **0.30 m** (half-extent + 0.15 m wash margin)
* URDF rotor frames: the motor offset, `L/(2√2)` = **82.7 mm** per axis — previously they
  sat at `half_extent`, i.e. the duct wall, which is not where a motor is

## Second finding: the pack does not cover the mission cap

Not a geometry issue, but found by the same re-spec and recorded here because both are
"the build is not what the documents assumed":

The 6S1P 5000 mAh pack is 108 Wh. At 80 % usable and a 180–300 W draw that is
**17–29 min (1020–1740 s)**; the competition cap is 1800 s. `tools/check_bom.py` prints the
range and warns. The planning number for this aircraft is the **900 s fast-completion
target**, and `docs/endurance_30min_test_plan.md` now states that instead of the cap.

Note that the 8 % duct thrust loss above feeds directly into this: it is not a separate
problem, it is a further ~1.3 min off an endurance figure that is already short.
