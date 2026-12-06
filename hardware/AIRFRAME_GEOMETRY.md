# Airframe: open geometry discrepancy

**Status: unresolved. The build as specified on 2026-12-06 does not close.**

`tools/roxx_airframe.py` is the single source of truth for the airframe dimensions, and
`tools/test_airframe.py` checks that every derived constant in the stack (Nav2 footprint,
inflation radius, landing half-extent, LIDAR self-filter) agrees with it. Running it
reports:

```
$ python3 tools/roxx_airframe.py
motor diagonal           260.0 mm
adjacent centres         183.8 mm
prop diameter            127.0 mm (5.00 in)
prop tip clearance        56.8 mm
prop envelope            310.8 mm
duct                     300.0 mm
half extent              150.0 mm
self-filter radius       300.0 mm

PROBLEM: props overhang the duct: the prop envelope is 310.8 mm but the duct is only
300.0 mm, so each prop tip clears the duct wall by -5.4 mm (i.e. 10.8 mm proud in
total). Options: motor diagonal <= 244.7 mm, props <= 116.2 mm (4.57 in), or a
duct >= 310.8 mm
```

## How the numbers were derived

Three stated constraints, two free parameters:

| Stated | Value |
|---|---|
| Overall size including the protective duct | 300 × 300 mm |
| Motor-to-motor (diagonal) | 260 × 260 mm |
| Prop size | 5 in (127 mm) |

For four motors on a square whose diagonal is `L`, the centre-to-centre distance between
two *adjacent* motors is `L/√2` = **183.8 mm**. A prop's disc extends `D/2` from its motor,
so the tightest bounding box across all four prop discs is

```
prop envelope = L/√2 + D = 183.8 + 127 = 310.8 mm
```

which is **10.8 mm wider than the 300 mm duct**. Each prop tip sits 5.4 mm outside the
duct wall.

## The three ways out

Only one of these can be true; the choice belongs to whoever is holding the calipers, not
to the software.

1. **The duct is larger than 300 mm.** 310.8 mm minimum, and you would want ~5 mm of tip
   clearance per side for the tip vortex, so ~320 mm. Nothing else changes.
2. **The motor diagonal is smaller than 260 mm.** `L ≤ (300 − 127)·√2 = 244.7 mm`.
   At 244.7 mm the tips just touch the duct wall; 240 mm gives 3.3 mm per side.
3. **The props are smaller than 5 in.** `D ≤ 300 − 183.8 = 116.2 mm` = **4.57 in**.
   A 4.5 in prop (114.3 mm) fits with 2.9 mm to spare per side.

## Why this is a document and not a code change

The temptation is to pick the option that makes the test pass. That would be wrong here:
option 1 changes the aircraft's outer dimension (which the operator measured), option 2
changes the frame (which is bought), and option 3 changes thrust and therefore endurance
(which is already the tightest constraint in the build — see
`docs/endurance_30min_test_plan.md`).

Until the operator resolves it, `test_airframe.py` keeps the discrepancy visible: the
`problems` list is asserted to be non-empty while the props overhang the duct, so nobody
can quietly make it go away by loosening a threshold.

## What is *not* blocked by this

The duct conflict does not affect any of the software geometry, because with a duct fitted
the **duct** is the widest thing in plan view and the duct is 300 mm. So:

* Nav2 footprint half-extent: **0.150 m** (from the duct)
* `inflation_radius`: **0.30 m** (half-extent + 0.15 m clearance)
* `airframe_half_extent_m` in the landing controller: **0.150 m** → 0.155 m of allowed
  offset onto the 0.61 m pad
* `self_filter_radius_m`: **0.30 m** (half-extent + 0.15 m wash margin)

If the resolution is option 1 (a bigger duct), all four of those numbers move together,
which is exactly what `test_airframe.py` exists to enforce. If the resolution is option 2 or
3, they stay as they are.

## Second finding: the pack does not cover the mission cap

Not a geometry issue, but found by the same re-spec and recorded here because both are
"the build is not what the documents assumed":

The 6S1P 5000 mAh pack is 108 Wh. At 80 % usable and a 180–300 W draw that is
**17–29 min (1020–1740 s)**; the competition cap is 1800 s. `tools/check_bom.py` prints the
range and warns. The planning number for this aircraft is the **900 s fast-completion
target**, and `docs/endurance_30min_test_plan.md` now states that instead of the cap.
