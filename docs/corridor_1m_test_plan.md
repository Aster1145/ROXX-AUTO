# 1.0 m corridor test plan

The scored arena's corridors are at least 1.0 m. The drone, with its protective duct, has
an airframe half-extent of **0.15 m** (300 mm overall), so the geometric clearance on the
centre line is 0.35 m per side. Nav2's inflation radius is **0.30 m** — deliberately larger
than the airframe, so that a plan which *fits* is not automatically a plan that *flew*.

That 0.15 m of conservatism is the whole point of this test.

The four ducts are the widest thing in plan view: 131 mm bores on 165.5 mm centres need a
296.5 mm envelope against the stated 300 mm, leaving a 1.8 mm wall. Each prop turns with a
**2.0 mm tip gap to its own duct** (1.6 % of diameter), which is tighter than a
well-designed shroud (0.3 %) and carries an estimated ~8 % thrust cost — see
`hardware/AIRFRAME_GEOMETRY.md`.

That gap also changes the airflow at a wall, which is exactly what this corridor test
measures: in a 1.0 m gap the duct is closer to both walls than the un-ducted aircraft
would be, and the wash has less room to spread. This test is where a real thrust or wash
problem in a confined space shows up first. If the costmap under-inflates,
the drone clips a wall on the inside of a turn; if it over-inflates, the corridor becomes
unnavigable and the mission silently loses rooms.

## Setup

* Two parallel walls, 1.00 m apart at the faces, 2.44 m tall, at least 3 m long.
* Marker tape on the floor at the centre line and at ±0.40 m, so the deviation is
  measurable from video without instrumentation.
* Survey altitude 0.75 m (the mission's `survey_altitude_m`).
* Prop guards **fitted**: a guard changes both the width and the airflow near a wall.

## Procedure

Five passes in each direction, twenty total:

1. Straight pass at 0.45 m/s (Nav2's `vx_max`). Pass if no contact and the centre-line
   deviation stays within ±0.10 m.
2. Straight pass at 0.25 m/s. Same criterion: slow flight is *not* more forgiving, because
   the MPPI horizon covers less distance and the controller can oscillate.
3. A 90° turn inside the corridor. The failure here is the local costmap's 4 m roll —
   measure the minimum wall clearance during the turn.
4. Entry through a 1.0 m doorway from a 2 × 2 m room, i.e. the drone must turn *before* it
   can see out. Pass if it does not stop for more than 3 s and does not contact.
5. A pass with the LIDAR deliberately partially occluded (a piece of tape over 30° of the
   scan window) to confirm `min_confidence 0.35` degrades the estimate instead of feeding
   the planner a wrong wall.

## Numbers to record

| Pass | speed | min clearance (m) | stop time (s) | contact (Y/N) |
|---|---|---|---|---|
| 1–5 | 0.45 | | | |
| 6–10 | 0.25 | | | |
| 11–15 | turn | | | |
| 16–20 | doorway | | | |

## What a failure means

* **Contact on the outside of a turn** → the footprint in `nav2_params.yaml` is smaller than
  the airframe. Fix the footprint, not the inflation: inflation is a safety margin, the
  footprint is a measurement.
* **Corridor reported impassable** → check `inflation_radius` against the *measured* gap.
  If the gap really is 1.00 m and inflation is 0.35, the costmap is inflating both sides
  from a single cell and the corridor's free width is 0.30 m — flyable, and the planner
  should find it. If it does not, the global costmap's 0.10 m resolution is the suspect.
* **Stop for > 3 s at the doorway** → the planner is waiting for the sensor to see through
  a gap it cannot see through. That is what `frontier_explore.xml`'s recovery branch is for.
