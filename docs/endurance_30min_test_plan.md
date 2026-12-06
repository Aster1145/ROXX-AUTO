# 30-minute endurance test plan

The mission cap is **1800 s**. The scored run is expected to be under 900 s for the
fast-completion bonus. Endurance is tested at the *cap*, not the expectation: the bonus is
worth 25 points and running out of battery is worth −50 plus the airframe.

## Pass criterion

| Time | Battery (4S, 15.0 V nominal) | Pass if |
|---|---|---|
| 0 min | 100 % | ≥ 16.4 V at rest |
| 10 min | — | ≥ 15.2 V under load |
| 20 min | — | ≥ 14.6 V under load |
| 30 min | — | ≥ **22 %** (the `land_in_place` threshold is 22 %, RTH is 32 %) |
| 30 min | motor temp | < 70 °C at the bell |
| 30 min | Pi 5 | < 80 °C sustained (see thermal plan) |

The watchdog commands RTH at 32 %, so a pack that reaches 22 % at 30 min leaves *no*
margin for the return leg. The real pass criterion is therefore: **≥ 32 % at 30 min**, and
the 22 % row is the abort floor.

## Profile

Hover is the wrong test: hover draws more current than slow forward flight, and the mission
is 80 % slow forward flight. Use the mission's own profile:

* 30 min at 0.75 m AGL, 0.45 m/s, with a turn every 20 s
* one 20 s hover at 10 min and one at 25 min (the mission's ALIGN settle is 4 s; a hover
  long enough to expose a thermal problem is what matters)
* payload as flown: guards, camera, Pi, radio

## Procedure

1. Full charge to 16.8 V, balance to < 0.02 V spread. Record per-cell.
2. Run the profile. Log battery, voltage, current, all four motor temps and the Pi's
   thermal zone at 1 Hz.
3. **Land at 32 %** if the profile is still going — do not "just finish the run". The point
   of the test is to find the number, not to prove the pack.
4. Repeat with a second pack. Two packs are not statistical evidence, but one pack is a
   coincidence.

## What a failure looks like, and what it means

* **Voltage sag under load, recovered at rest** → internal resistance climbing. The pack is
  old; a sagging pack also makes the watchdog's 32 % threshold fire early under load,
  which costs the mission a return leg it did not need.
* **Battery warm to the touch after landing** → fine. **Hot** → the C-rate is marginal for
  the airframe; reduce AUW or accept a shorter mission.
* **Motor temp > 70 °C** → prop choice or timing; do not fly a 30 min profile until fixed.
* **Pi throttles** → see `thermal_bench_plan.md`. The fix is airflow, not a bigger heatsink:
  the Pi 5's thermal problem is the case, not the sink.
