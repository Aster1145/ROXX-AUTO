# 30-minute endurance test plan

The mission cap is **1800 s**. The scored run is expected to be under 900 s for the
fast-completion bonus.

**This aircraft cannot fly the 1800 s cap.** The 6S1P 5000 mAh pack is 108 Wh; at 80 %
usable and a 180–300 W draw it gives **17–29 min (1020–1740 s)**. The cap is a competition
rule, not a property of the airframe, and pretending otherwise would make this document a
wish rather than a test plan. `tools/check_bom.py` prints the number and warns when it
falls short, so the shortfall is visible on every gate run rather than discovered at
T+28:00.

| Draw | Endurance | Reaches 900 s bonus? | Reaches 1800 s cap? |
|---|---|---|---|
| 300 W (hover-ish, pessimistic) | 17 min | no | no |
| 240 W | 22 min | yes, +7 min reserve | no |
| 180 W (slow forward, optimistic) | 29 min | yes, +14 min reserve | no |

**The planning number is 900 s, not 1800 s.** The mission is built for the fast-completion
bonus, and the safe-completion requirement is served by *returning early*, not by carrying a
bigger pack: every gram of pack is a gram of hover power. If a 30 min mission becomes a hard
requirement, the pack has to grow and the whole BOM budget re-opens — which is why this is
stated as a constraint at the top of the document rather than buried in a table.

## Pass criterion

| Time | Battery (6S, 21.6 V nominal) | Pass if |
|---|---|---|
| 0 min | 100 % | ≥ 25.2 V at rest |
| 10 min | — | ≥ 22.5 V under load |
| 20 min | — | ≥ 21.6 V under load |
| 25 min | — | ≥ **32 %** (RTH) with the return leg still flyable |
| end | battery | ≥ **22 %** (the `land_in_place` threshold is 22 %, RTH is 32 %) |
| end | motor temp | < 70 °C at the bell |
| end | Q6A | < 80 °C sustained (see thermal plan — the Q6A draws 4–5x what the Pi did) |

The watchdog commands RTH at 32 %, so a pack that reaches 22 % at the end of the profile
leaves *no* margin for the return leg. The real pass criterion is therefore: **RTH must fire
with the aircraft still able to fly home**, and the 22 % row is the abort floor. The
measured endurance from this profile is the number that goes in
`docs/reports/TEMPLATE_flight_report.md` under predicted-vs-measured.

## Profile

Hover is the wrong test: hover draws more current than slow forward flight, and the mission
is 80 % slow forward flight. Use the mission's own profile:

* the profile below at 0.75 m AGL, 0.45 m/s, with a turn every 20 s
* one 20 s hover at 10 min and one at 25 min (the mission's ALIGN settle is 4 s; a hover
  long enough to expose a thermal problem is what matters)
* payload as flown: duct, camera, Q6A, radio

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
  the Q6A's thermal problem is its 24 W package inside a dust-free but unventilated
  shell, not the heatsink.
