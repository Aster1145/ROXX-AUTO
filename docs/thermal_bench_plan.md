# Thermal bench plan — Raspberry Pi 5 (8 GB)

The Pi 5 throttles at **80 °C (soft)** and **85 °C (hard)**. In a sealed acrylic enclosure
in a 30 °C hangar, the difference between "runs the mission" and "drops to 1.5 GHz halfway
through" is airflow, not heatsink mass.

`roxx_bringup/config/pi5_cpu_affinity.yaml` records the load budget: Cartographer ~38 % of
a core, the OAK-D host side ~55 %, YOLO on the VPU ~2 %, Nav2 ~30 %, GTSAM ~12 %. That is
~137 % of one core spread over four, which is comfortable *thermally* only if the
sustained (not burst) frequency holds.

## Pass criteria

| Condition | Criterion |
|---|---|
| 30 min at 25 °C ambient, mission workload | any core < 80 °C, no throttle event in `vcgencmd get_throttled` |
| 30 min at 30 °C ambient | same |
| 10 min with the enclosure closed and no fan | record the number even if it fails; this is the "fan died" case |
| After a throttle event | the node that noticed must have **logged** it, not degraded silently |

`throttled` bit meanings: bit 0 under-voltage now, bit 1 arm frequency capped, bit 2
currently throttled, bit 3 soft temperature limit; bits 16–19 are the sticky "has occurred"
versions. Record the raw hex, not a summary.

## Procedure

1. Flash a fresh image, apply the same CPU affinity as the flight configuration
   (`taskset` masks from `full_mission.launch.py`, not a hand-typed equivalent — the launch
   file is the artefact, and testing a different mapping tests nothing).
2. Run the mission against the simulator for 30 min (real sensor drivers need the airframe;
   the *host-side* load is what heats the SoC, and the sim exercises the same nodes).
3. Sample at 1 Hz, for 30 min:
   * `vcgencmd measure_temp`, `vcgencmd get_throttled`, `vcgencmd measure_clock arm`
   * `cat /sys/class/thermal/thermal_zone0/temp`
   * per-process CPU from `pidstat -p ALL 1`
4. Close the enclosure, run 10 min, record. This is the failure mode nobody tests and
   everybody flies with.

## Mitigations, in the order they should be tried

1. **Airflow.** A 5 V 30 mm fan on the enclosure's intake, filtered. Cheapest, biggest
   effect, and it fails visibly (the fan stops).
2. **Thermal pad to the frame.** Only if the frame is aluminium; a carbon frame is an
   insulator and a pad to it makes things worse.
3. **Reduce OAK-D cloud density**, not frame rate. `cloud_stride 4 → 6` cuts host-side
   projection cost with no loss of detection rate. Dropping to 10 fps costs detections at
   0.45 m/s, which costs survivor points.
4. **Do not** raise the soft limit with `temp_soft_limit`. The throttle is protecting the
   mission from a brownout that would look like a sensor failure.

## Recording

`docs/reports/thermal.md`: ambient, enclosure state, min/max temp per core, throttled hex at
start and end, and the clock frequency at minutes 5/15/25.
