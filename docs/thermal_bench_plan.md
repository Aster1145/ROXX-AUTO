# Thermal bench plan — Radxa Dragon Q6A (QCS6490)

The Q6A is a **12–24 W** board (Radxa specify ≥ 18 W for light use and ≥ 24 W for
full load) against the Pi 5's ~5–8 W. In a sealed shell inside a 2.44 m ceiling arena,
with no airflow except the props, it is the dominant thermal risk in the aircraft —
ahead of the ESCs and the OAK-D.

**Why this plan has fewer numbers than the Pi version did.** The Pi 5's throttle points
(80/85 °C, and `vcgencmd get_throttled` bit meanings) are documented by Raspberry Pi and
were a legitimate pass criterion. The QCS6490's trip points are not published in a form
that can be quoted, so the previous revision's numbers have been removed rather than
transposed onto a board they do not belong to. The *first task of this plan* is to
establish them. Until then `q6a_cpu_affinity.yaml` sets a conservative `warn_c: 80` and
`throttle_expected_c: 90` and marks them as unvalidated.

`roxx_bringup/config/q6a_cpu_affinity.yaml` records the load budget, carried over from the
Pi measurements and therefore an *estimate* for this board: Cartographer ~38 % of a core,
the OAK-D host side ~55 %, YOLO ~2 % (now on the Q6A's own NPU rather than the OAK-D's
Myriad X), Nav2 ~30 %, GTSAM ~12 %. That is ~137 % of one A78 core spread over the
tri-cluster — comfortable *thermally* only if the sustained (not burst) frequency holds.

## Pass criteria

| Condition | Criterion |
|---|---|
| 30 min at 25 °C ambient, mission workload | no thermal throttle event; record max SoC temp and the frequency each cluster actually held |
| 30 min at 30 °C ambient | same |
| 10 min with the enclosure closed and the fan stopped | record the number even if it fails; this is the "fan died" case |
| After a throttle event | the node that noticed must have **logged** it, not degraded silently |
| Supply | ≥ 11.6 V at the Q6A connector under full load. Undervoltage looks like thermal throttling in the logs and is diagnosed by the rail, not the temperature |

## Establishing the throttle points (do this first)

```bash
# 1. Sustained load with the props off, enclosure closed:
stress-ng --cpu 8 --timeout 30m &
# 2. Sample every 5 s for the whole run:
while sleep 5; do
  echo "$(date +%s) $(cat /sys/class/thermal/thermal_zone*/temp | tr '\n' ' ')" \
       "$(cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq | tr '\n' ' ')"
done | tee /tmp/q6a_thermal.log
```

The temperature at which the *reported* frequency first drops below the nominal 2.7/2.4/
1.9 GHz is the throttle point for that cluster. Write the number into
`q6a_cpu_affinity.yaml` and into this table. Do not copy the Pi's 80/85 °C.

## Procedure

1. Flash a fresh image, apply the same CPU affinity as the flight configuration
   (`taskset` masks from `full_mission.launch.py`, not a hand-typed equivalent — the launch
   file is the artefact, and testing a different mapping tests nothing).
2. Run the mission against the simulator for 30 min (real sensor drivers need the airframe;
   the *host-side* load is what heats the SoC, and the sim exercises the same nodes).
3. Sample at 1 Hz, for 30 min. The Q6A has no `vcgencmd` — that is Raspberry Pi
   firmware, and copying those commands into a Q6A procedure produces a script that
   fails on the first line:
   * `cat /sys/class/thermal/thermal_zone*/temp` (millidegrees; one zone per cluster)
   * `cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq` (the throttle evidence)
   * the 12 V rail voltage at the board, sampled with the same logger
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
4. **Do not** disable the thermal governor. The throttle is protecting the mission from a
   brownout that would look like a sensor failure.

## Recording

`docs/reports/thermal.md`: ambient, enclosure state, min/max temp per core, throttled hex at
start and end, and the clock frequency at minutes 5/15/25.
