# Pre-flight checklist — ROXX AirMouse, Phase 4D

Print this. Tick with a pen. A checklist read off a phone in a bright hangar at 08:00 is a
checklist nobody reads.

**Rule of the sheet:** if any line cannot be ticked, the drone does not take off. There is
no "we'll sort it in the air" column. The mission is 40 minutes of flying and 15 seconds of
deciding; the deciding happens here.

Scored run is capped at 1800 s with a 900 s fast-completion bonus. A launch-pad delay costs
nothing. A crash costs −50 and the airframe.

---

## A. Before leaving the bench (T−24 h)

- [ ] `tools/run_all_tests.sh` → `failed: 0`. Note the printed pass count: ______
- [ ] `./tools/run_offline_mission.sh` → `TOTAL 600.0 / 600`
- [ ] `ros2_ws/build_all.sh` completes with no `Failed` package and reports every documented executable present
- [ ] `ros2 pkg list | grep roxx_` shows **every** package in the layer table (README §Layer map).
      Missing: ______
- [ ] `python3 tools/gen_urdf.py --check` → `up to date` (the camera mount in the TF tree
      still matches the mount on the airframe)
- [ ] Battery log: all packs above 4.15 V/cell and balanced within 0.02 V

## B. Airframe (T−60 min)

- [ ] Prop guards fitted and all 16 screws checked with a driver, not fingers (Rule 8.30)
- [ ] Props correct rotation, nyloc nuts snug, no nicks
- [ ] Every arm and motor mount: no play when twisted (this is the failure that appears as
      a "VIO drift" at 3 m)
- [ ] Landing gear / skids: pad contact surface flat, nothing hanging below the ToF
- [ ] Downward camera lens clean, focus ring (if manual) locked, no smudge: **check with the
      GCS image feed, not by eye** — a fingerprint on the lens is invisible at arm's length
      and passes the quality gate as "blurry texture"
- [ ] ToF window clean; nothing within 0.10 m of the aperture
- [ ] OAK-D lens cloth pass; both stereo apertures; `oakd_link` bracket screws tight
- [ ] RPLIDAR spin by hand: free, no rubbing; belt/gear intact
- [ ] Antennas present, straight, connectors seated
- [ ] ArUco origin marker: printed on **matte** paper, flat on the floor, not taped over a
      join. Measure it: 6×6 outer **240.0 mm**, 4×4 inner **100.0 mm**, gap **30 mm**.
      Measured: ______
- [ ] Mass check: AUW ________ kg (hull 1.40-1.60, limit 10.0)

## C. Power and link (T−30 min)

- [ ] Q6A boots to the operator prompt in under 60 s with the drone on the bench
- [ ] Q6A thermal: idle under 65 °C with the heatsink fan running. Reading: ______
- [ ] **12 V rail present at the Q6A connector** under load: ≥ 11.6 V with the OAK-D and
      NVMe active. An undervolted Q6A does not fail loudly; it drops frames and then
      browns out mid-mission. This is the check the old 5 V-only rail could not pass
- [ ] Q6A draws its own BEC channel, not a shared 5 V rail: confirm the harness before
      the first flight, because a shared rail sags on every motor transient
- [ ] `ros2 topic hz /scan` → 10.0 Hz ± 0.5 (RPLIDAR C1)
- [ ] `ros2 topic hz /oak/rgb/image_raw` → 15 Hz ± 1
- [ ] `ros2 topic hz /roxx/downward/image_raw` → 30 Hz ± 2
- [ ] `ros2 topic echo /roxx/downward/usable --once` → `data: true` while pointed at the pad
- [ ] Telemetry radio: RSSI > 60 %, `ros2 topic hz /mavros/state` → ~10 Hz
- [ ] Battery: pack voltage ________ V (≥ 4.10/cell before a scored run), cells within 0.03 V
- [ ] Watchdog process alive and **its own** PID: `pgrep -a roxx_watchdog` ______
- [ ] `ros2 topic echo /roxx/watchdog/decision --once` → not `land` / `cut`

## D. Field geometry (before arming)

- [ ] Arena entry point matches the plan; the drone can be placed at the entry facing +X
- [ ] **Entry == exit** and the ArUco marker is at the exit, flat, unobstructed (Rule 8.21)
- [ ] Ceiling clearance measured at the launch point: ______ m (limit 2.44, drone + guards
      needs 0.16 m of the safety margin)
- [ ] Corridor narrowest point measured: ______ m (must be ≥ 1.0; if 1.0 exactly, plan the
      inflation to 0.35 and expect slow flight — the local costmap is 4 m wide for a reason)
- [ ] Compass/IMU: no steel within 0.3 m of the FC (the pad frame's steel legs are the
      classic culprit)
- [ ] Sun/lighting: the pad is not in direct specular sun. Hold the GCS image up and read the
      quality reason: if it says `too_bright`, move the run or shade the pad

## E. GCS (before takeoff)

- [ ] `http://<pi5>:8080/` loads **on the device the operator will hold**
- [ ] The page shows `grid none` → then a grid within 5 s of the first LIDAR sweep
- [ ] `tags 0` with **no stale banner** on the tag panel (stale = no topic, which means the
      reporter is not running — 50 all-or-nothing points)
- [ ] Phase reads `PREFLIGHT`
- [ ] Altitude reads within 0.08 m of the physical measurement at the pad
- [ ] If any panel is greyed out (stale), **do not arm**: read `ros2 topic list` against the
      GCS allowlist in `roxx_bringup/config/gcs.yaml`

## F. Arming and takeoff

- [ ] Mission launched: `ros2 launch roxx_bringup full_mission.launch.py`; zero nodes missing
      in the warning banner
- [ ] `ros2 topic hz /roxx/odom/fused` → 20 Hz; `ros2 topic echo /roxx/localisation/trustworthy --once` → `true`
- [ ] Anchor check: `/roxx/origin/anchor` seen exactly **once** (lock is idempotent; more than
      once means the estimator is re-deciding the origin mid-mission):
      count ______
- [ ] Operator hand on the hardware e-stop / mode switch (LOITER) for the whole flight
- [ ] Takeoff: 25 s to 0.75 m survey altitude, no yaw drift beyond ±3°
- [ ] First 3 m of flight: the drone's dot on the GCS moves the way the drone moves. If the
      dot goes the wrong way, **LOITER and land**: it is a frame sign, not a controller bug,
      and no amount of flight will fix it

## G. In-flight watch items (what makes you take over)

| Observation | Action |
|---|---|
| GCS tag panel greys out for > 5 s | Note the time; survivors found during the gap may not be scored. Land if it does not recover in 30 s |
| Altitude jumps by > 0.15 m with no command | ToF disagreement. Watch `/roxx/altitude/status`; if `holding` persists 5 s, LOITER |
| Watchdog decision → `rth` | Let it. Do not override to save time; RTH is 32 % battery |
| Watchdog decision → `land` | Take over if the landing spot is unsafe; the watchdog lands in place by design |
| Drone within 0.30 m of a wall | The inflation radius is 0.35; this means the costmap is wrong. LOITER |
| `downward/usable false` on the approach | Expected above the pad (see `image_quality.hpp`). If it is still false at 0.5 m, hold — do not descend into a blurry landing |

## H. After the run

- [ ] `ros2 bag record` stopped; bag name and size recorded: ______
- [ ] Blackbox copied off: `/var/log/roxx/blackbox.jsonl` → ______
- [ ] Battery storage voltage after: ______ V/cell (do not leave a pack below 3.5 V/cell)
- [ ] `docs/reports/` flight report written **the same day**, including the GCS screenshot
      that shows the grid and the tags (that screenshot is the evidence for the 50 points)
