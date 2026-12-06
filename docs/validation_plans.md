# Validation: what is proven, by what, and what is not

The most dangerous document in a robotics repository is a test plan that reads as a
description of what has been tested. This one is written the other way round: every row
states the *evidence*, and the rows without evidence say so in the same table.

Two columns matter. **Gate** means `tools/run_all_tests.sh` runs it on every commit and a
failure blocks the run. **Manual** means a human does it, and the row says where the
evidence is supposed to end up (`docs/reports/`).

---

## The scored criteria, one row each

| Criterion | Points | Mechanism | Evidence | Gate? |
|---|---|---|---|---|
| Survivor + correct grid cell | 40 × 6 = 240 | `roxx_survivor_detector` → `SurvivorWorldXY.grid_ref` | `roxx_core` sim, 6/6 tags, 0 false, 5 noise seeds (`test_sim_mission.py`, 22 tests of the 190 in `roxx_core`) | **yes** |
| 1 m grid map | 220 | `grid_extractor` + `occupancy` | `test_scoring.py` cell-by-cell compare, 41/41 exact in the CI fixture | **yes** |
| GCS shows grid + tags | 50 | `gcs_bridge.py` | `test_gcs_bridge.py` (page, JSON, grid reference agreement with `roxx_core`) | **yes** |
| Autonomous exit | 50 | mission ALIGN → LAND → DONE, then `aruco_origin_anchor` + `landing_ctrl` | `landing_profile` 16 checks; `anchor_estimator` 10; **not** flown end-to-end | partly |
| Fast completion ≤ 900 s | 25 | frontier TSP + NBV | offline mission predicts 184 s of flight against a 600 s budget | **yes** (prediction only) |
| Safe completion | 15 | watchdog | `ladder_replay.rs` 19 tests | **skipped without cargo** |

The offline mission (`tools/run_offline_mission.sh`) predicts **600.0 / 600** on the CI
fixture. That number is a *model*, and the model is in `roxx_core/roxx_core/sim.py`: raycast LIDAR,
depth noise scaled by range, dedup, mission state machine. It is a strong statement that
the mathematics closes. It is not a flight.

---

## Per-subsystem

| Subsystem | Unit tests | Gate | What the tests do **not** cover |
|---|---|---|---|
| VIO geometry (`roxx_vio`) | 14 | yes | no real rolling shutter, no texture-poor corridor, no IMU saturation |
| Health-gated EKF (`roxx_state_fusion`) | 13 | yes | NIS gates are exercised on synthetic innovations, not on a VIO that drifts the way real VIO drifts at the end of a 1 m corridor |
| LIDAR filter + normalisation | 14 + 12 | yes | a real C1 at 10 Hz with a dirty window |
| Scan matcher | 12 | yes | a corridor with a single flat wall (the degenerate case) is covered analytically in `observability_threshold`, not flown |
| GTSAM anchor | 10 | yes | GTSAM itself is a stub-level integration here (see below) |
| Grid extractor | — | via artifact/wiring checks | pass-through detection through a 1.0 m doorway at 0.75 m altitude is a *geometric* claim: flat mount (0° tilt, per the CAD), band 0.14 m at 1.4 m range |
| Survivor dedup | 22 | yes | a survivor behind furniture, seen once, from one angle |
| Frontier + FUEL TSP | 11 | yes | corridor dead-ends that require backing out |
| NBV (`observation_value`) | PASS | yes | real depth noise texture; uses the σ model from the OAK-D bench |
| Landing profile | 16 | yes | ground effect: below 0.15 m the descent rate is not what the profile says |
| Marker pose | 20 | yes | a *printed* marker under arena lighting; σ_corner 0.20 px is a spec-sheet number |
| Downward cam quality gate | 64 | yes | real motion blur (synthetic box blur models it, but a rolling shutter does not blur uniformly) |
| Mission manager | 25 | yes | a Nav2 that fails the goal for reasons other than timeout |
| Watchdog ladder | 19 | **skipped without cargo** | nothing, if it runs. The concern is that it is skipped |
| Wiring | 10 checks | yes | `map->odom` duplicate publishers, orphaned subscriptions |
| Artifacts | 48 checks | yes | XML comment legality, BT node existence, pad dimensions |

---

## Things this repository does *not* do, stated plainly

1. **GTSAM is not linked.** `gtsam_align_node.cpp` wraps `anchor_estimator.hpp`, which
   implements the origin-pinning logic the mission needs; the pose-graph optimisation over
   VIO keyframes is described in the node and **not implemented**. What flies is a rigid
   `map→odom` fix at the origin. That is sufficient for the grid (the anchor is what
   registers the grid) and insufficient for long-run drift correction. `roxx_rtabmap`
   covers loop closure, through its own config, once its node is wired.
2. **Cartographer is configured, not vendored.** `roxx_cartographer` ships the Lua config
   and our two post-processing nodes; `cartographer_ros` comes from the distro.
3. **The VIO is a stereo-depth-window solver, not a full visual-inertial sliding-window
   optimiser.** It is honest about this in `stereo_vio_node.cpp`; the failure mode is drift
   in corridors with no texture, which is why the LIDAR odometry exists.
4. **The Myriad-X blob is not in this repository.** `roxx_survivor_detector/models/README.md`
   says how to flash it and what its output contract is.
5. **No flight has happened.** There is no bag in this repository and no flight report in
   `docs/reports/`. Everything above is analysis, unit test, and simulation.

---

## Bench tests that must happen before the first flight

Each has a pass criterion that can fail, and a place for the number.

| # | Test | Pass criterion | Where |
|---|---|---|---|
| 1 | RPLIDAR static scan in a known room | wall distance error < 0.03 m over 4 m | `docs/reports/lidar_bench.md` |
| 2 | ArUco pose at 0.5 / 1.0 / 2.0 / 3.0 m | σ_pos matches `Z·0.20/px` within 25 % | `docs/reports/marker_bench.md` |
| 3 | Downward cam quality gate on the real lens | `good` on the pad, `too_blurry` through a deliberate 6 px smear | `docs/reports/downward_bench.md` |
| 4 | ToF vs tape measure, 0.2–2.0 m | < 0.02 m error, no dropouts over 60 s | `docs/reports/tof_bench.md` |
| 5 | Endurance: hover 30 min | battery > 22 % at 30 min; see `endurance_30min_test_plan.md` | `docs/reports/endurance.md` |
| 6 | Thermal: 30 min at 25 °C ambient | no throttle event; see `thermal_bench_plan.md` | `docs/reports/thermal.md` |
| 7 | Corridor: 1.0 m gap, 5 passes | zero contact; see `corridor_1m_test_plan.md` | `docs/reports/corridor.md` |
| 8 | Watchdog: kill telemetry mid-flight | `return_home` at 3 s ± 0.2, `land_in_place` at 8 s ± 0.4 | `docs/reports/watchdog.md` |
| 9 | GCS on the operator's own device | page loads, tags visible, 1 Hz republish survives a browser refresh 10 min in | `docs/reports/gcs.md` |
| 10 | Full mission rehearsal | ≥ 5 of 6 survivors, exit within 900 s, no contact | `docs/reports/mission_rehearsal_N.md` |
| 11 | LIDAR scan-plane height, tape measure to the beam | deck-to-beam 59.4 mm ± 2; **no shadow in a full 360° sweep** with the aircraft tilted ±5° | `docs/reports/lidar_bench.md` |
| 12 | OAK-D optical-face offset and tilt | face 73.9 mm forward of the airframe centre ±2, tilt 0° ±1; a plumb line at 2.0 m ground range lands where `pixel_to_world` says within 0.05 m | `docs/reports/marker_bench.md` |

Tests 11 and 12 exist because these two numbers were wrong in the repository for a whole
revision, and nothing on the bench would have said so. The CAD fixes what the *design*
is; only a tape measure fixes what the *build* is. Both are cheap, and a 5 mm error in
either is a rotated blind wedge or a 0.2 m mis-tag at survey range.
