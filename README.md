# ROXX — NIDAR AirMouse (Track 1)

**Autonomous GPS-denied indoor search, mapping & survivor localisation.**

> Problem Statement 2 — *NIDAR AirMouse*, NIDAR 2026-27 (Ver 2.1).
> Enter a covered, maze-like building through the designated entry point, navigate it
> autonomously, find up to 6 survivors, map the environment on a **1 m × 1 m reference grid**,
> tag every survivor's grid cell, display it live on the GCS, and exit autonomously — in under
> 30 minutes, ideally under 15 (fast-completion bonus).

**Score model (600 pts):** survivor + grid cell **240** · 1 m grid mapping **220** ·
GCS display **50** · autonomous exit **50** · fast completion **25** · safe completion **15**.
This repository optimises the 460-point core first, then the three all-or-nothing items.

---

## Hardware, in one table

| | |
|---|---|
| **Airframe** | `roxx_x4` — **6S** quad, **5 in props**, **234 mm** motor diagonal, four **131 mm** per-prop ducts in a **300 mm** frame (Rule 8.30). 5 in flying mass is **1429 g**, inside the 1.40–1.60 kg build hull; `tools/check_bom.py` fails outside it |
| **Flight controller** | **ZeroDrag Strix H7** (STM32H743, dual ICM42688P, DPS310), ArduCopter, EKF3 with `EK3_SRC` switched to **ExternalNav** |
| **Companion** | **Radxa Dragon Q6A** (QCS6490, 12 TOPS NPU), ROS 2 Jazzy, DDS on the local link only |
| **Perception** | **OAK-D Lite** (stereo + aligned depth + RGB + VPU), **RPLIDAR C1** 360° 2D at 10 Hz, **IMX708** downward for landing, **VL53L1X** + **PMW3901** for height and ground velocity |
| **Power** | **6S1P Li-ion 5000 mAh** (108 Wh). Endurance is **17–29 min depending on draw** — not the 30 min competition cap. See `docs/endurance_30min_test_plan.md` |
| **World origin** | **ArUco (nested 6×6) at the exit == (0,0,0)**, so return-to-origin and the autonomous exit are the same manoeuvre |
| **Safety** | Rust **watchdog + blackbox** in its own process, no ROS linked, SCHED_FIFO 88 on the A55 cluster |

---

## Read this before trusting any of it

The offline mission predicts **600.0 / 600**, and that number is a *model*, not a flight.
There has been no flight. `docs/validation_plans.md` states, row by row, what is proven by a
unit test, what is proven by analysis, and what is only a specification — including the four
things this repository deliberately does not implement (a GTSAM pose graph, a vendored
Cartographer, a full VIO, and the Myriad-X blob). Read it before quoting a number from here.

## Quick start

```bash
# 1. Mission kernel and the full offline prediction. No ROS, no hardware.
pip install -e ./roxx_core
./tools/run_offline_mission.sh          # 600.0 / 600 on the CI fixture, 6/6 tags, 0 false
pytest roxx_core/tests                  # 190 tests

# 2. Everything that can run without ROS: C++ cores, Python suites, the gates.
./tools/run_all_tests.sh                # 23 suites. Exit code = number of failures.

# 3. The GCS, with fake data, in a browser (no ROS, no drone).
python3 ros2_ws/src/roxx_bringup/scripts/gcs_bridge.py --selftest --port 8080

# 4. Full ROS 2 stack
colcon build --base-paths ros2_ws/src && source ros2_ws/install/setup.bash
ros2 launch roxx_bringup sensors_only.launch.py       # hardware, sensors only
ros2 launch roxx_bringup mapping_teleop.launch.py     # mapping + manual flight
ros2 launch roxx_bringup full_mission.launch.py       # the scored run
# ros2 launch simulation sim_full_stack.launch.py      # Gazebo: NOT YET RUNNABLE.
#   simulation/ is not a ROS 2 package and the world has no drone model.
#   See docs/running_the_simulation.md §5 before trying this.
```

`full_mission.launch.py` starts the watchdog first, sensors before estimators, Nav2 after the
map has content, and the mission manager last; it starts the GCS unconditionally because the
50 GCS points are all-or-nothing and "we forgot to start it" is not recoverable.

## The gates

`tools/run_all_tests.sh` is the pre-flight gate, and it checks more than "does it compile":

| Gate | Catches | Found, in this repo |
|---|---|---|
| `check_wiring.py` | node name ≠ parameter-file key; launch executable that is not built; orphaned subscription; two publishers of `map→odom` | a duplicate `map→odom` broadcaster; three config keys that loaded nothing |
| `check_artifacts.py` | `--` inside an XML comment; a BT node that is not a Nav2 node; pad dimensions ≠ the pose maths | broke the URDF, the world file, and would have stopped the drone moving |
| `gen_urdf.py --check` | URDF out of date with the frame YAML | the camera mount existing in two places |
| `gen_icd.py --check` | `docs/system_icd.md` out of date with the source | six orphaned subscriptions |
| offline mission | the score model | 600.0 / 600 |

Each of these exists because the corresponding mistake was made here at least once, usually
in a way that produced no error message.

## Repository map

```
├── README.md
├── docs/
│   ├── build_manual/             ← ★ the master build manual (LaTeX): parts, frames,
│   │                                build order, software, and what is NOT proven
│   ├── trl2_architecture.md      ← the four decisions, and what is deliberately not built
│   ├── system_icd.md             ← GENERATED from the source (topics, types, frames)
│   ├── validation_plans.md       ← what is proven, by what, and what is not
│   ├── running_the_simulation.md ← ★ how to demo it, and what it does NOT prove
│   ├── corridor_1m_test_plan.md  ├── endurance_30min_test_plan.md
│   └── thermal_bench_plan.md     └── reports/            ← flight evidence goes here
├── roxx_core/                    ← ★ pure-Python mission kernel: grid, survivor, frontier,
│                                    occupancy, explorer, scoring, sim. 190 tests.
├── ros2_ws/src/
│   ├── layer1_state_estimation/  roxx_vio, roxx_lidar_odom, roxx_state_fusion, roxx_gtsam_align
│   ├── layer2_mapping/           roxx_cartographer, roxx_rtabmap
│   ├── layer3_survivor_detection/roxx_survivor_detector
│   ├── layer4_exploration/       roxx_frontier_planner, roxx_nbv_3d
│   ├── layer5_precision_landing/ roxx_marker_detector, roxx_landing_ctrl
│   ├── layer6_nav_planning/      roxx_nav2_config, roxx_mission_manager, roxx_watchdog_rs
│   ├── roxx_drivers/             rplidar, oakd_bridge, optflow_tof, downward_cam
│   ├── roxx_bringup/             launch files, frames, QoS, CPU affinity, GCS bridge
│   └── roxx_interfaces/          5 msgs, 3 srvs, 2 actions
├── hardware/urdf/roxx_x4.urdf    ← GENERATED from global_frames.yaml
├── simulation/                   ← arena world, ArUco pad, full-stack launch
└── tools/                        ← gates, generators, offline mission, checklists, bench scripts
```

## Layer → package → scoring objective

| Layer | Package(s) | Scores |
|---|---|---|
| L1 | `roxx_vio`, `roxx_lidar_odom`, `roxx_state_fusion`, `roxx_gtsam_align` | localisation that makes every grid cell provable |
| L2 | `roxx_cartographer`, `roxx_rtabmap` | **220** grid mapping |
| L3 | `roxx_survivor_detector` | **240** survivor + grid tag |
| L4 | `roxx_frontier_planner`, `roxx_nbv_3d` | 25 fast completion |
| L5 | `roxx_marker_detector`, `roxx_landing_ctrl` | origin anchor + **50** exit |
| L6 | `roxx_nav2_config`, `roxx_mission_manager`, `roxx_watchdog_rs` | 50 + 25 + 15 yes/no |
| — | `roxx_drivers`, `roxx_bringup`, `roxx_interfaces` | **50** GCS |

## The four decisions

1. **`map` is the ArUco at the exit, and exactly one node publishes `map→odom`.** Two
   publishers is not a crash, it is worse: both are smooth, the consumer takes whichever
   arrived last, and the drone teleports between two self-consistent worlds.
2. **The watchdog has no ROS dependency.** It must keep landing the aircraft when the DDS
   graph is wedged, so its decisions leave through the blackbox file and a separate bridge
   republishes them. Consumers treat bridge silence as *unknown*, never as *continue*.
3. **Below 0.18 m, landing is not a Nav2 problem.** It is a scalar descent on a profile table
   with a bearing controller, open-loop on the last good pose — and the image-quality gate
   deliberately stops applying there, because the last frame is one edge and rejecting it
   forever means hovering above the pad.
4. **The GCS is read-only, and it ships with the mission.** 50 all-or-nothing points; the
   interface has no write path at all, not a disabled one.

`docs/trl2_architecture.md` has the long form, including why there is no custom Nav2 BT
plugin and no map server.

## Safety first

Read `tools/flight_checklists/preflight_checklist.md` before every flight, and
`tools/flight_checklists/post_crash_checklist.md` before you need it. The Rust watchdog is
the only thing authorised to command a hardware stop; nothing in this repository bypasses it,
and if the gate prints `skip watchdog_rs` then that run did **not** verify the safety ladder.
