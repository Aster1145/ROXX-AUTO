# ROXX — NIDAR AirMouse (Track 1)

**Autonomous GPS-denied indoor search, mapping & survivor localisation.**

> Problem Statement 2 — *NIDAR AirMouse*, NIDAR 2026-27 (Ver 2.1).
> Enter a covered, maze-like building through the designated entry point, navigate it
> autonomously, find up to 6 survivors, map the environment on a **1 m × 1 m reference grid**,
> tag every survivor's grid cell, display it live on the GCS, and exit autonomously — in under
> 30 minutes, ideally under 15 (fast-completion bonus).

| | |
|---|---|
| **Airframe** | `roxx_x4` — 4S/6S quad, 7 in props + full **prop guards** (Rule 8.30), AUW target **1.85 kg** (limit 10 kg) |
| **Flight controller** | ArduCopter 4.5.x on **F4/F7/H7 IMU-EKF3**, `EK3_SRC` switched to **ExternalNav** |
| **Companion** | **Raspberry Pi 5 (8 GB)**, ROS 2 Jazzy, DDS over the local link only (no GSM/LTE/Wi-Fi WAN) |
| **Perception** | **OAK-D Lite** (stereo + aligned depth + RGB) for VIO, depth-projection and YOLOv6n survivor detection |
| **Mapping** | **RPLIDAR A1** 2D 360° scan → Cartographer (5 cm submap) + RTAB-Map 3D vertical-clearance check |
| **Odometry** | Stereo VIO ⊕ ToF/OptFlow ⊕ wheel-of-truth-free EKF, **GTSAM iSAM2** pose graph over VIO + Depth + the ArUco origin prior |
| **World origin** | **ArUco marker (nested 6×6) at the exit room == (0,0,0)**. Programmed as the GTSAM/`map` origin at T0. |
| **Exploration** | Frontier extraction → **FUEL-style TSP tour** → RRT-NBV local sampling; reactive selector for corridor flight |
| **Nav** | Nav2 with a **1 m corridor A\*** plugin + Smac; MPPI controller with 0.55 m inflation radius |
| **Mission** | BehaviourTree.CPP 4.x: `Anchor(0,0,0) → Explore → LogHuman(X,Y) → ReturnToOrigin → Land` |
| **Safety** | Rust **watchdog + blackbox** (own process, own supervisor), 30-min battery guard, e-stop, comms-loss RTL |

**Score model (600 pts):** survivor detection + grid tagging **240**, 1 m grid mapping **220**,
GCS map display **50**, autonomous exit **50**, fast-completion bonus **25**, safe completion **15**.
→ This repository optimises the 460-point core first (mapping + tagging), then the 100-point
yes/no items, because those are all-or-nothing.

---

## Quick start

```bash
# 1. Pure-python core (no ROS needed) — this is what the judges' grid/XY scores are computed with
pip install -e ./roxx_core
./tools/run_offline_mission.sh          # simulated maze -> grid map + survivor tags + score report
pytest roxx_core/tests -q                # 60+ unit tests, no hardware required

# 2. Full ROS 2 stack
./tools/build_all.sh                    # colcon build + cargo build --release
source ros2_ws/install/setup.bash
ros2 launch roxx_bringup sim_full_stack.launch.py     # Gazebo maze, no hardware
ros2 launch roxx_bringup sensors_only.launch.py       # hardware, sensors only
ros2 launch roxx_bringup full_mission.launch.py       # the real thing

# 3. Live GCS (browser, no external network)
python3 tools/gcs_server.py --port 8000               # http://<pi5>:8000
```

---

## Repository map

```
roxx_airmouse/
├── README.md                      ← you are here
├── docs/                          ← TRL-1 evidence, plans, reports
│   ├── trl2_architecture.md       ← this architecture, expanded
│   ├── system_icd.md              ← interface control document (topics/frames/rates)
│   ├── trl1_tree_spec.md          ← package-by-package spec
│   ├── validation_plans.md        ← V&V matrix against every rule
│   ├── corridor_1m_test_plan.md
│   ├── endurance_30min_test_plan.md
│   └── thermal_bench_plan.md
├── roxx_core/                     ← ★ pure-python mission kernel (tested, no ROS)
│   ├── roxx_core/grid.py          ← 1 m × 1 m scoring grid, wall/opening detection
│   ├── roxx_core/survivor.py      ← depth projection, spatial NMS, grid-cell tagging
│   ├── roxx_core/frontier.py      ← frontier extraction + TSP ordering
│   ├── roxx_core/occupancy.py     ← occupancy/log-odds mapping with ray casting
│   ├── roxx_core/explorer.py      ← exploration policy + mission state machine
│   ├── roxx_core/scoring.py       ← Phase-4D score + penalty model
│   ├── roxx_core/sim.py           ← maze simulator (raycast sensor model)
│   └── roxx_core/tests/
├── hardware/                      ← BOM, URDF, calibration
├── ros2_ws/src/                   ← 8 layers, exactly as per blueprint
├── simulation/                    ← Gazebo worlds, models, SITL
└── tools/                         ← benchmarks, bag eval, GCS, checklists
```

## Layer → package → scoring objective

| Layer | Directory | Package(s) | Scores |
|---|---|---|---|
| L1 | `layer1_state_estimation/` | `roxx_vio`, `roxx_lidar_odom`, `roxx_state_fusion`, `roxx_gtsam_align` | localisation that makes every grid cell provable |
| L2 | `layer2_mapping/` | `roxx_cartographer`, `roxx_rtabmap` | **220 pts** grid mapping |
| L3 | `layer3_survivor_detection/` | `roxx_survivor_detector` | **240 pts** survivor + grid tag |
| L4 | `layer4_exploration/` | `roxx_frontier_planner`, `roxx_nbv_3d` | 25 pts fast completion |
| L5 | `layer5_precision_landing/` | `roxx_marker_detector`, `roxx_landing_ctrl` | origin anchor + **50 pts** exit |
| L6 | `layer6_nav_planning/` | `roxx_nav2_config`, `roxx_mission_manager`, `roxx_watchdog_rs` | 50+25+15 yes/no points |
| — | `roxx_drivers/`, `roxx_bringup/`, `roxx_interfaces/` | glue | 50 pts GCS |

## Status / honesty

This repo is a **complete, buildable scaffold with the scoring-critical mathematics implemented
and unit-tested end-to-end in simulation**. The ROS 2 C++ nodes are real code that compiles
against Jazzy, but they are stubs at the *algorithmic* level where a third-party library (OAK-D
VIO, Cartographer, RTAB-Map, GTSAM, Nav2) does the heavy lifting — each such node documents the
exact library call it wraps. See `docs/validation_plans.md` for what is flight-proven vs.
bench-tested only.

## Safety first

Read `tools/flight_checklists/preflight_checklist.md` before every flight. The Rust watchdog is
the only thing authorised to command a hardware stop; nothing in this repo bypasses it.
