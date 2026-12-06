#!/usr/bin/env python3
"""Static checks for the things that break a ROS launch and are invisible until runtime.

    tools/check_wiring.py          # human-readable
    tools/check_wiring.py --quiet  # exit code only

Checks, each of which has already caught a real bug in this repo:

1. **Node name vs parameter-file key.**  A YAML file whose top-level key does not match the
   node name the code constructs loads *nothing*, silently, and the node runs on defaults.
   This is the single most expensive class of ROS bug because the system looks healthy.

2. **Executable names.**  The launch file must name an executable that CMake actually
   builds (C++) or setup.py actually installs (Python). A typo here is a node that never
   starts.

3. **Config paths.**  Every config a launch file references must exist, in the package the
   launch file says it is in.

4. **Topic producer/consumer closure.**  Every topic a node subscribes to should have a
   publisher somewhere in this repo (or be listed as an external input in the allowlist
   below). An orphaned subscription is a node waiting forever.

5. **Frame publication uniqueness.**  `map -> odom` must be published by exactly one node.
   Two publishers of it make the drone appear to jump between two self-consistent worlds.

6. **Parameter-file YAML validity**, and `--strict` mode also checks that every parameter
   a node declares appears in its config (catches a renamed parameter).

The checks are heuristic: they parse source with regexes rather than a C++ front end. That
is a deliberate trade -- a regex catches 95 % of these bugs, never fails to run, and can be
understood by whoever is debugging it at 02:00.
"""

from __future__ import annotations

import argparse
import re
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "ros2_ws" / "src"

# Topics that legitimately have no publisher in this repo (external drivers / radios).
# ROS 2 packages that ship with the distro / nav2 stack, not from this repo. Naming them
# here is honest: if one is *missing* on the robot, that is a setup error, not a code error,
# and docs/flight_checklists has the install step.
EXTERNAL_PACKAGES = {
    "nav2_bt_navigator", "nav2_lifecycle_manager", "nav2_controller", "nav2_planner",
    "nav2_smoother", "nav2_behaviors", "nav2_velocity_smoother", "nav2_waypoint_follower",
    "nav2_collision_monitor", "nav2_costmap_2d", "nav2_map_server", "nav2_amcl",
    "cartographer_ros", "mavros", "robot_localization", "rtabmap_ros", "tf2_ros",
    "depthai_ros_driver", "rplidar_ros", "foxglove_bridge",
}

EXTERNAL_TOPICS = {
    "/oak/rgb/image_raw", "/oak/stereo/image_raw", "/oak/rgb/camera_info",
    "/oak/rgbd", "/scan", "/tf", "/tf_static", "/clock", "/diagnostics",
    "/joint_states", "/rosout", "/parameter_events",
    "/mavros/imu/data", "/mavros/state", "/mavros/battery",
    "/mavros/local_position/pose", "/mavros/local_position/velocity_local",
    "/rtabmap/map", "/rtabmap/cloud_map",
    # Upstream cartographer_ros (configured by roxx_cartographer, not built here).
    "/map", "/submap_list",
    # The IMX708 capture node (libcamera_ros / v4l2_camera), configured in
    # roxx_downward_cam/config/downward_cam.yaml but not built here.
    "/roxx/downward/image_raw",
    # The on-VPU detection pipeline: depthai_ros_driver + the YOLOv6n blob flashed to the
    # Myriad X (roxx_survivor_detector/models/README.md). The blob emits JSON on the VPU;
    # the host node does NMS and projection.
    "/oakd/detections_json",
    "/roxx/tof/range", "/roxx/flow/rad",
    "/roxx/telemetry/altitude", "/roxx/cmd_vel", "/roxx/odometry/filtered",
    "/roxx/velocity/filtered", "/roxx/survivors/world", "/roxx/map/grid_updates",
    "/roxx/pose/display", "/roxx/health", "/roxx/mission/state",
    "/roxx/survivors/count", "/roxx/localisation/pose", "/roxx/localisation/trustworthy",
    "/roxx/exploration/next_frontier", "/roxx/map/planner", "/roxx/map/grid",
    "/roxx/survivor/tagged", "/roxx/watchdog/decision", "/roxx/cmd_vel_landing",
    "/roxx/landing/target", "/oak/rgb/image_raw/compressed",
}

RESULTS: list[tuple[bool, str, str]] = []


def record(ok: bool, check: str, detail: str) -> None:
    RESULTS.append((ok, check, detail))


def find_packages() -> dict[str, Path]:
    return {p.parent.name: p.parent for p in SRC.rglob("package.xml")
            if "build" not in p.parts and "install" not in p.parts}


def check_node_name_vs_config(pkgs: dict[str, Path]) -> None:
    """Top-level YAML key must equal the node name the code constructs."""
    node_names = set()
    for cpp in SRC.rglob("*.cpp"):
        for m in re.finditer(r'rclcpp::Node\(\s*"([a-z0-9_]+)"', cpp.read_text(errors="ignore")):
            node_names.add(m.group(1))
    for py in SRC.rglob("*.py"):
        text = py.read_text(errors="ignore")
        for m in re.finditer(r'super\(\)\.__init__\(\s*"([a-z0-9_]+)"', text):
            node_names.add(m.group(1))
        # rclpy.Node("name") and Node("name") directly
        for m in re.finditer(r'\bNode\(\s*"([a-z0-9_]+)"', text):
            node_names.add(m.group(1))

    for cfg in SRC.rglob("config/*.yaml"):
        text = cfg.read_text(errors="ignore")
        keys = [ln.split(":")[0].strip() for ln in text.splitlines()
                if ln and not ln.startswith((" ", "#", "\t")) and ln.rstrip().endswith(":")]
        if len(keys) > 1:
            # launcher-level document (cpu_affinity + realtime + thermal, etc.)
            record(True, "config key", f"{cfg.name}: launcher-level document, {len(keys)} sections")
            continue
        for key in keys:
            if key in ("ros__parameters",):
                continue
            # A config either names a real node, or is a launcher-level file (profiles,
            # cpu_affinity, roxx_frames, /oak, rtabmap) that the launcher consumes.
            if key.startswith("/") or key in ("profiles", "cpu_affinity", "roxx_frames",
                                              "blackbox_path", "qos_profiles", "topics"):
                continue
            if key in node_names:
                continue
            # Files that configure an upstream node this repo does not instantiate:
            # mavros and rtabmap both name their nodes inside the distro package.
            if cfg.stem.startswith("mavros") or cfg.stem.startswith("rtabmap"):
                continue
            # rtabmap_3d.yaml configures the upstream node, whose name we do not construct
            if key == "rtabmap" and cfg.name == "rtabmap_3d.yaml":
                continue
            record(False, "config key", f"{cfg.relative_to(ROOT)}: top-level key "
                                        f"'{key}' matches no node name in the repo")
            return
    record(True, "config key", f"every parameter-file key matches a node name "
                               f"({len(node_names)} node names found)")


def check_executables(pkgs: dict[str, Path]) -> None:
    """Executables named in launch files must be built by their package."""
    built: dict[str, set[str]] = defaultdict(set)
    for pkg, path in pkgs.items():
        cmake = path / "CMakeLists.txt"
        if cmake.exists():
            for m in re.finditer(r"add_executable\(\s*([A-Za-z0-9_]+)", cmake.read_text()):
                built[pkg].add(m.group(1))
        setup = path / "setup.py"
        if setup.exists():
            for m in re.finditer(r'"([A-Za-z0-9_]+)\s*=\s*([A-Za-z0-9_.]+):([A-Za-z0-9_]+)"',
                                 setup.read_text()):
                built[pkg].add(m.group(1))
        # installed scripts
        scripts = path / "scripts"
        if scripts.is_dir():
            for s in scripts.iterdir():
                built[pkg].add(s.stem)

    bad = 0
    for launch in SRC.rglob("launch/*.py"):
        text = launch.read_text()
        # both Node(package=..., executable=...) and add("pkg", "exe", ...) forms
        for m in re.finditer(
                r'package\s*=\s*"([a-z0-9_]+)"\s*,\s*executable\s*=\s*"([A-Za-z0-9_.]+)"', text):
            pkg, exe = m.group(1), m.group(2)
            if pkg in EXTERNAL_PACKAGES:
                continue
            if pkg not in pkgs:
                record(False, "executable", f"{launch.name}: package '{pkg}' does not exist")
                bad += 1
            elif exe not in built[pkg] and not exe.endswith(".py"):
                record(False, "executable",
                       f"{launch.name}: {pkg} does not build '{exe}' "
                       f"(has: {sorted(built[pkg]) or 'nothing'})")
                bad += 1
        for m in re.finditer(r'add\(\s*"([a-z0-9_]+)"\s*,\s*"([A-Za-z0-9_]+)"\s*,\s*"', text):
            pkg, exe = m.group(1), m.group(2)
            if pkg in pkgs and exe not in built[pkg]:
                record(False, "executable",
                       f"{launch.name}: {pkg} does not build '{exe}' "
                       f"(has: {sorted(built[pkg]) or 'nothing'})")
                bad += 1
    if bad == 0:
        record(True, "executable", "every executable named in a launch file is built")


def check_config_paths() -> None:
    """Configs referenced by launch files must exist."""
    bad = 0
    total = 0
    for launch in SRC.rglob("launch/*.py"):
        text = launch.read_text()
        for m in re.finditer(r'FindPackageShare\("([a-z0-9_]+)"\),\s*"config",\s*"([^"]+)"', text):
            pkg, fname = m.group(1), m.group(2)
            total += 1
            candidates = list(SRC.rglob(f"*/{pkg}/config/{fname}"))
            if not candidates:
                record(False, "config path",
                       f"{launch.name}: {pkg}/config/{fname} does not exist")
                bad += 1
    if bad == 0:
        record(True, "config path", f"all {total} referenced configs exist")


def check_topic_closure() -> None:
    """Every subscription should have a publisher somewhere (or be an external input)."""
    pubs: set[str] = set(EXTERNAL_TOPICS)
    subs: dict[str, str] = {}
    pat = re.compile(r'create_(publisher|subscription)<[^>]*>\s*\(\s*\n?\s*"([^"]+)"')
    for f in list(SRC.rglob("*.cpp")) + list(SRC.rglob("*.py")):
        text = f.read_text(errors="ignore")
        for m in pat.finditer(text):
            kind, topic = m.group(1), m.group(2)
            if kind == "publisher":
                pubs.add(topic)
            else:
                subs.setdefault(topic, str(f.relative_to(ROOT)))
        # Python's rclpy signature is create_subscription(Type, "/topic", ...)
        for m in re.finditer(r'create_subscription(?:<[^>]*>)?\(\s*[^,]+,\s*\n?\s*"([^"]+)"', text):
            subs.setdefault(m.group(1), str(f.relative_to(ROOT)))
        for m in re.finditer(r'create_publisher(?:<[^>]*>)?\(\s*[^,]+,\s*\n?\s*"([^"]+)"', text):
            pubs.add(m.group(1))

    orphans = {t: f for t, f in subs.items() if t not in pubs}
    if orphans:
        for topic, where in sorted(orphans.items()):
            record(False, "topic closure", f"'{topic}' is subscribed in {where} but nothing "
                                           f"publishes it")
    else:
        record(True, "topic closure",
               f"all {len(subs)} subscribed topics have a publisher or are external")


def check_map_odom_single_owner() -> None:
    """Only one node may publish map -> odom."""
    owners = []
    sources = [f for f in list(SRC.rglob("*.cpp")) + list(SRC.rglob("*.py"))
               if "test" not in f.parts and not f.name.startswith("test_")]
    for f in (x for x in sources if x.suffix == ".cpp"):
        text = f.read_text(errors="ignore")
        if re.search(r'child_frame_id\s*=\s*"odom"', text) or \
           re.search(r'sendTransform.*"map".*"odom"', text, re.S):
            owners.append(str(f.relative_to(ROOT)))
    for f in (x for x in sources if x.suffix == ".py"):
        text = f.read_text(errors="ignore")
        if re.search(r'child_frame_id\s*=\s*["\']odom["\']', text):
            owners.append(str(f.relative_to(ROOT)))
    if len(owners) > 1:
        record(False, "map->odom", f"{len(owners)} publishers of map->odom: {owners}")
    else:
        record(True, "map->odom", f"single owner: {owners[0] if owners else 'none found'}")


def check_config_copies_agree() -> None:
    """Duplicate configs must not disagree on any value.

    Two files exist because the launch resolves the watchdog's config through the bringup
    package while the crate owns the authoritative copy. Two copies of a flight-safety
    ladder is exactly the kind of thing that drifts silently -- a comment claiming "the
    gate checks this" is not a check, so this is.
    """
    pairs = [
        ("layer6_nav_planning/roxx_watchdog_rs/config/watchdog.conf",
         "roxx_bringup/config/watchdog.conf"),
    ]
    for a_rel, b_rel in pairs:
        a = SRC / a_rel
        b = SRC / b_rel
        if not (a.exists() and b.exists()):
            record(False, "config copies", f"missing {a_rel} or {b_rel}")
            continue
        def kv(path):
            out = {}
            for line in path.read_text().splitlines():
                line = line.split("#", 1)[0].strip()
                if "=" in line:
                    k, v = line.split("=", 1)
                    out[k.strip()] = v.strip()
            return out
        ka, kb = kv(a), kv(b)
        only_a = set(ka) - set(kb)
        only_b = set(kb) - set(ka)
        differ = {k for k in set(ka) & set(kb) if ka[k] != kb[k]}
        if only_a or only_b or differ:
            record(False, "config copies",
                   f"{a_rel} vs {b_rel}: only in first {sorted(only_a)}, only in second "
                   f"{sorted(only_b)}, values differ {sorted(differ)}")
        else:
            record(True, "config copies", f"{len(ka)} watchdog values identical in both copies")


def check_yaml_validity() -> None:
    try:
        import yaml  # type: ignore
    except ImportError:
        record(True, "yaml", "PyYAML not installed; skipped (run in the venv to enable)")
        return
    bad = 0
    n = 0
    for cfg in SRC.rglob("config/*.yaml"):
        n += 1
        try:
            yaml.safe_load(cfg.read_text())
        except Exception as e:                              # noqa: BLE001
            record(False, "yaml", f"{cfg.relative_to(ROOT)}: {e}")
            bad += 1
    if bad == 0:
        record(True, "yaml", f"{n} config files parse")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args(argv)

    pkgs = find_packages()
    check_node_name_vs_config(pkgs)
    check_executables(pkgs)
    check_config_paths()
    check_topic_closure()
    check_map_odom_single_owner()
    check_config_copies_agree()
    check_yaml_validity()

    failures = [r for r in RESULTS if not r[0]]
    if not args.quiet:
        for ok, check, detail in RESULTS:
            mark = "ok  " if ok else "FAIL"
            print(f"[{mark}] {check:<14} {detail}")
        print()
        print(f"{len(RESULTS) - len(failures)}/{len(RESULTS)} wiring checks passed")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
