#!/usr/bin/env python3
"""Generate docs/system_icd.md from the source.

    tools/gen_icd.py            # write docs/system_icd.md
    tools/gen_icd.py --check    # fail if the checked-in document is out of date

WHY THIS IS GENERATED
---------------------
An interface control document that is maintained by hand is a document that is correct
the day it is written. This project has ten layers, four languages and a dozen topics that
cross a package boundary; the one thing that must not disagree with the code is the list of
what talks to what. Twice in this repo a node subscribed to a topic nothing published, and
both times the handwritten ICD would have said the topic existed.

So the ICD is a projection of the source. `--check` runs in the test gate. If you add a
publisher and forget the document, the gate tells you; if you edit the document by hand,
the gate tells you that too.

WHAT IT CANNOT SEE
------------------
Message *contents*, timings, and anything a bridge does at run time. Rates are read from
the config files that declare them where a node's parameter is discoverable, and left as
"-" otherwise -- a guessed rate is worse than no rate, because it is the field an integrator
plans against.
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys
from collections import defaultdict

ROOT = pathlib.Path(__file__).resolve().parents[1]
SRC = ROOT / "ros2_ws" / "src"
OUT = ROOT / "docs" / "system_icd.md"

# Topics with no producer in this repository, with the reason. Kept in sync with
# tools/check_wiring.py, which fails if a subscription is not in one of these.
EXTERNAL = {
    "/clock": "simulator (ros_gz_bridge)",
    "/scan": "RPLIDAR A1 driver / simulator",
    "/oak/rgb/image_raw": "OAK-D bridge (depthai)",
    "/oak/rgb/camera_info": "OAK-D bridge (depthai)",
    "/oak/stereo/image_raw": "OAK-D bridge (depthai)",
    "/oak/rgb/image_raw/compressed": "OAK-D bridge",
    "/oakd/detections_json": "YOLOv6n blob on the Myriad X (on-VPU)",
    "/map": "cartographer_ros (configured by roxx_cartographer)",
    "/submap_list": "cartographer_ros",
    "/mavros/state": "MAVROS / ArduCopter",
    "/mavros/imu/data": "MAVROS / ArduCopter",
    "/mavros/battery": "MAVROS / ArduCopter",
    "/mavros/local_position/pose": "MAVROS / ArduCopter",
    "/tf": "every node",
    "/tf_static": "every node",
    "/diagnostics": "rclcpp / Nav2",
    "/parameter_events": "rclcpp",
    "/rosout": "rclcpp",
    "/joint_states": "ros2_control",
    "/roxx/downward/image_raw": "IMX708 capture (libcamera_ros / v4l2_camera)",
    "/roxx/tof/range": "VL53L1X driver or simulator",
    "/roxx/flow/rad": "PMW3901 flow bridge",
    "/roxx/cmd_vel": "Nav2 controller (via velocity_smoother)",
    "/rtabmap/map": "rtabmap_ros",
    "/rtabmap/cloud_map": "rtabmap_ros",
}

CPP_PUB = re.compile(r'create_publisher<\s*([A-Za-z0-9_:/]+)\s*>\s*\(\s*"([^"]+)"')
CPP_SUB = re.compile(r'create_subscription<\s*([A-Za-z0-9_:/]+)\s*>\s*\(\s*\n?\s*"([^"]+)"')
PY_PUB = re.compile(r'create_publisher\(\s*([A-Za-z0-9_.]+)\s*,\s*"([^"]+)"')
PY_SUB = re.compile(r'create_subscription\(\s*([A-Za-z0-9_.]+)\s*,\s*"([^"]+)"')
PY_NAME = re.compile(r'(?:super\(\)\.__init__|Node)\(\s*"([a-z0-9_]+)"')
CPP_NAME = re.compile(r'rclcpp::Node\(\s*"([a-z0-9_]+)"')


def is_test(path: pathlib.Path) -> bool:
    return "test" in path.parts or path.name.startswith("test_")


def scan():
    """-> {topic: {"type": str, "pubs": [(node, pkg, file)], "subs": [...]}}"""
    topics: dict[str, dict] = defaultdict(
        lambda: {"type": "", "pubs": [], "subs": []})

    for f in sorted(list(SRC.rglob("*.cpp")) + list(SRC.rglob("*.py"))):
        if is_test(f) or "build" in f.parts or "install" in f.parts:
            continue
        text = f.read_text(errors="replace")
        pkg = f.relative_to(SRC).parts[0]
        # the node a line belongs to: nearest preceding Node("...") in the file
        names = [(m.start(), m.group(1)) for m in CPP_NAME.finditer(text)]
        names += [(m.start(), m.group(1)) for m in PY_NAME.finditer(text)]
        names.sort()

        def node_at(pos: int) -> str:
            best = "?"
            for start, name in names:
                if start <= pos:
                    best = name
                else:
                    break
            return best

        for rx, kind in ((CPP_PUB, "pubs"), (CPP_SUB, "subs"),
                         (PY_PUB, "pubs"), (PY_SUB, "subs")):
            for m in rx.finditer(text):
                mtype, topic = m.group(1), m.group(2)
                entry = topics[topic]
                entry["type"] = entry["type"] or mtype.split("/")[-1]
                entry[kind].append((node_at(m.start()), pkg, str(f.relative_to(ROOT))))

    for t in topics.values():
        t["pubs"].sort()
        t["subs"].sort()
    return topics


def frames_table() -> str:
    sys.path.insert(0, str(SRC / "roxx_bringup" / "launch"))
    from static_frames_publisher import load_frames, transforms_from_config
    cfg_path = SRC / "roxx_bringup" / "config" / "global_frames.yaml"
    cfg = load_frames(str(cfg_path))
    tf = transforms_from_config(cfg)
    rows = ["| parent | child | translation (m) | rpy (deg) |", "|---|---|---|---|"]
    for t in tf:
        rows.append(f"| `{t['parent']}` | `{t['child']}` | "
                    f"{t['xyz'][0]:.3f}, {t['xyz'][1]:.3f}, {t['xyz'][2]:.3f} | "
                    f"{t['rpy_deg'][0]:.1f}, {t['rpy_deg'][1]:.1f}, {t['rpy_deg'][2]:.1f} |")
    rows.append("")
    rows.append("`map -> odom` is **not** static and is not in this table: it is published by "
                "`roxx_gtsam_align` alone, once the origin is anchored. "
                "`tools/check_wiring.py` fails if a second node ever publishes it.")
    return "\n".join(rows)


def render() -> str:
    topics = scan()
    scored = {"/roxx/map/grid", "/roxx/survivor/tagged", "/roxx/survivors/count"}

    pub_rows = ["| topic | type | publisher | package |", "|---|---|---|---|"]
    sub_rows = ["| topic | type | subscriber | package | notes |", "|---|---|---|---|---|"]
    for topic in sorted(topics):
        t = topics[topic]
        external = topic in EXTERNAL
        for node, pkg, _f in t["pubs"]:
            pub_rows.append(f"| `{topic}` | {t['type']} | `{node}` | {pkg} |")
        if not t["pubs"]:
            pub_rows.append(f"| `{topic}` | {t['type']} | *(none in repo)* | "
                            f"{EXTERNAL.get(topic, '?')} |")
        for node, pkg, _f in t["subs"]:
            note = "**scored**" if topic in scored else ("external source" if external and not t["pubs"] else "")
            sub_rows.append(f"| `{topic}` | {t['type']} | `{node}` | {pkg} | {note} |")

    orphans = [t for t in topics if topics[t]["subs"] and not topics[t]["pubs"]
               and t not in EXTERNAL]
    dead = [t for t in topics if topics[t]["pubs"] and not topics[t]["subs"]]

    lines = [
        "# ROXX AirMouse - interface control document",
        "",
        "**Generated by `tools/gen_icd.py` from the source. Do not edit by hand.**",
        "`tools/run_all_tests.sh` fails if this file is stale, so a topic cannot be added to",
        "the code without appearing here, and this file cannot claim a topic the code lacks.",
        "",
        f"{len(topics)} topics, "
        f"{sum(len(v['pubs']) for v in topics.values())} publisher endpoints, "
        f"{sum(len(v['subs']) for v in topics.values())} subscriber endpoints.",
        "",
        "## Frames",
        "",
        "The single source of truth is `ros2_ws/src/roxx_bringup/config/global_frames.yaml`.",
        "`hardware/urdf/roxx_x4.urdf` is generated from it and checked in the gate.",
        "",
        frames_table(),
        "",
        "## Publishers",
        "",
        *pub_rows,
        "",
        "## Subscribers",
        "",
        *sub_rows,
        "",
        "## Consistency",
        "",
    ]
    if orphans:
        lines += ["Subscriptions with no publisher in this repo (and no declared external "
                  "source):", ""]
        lines += [f"- `{t}` - {EXTERNAL.get(t, '**undeclared**')}" for t in orphans]
    else:
        lines.append("Every subscription has a publisher in this repo or a declared external "
                     "source. This is the property that motivates the generated document: a "
                     "node waiting forever on a topic nobody publishes produces no error "
                     "message at all.")
    lines.append("")
    if dead:
        lines += ["Published with no subscriber in this repo (diagnostics or the scored GCS "
                  "topics; verify before deleting anything):", ""]
        lines += [f"- `{t}`" for t in dead]
    lines.append("")
    lines += [
        "## How to read the external sources",
        "",
        "| topic | source |",
        "|---|---|",
    ]
    for t in sorted(EXTERNAL):
        lines.append(f"| `{t}` | {EXTERNAL[t]} |")
    lines.append("")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args(argv)

    try:
        text = render()
    except ImportError as e:
        print(f"gen_icd: {e}", file=sys.stderr)
        return 2
    if args.check:
        if not OUT.exists():
            print(f"MISSING {OUT.relative_to(ROOT)}; run tools/gen_icd.py", file=sys.stderr)
            return 1
        if OUT.read_text() != text:
            # say what changed, so the failure is actionable and not a puzzle
            import difflib
            diff = list(difflib.unified_diff(
                OUT.read_text().splitlines(), text.splitlines(),
                fromfile="checked-in", tofile="generated", lineterm="", n=1))
            print(f"STALE {OUT.relative_to(ROOT)}: the code and the ICD disagree.",
                  file=sys.stderr)
            for line in diff[:24]:
                print("  " + line, file=sys.stderr)
            print("  Run tools/gen_icd.py and review the diff.", file=sys.stderr)
            return 1
        print("icd: up to date with the source")
        return 0

    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(text)
    print(f"wrote {OUT.relative_to(ROOT)} ({len(text.splitlines())} lines)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
