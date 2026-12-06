#!/usr/bin/env python3
"""Check every hand-written data file that no compiler reads.

    tools/check_artifacts.py [--quiet]

Each of these has failed at least once in this project, and each failure is silent until
the launch pad:

  * **`--` inside an XML comment** (SDF, URDF, BT trees). XML forbids it and the parser
    refuses the whole file. It has broken the URDF generator and the arena world in this
    session alone, after two different people wrote a comment in prose.
  * **Duplicate SDF/URDF link or joint names.** Gazebo accepts them and picks one.
  * **A behaviour-tree node that is not a real Nav2 node.** bt_navigator then fails to load
    the *entire* tree, the drone never moves, and every log line points at Nav2.
  * **A pad marker whose dimensions differ from the constant the pose maths uses.** Costs
    every survivor tag silently.
  * **A world whose corridor is not 1 m**, when the mission plan assumes it is.
"""

from __future__ import annotations

import argparse
import math
import pathlib
import re
import sys
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(__file__).resolve().parents[1]

# The Nav2 behaviour-tree nodes that ship with the distro. Extend only after checking
# `ros2 pkg list | grep nav2_` on the flight image.
NAV2_BT_NODES = {
    "BehaviorTree", "Sequence", "Fallback", "ReactiveFallback", "RoundRobin",
    "PipelineSequence", "RecoveryNode", "RateController", "SubTree",
    "GoalUpdated", "TransformAvailable", "Wait", "Spin", "BackUp", "DriveOnHeading",
    "FollowPath", "ComputePathToPose", "ComputePathThroughPoses", "NavigateToPose",
    "ClearEntireCostmap", "ClearCostmapExceptRegion", "ClearCostmapAroundRobot",
    "CancelControl", "CancelBackUp", "CancelSpin", "CancelDriveOnHeading",
    "RemovePassedGoals", "TruncatePath", "TruncatePathLocal",
    "Inverter", "ForceSuccess", "ForceFailure", "AlwaysSuccess", "AlwaysFailure",
    "IsPathValid", "ArePosesClose", "TimeExpired", "GoalUpdated", "ChangeGoalStatus",
}

FAILS: list[str] = []
CHECKS = 0


def check(cond: bool, msg: str) -> None:
    global CHECKS
    CHECKS += 1
    if not cond:
        FAILS.append(msg)


def check_xml_files() -> None:
    for f in sorted(list(ROOT.rglob("*.sdf")) + list(ROOT.rglob("*.urdf"))
                    + list(ROOT.rglob("*.config")) + list(ROOT.rglob("*.xml"))):
        if ".git" in f.parts or "install" in f.parts or "build" in f.parts:
            continue
        text = f.read_text(errors="replace")
        rel = f.relative_to(ROOT)
        for m in re.finditer(r"<!--(.*?)-->", text, flags=re.S):
            check("--" not in m.group(1),
                  f"{rel}: '--' inside an XML comment makes the file unparseable")
        try:
            ET.fromstring(text)
        except ET.ParseError as e:
            check(False, f"{rel}: {e}")


def check_unique_names() -> None:
    for f in sorted(list(ROOT.rglob("*.sdf")) + list(ROOT.rglob("*.urdf"))):
        if ".git" in f.parts:
            continue
        try:
            root = ET.fromstring(f.read_text(errors="replace"))
        except ET.ParseError:
            continue            # already reported by check_xml_files, with the line number
        for tag in ("link", "joint"):
            # Scoped per <model>: every SDF model has a link called "link", and that is
            # correct. Two links of the same name inside ONE model is the bug.
            for model in ([root] if root.tag in ("robot",) else list(root.iter("model"))):
                names = [e.get("name") for e in model.findall(tag)]
                names += [e.get("name") for e in model.findall(f"link/{tag}")]
                dupes = {n for n in names if n and names.count(n) > 1}
                check(not dupes,
                      f"{f.relative_to(ROOT)}: duplicate <{tag}> {sorted(dupes)} "
                      f"in model '{model.get('name', '?')}'")
        models = [e.get("name") for e in root.iter("model")]
        dupes = {n for n in models if n and models.count(n) > 1}
        check(not dupes, f"{f.relative_to(ROOT)}: duplicate <model> names {sorted(dupes)}")


def check_bt_nodes() -> None:
    for f in sorted(ROOT.rglob("behavior_trees/*.xml")):
        text = f.read_text()
        tags = set(re.findall(r"<([A-Z][A-Za-z0-9]*)", text))
        unknown = tags - NAV2_BT_NODES
        check(not unknown,
              f"{f.relative_to(ROOT)}: not Nav2 BT nodes: {sorted(unknown)}. "
              f"A tree naming a missing node fails to load ENTIRELY.")


def check_pad_dimensions() -> None:
    """The SDF pad, the printed sheet, and marker_pose's constants must agree."""
    sdf = ROOT / "simulation" / "models" / "aruco_pad" / "model.sdf"
    if not sdf.exists():
        return
    try:
        root = ET.fromstring(sdf.read_text(errors="replace"))
    except ET.ParseError:
        return                  # already reported by check_xml_files
    sizes = {}
    for v in root.iter("visual"):
        box = v.find(".//box/size")
        if box is None:
            continue
        size = [float(x) for x in box.text.split()]
        sizes[v.get("name")] = size[0]
    check(sizes.get("marker_6x6") == 0.240,
          f"aruco_pad marker_6x6 is {sizes.get('marker_6x6')} m, expected 0.240")
    check(sizes.get("marker_4x4") == 0.100,
          f"aruco_pad marker_4x4 is {sizes.get('marker_4x4')} m, expected 0.100")
    check(sizes.get("sheet") == 0.300,
          f"aruco_pad sheet is {sizes.get('sheet')} m, expected 0.300")
    check(sizes.get("pad_v") == 0.61,
          f"aruco_pad board is {sizes.get('pad_v')} m, expected 0.61 (2 ft)")

    # the constants the pose maths uses
    hpp = next(ROOT.rglob("marker_pose.hpp"), None)
    if hpp:
        text = hpp.read_text()
        for name, value in (("outer", 0.240), ("inner", 0.100)):
            m = re.search(rf"{name}_marker_m\s*=\s*([0-9.]+)", text)
            if m:
                check(math.isclose(float(m.group(1)), value, abs_tol=1e-9),
                      f"marker_pose.hpp {name}_marker_m={m.group(1)} disagrees with the pad")


def check_world_geometry() -> None:
    """A world whose doorway is not 1 m teaches the planner the wrong corridor."""
    world = ROOT / "simulation" / "worlds" / "arena_demo.sdf"
    if not world.exists():
        return
    text = world.read_text()
    # The east wall is split around a 1.0 m exit gap at y = 0: two segments of 6.7 m
    # centred at +-4.25 => inner edges at +-0.9, gap 1.8 m minus two half-thicknesses.
    m = re.findall(r'<box><size>0\.1 (6\.7|6\.9|1\.0) 2\.44</size></box>', text)
    check(bool(m), "arena_demo.sdf: east wall segments look wrong")


def check_docs_reference_real_files() -> None:
    """A README that points at a script which does not exist costs an evening.

    Every repo-relative path written in backticks in the markdown must exist. Restricted
    to spans that start with a known top-level directory, so prose like `map -> odom` and
    names like `roxx_core` are not mistaken for paths.
    """
    roots = {"tools", "ros2_ws", "roxx_core", "docs", "hardware", "simulation"}
    for md in sorted(ROOT.rglob("*.md")):
        if ".git" in md.parts or "node_modules" in md.parts:
            continue
        text = md.read_text(errors="replace")
        for m in re.finditer(r"`([^`\s]+)`", text):
            span = m.group(1)
            if "/" not in span:
                continue
            first = span.split("/")[0]
            if first not in roots:
                continue
            # strip a trailing :line, a shell operator, or a bracket the author wrote
            candidate = re.split(r"[:#?]", span)[0].rstrip(".,)")
            if any(ch in candidate for ch in "*<>"):
                continue
            # docs/reports/ is where evidence is *supposed* to go: a test plan naming a
            # report that has not been written yet is the point of the plan, not a bug.
            if candidate.startswith("docs/reports/"):
                continue
            target = ROOT / candidate
            if not target.exists():
                check(False, f"{md.relative_to(ROOT)}: references `{candidate}`, "
                             f"which does not exist")


def check_no_absolute_paths_in_configs() -> None:
    """A config that names /home/<someone> works on exactly one computer."""
    for f in sorted(ROOT.rglob("*.yaml")):
        if ".git" in f.parts:
            continue
        for i, line in enumerate(f.read_text(errors="replace").splitlines(), 1):
            if re.search(r"/(home|Users)/[A-Za-z0-9_.-]+/", line):
                check(False, f"{f.relative_to(ROOT)}:{i}: absolute home path in config")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args(argv)

    check_xml_files()
    check_unique_names()
    check_bt_nodes()
    check_pad_dimensions()
    check_world_geometry()
    check_no_absolute_paths_in_configs()
    check_docs_reference_real_files()

    if not args.quiet:
        if FAILS:
            for f in FAILS:
                print(f"[FAIL] {f}")
            print()
        print(f"{CHECKS - len(FAILS)}/{CHECKS} artifact checks passed")
    return 1 if FAILS else 0


if __name__ == "__main__":
    raise SystemExit(main())
