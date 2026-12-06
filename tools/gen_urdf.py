#!/usr/bin/env python3
"""Generate the drone's URDF from the frame conventions file.

    tools/gen_urdf.py            # write hardware/urdf/roxx_x4.urdf
    tools/gen_urdf.py --check    # exit 1 if the checked-in URDF is out of date

WHY GENERATED, AND NOT HAND-WRITTEN
-----------------------------------
`roxx_bringup/config/global_frames.yaml` says, in so many words, that it is the authority
for every transform and that the URDF restates it. A comment cannot enforce that. The
camera mount appears in three places that must agree -- the YAML, the URDF, and (through
TF) every node's idea of where its pixels are -- and a 20 mm disagreement between them
moves every survivor tag by 20 mm. On a 1 m grid that is usually invisible and
occasionally exactly one cell, which is the worst kind of bug: it appears in the scored
run and not in the rehearsal.

So the relationship is the other way round: the URDF is built *from* the YAML, `--check`
fails the test suite when the two disagree, and nobody can hand-edit one without the
other noticing.

WHAT IS IN THE URDF AND WHAT IS NOT
-----------------------------------
Links and static joints only: base_link, the camera body and optical frames, the lidar, the
downward camera, the ToF and the IMU. No inertials, no collision geometry, no visuals.
This file's job is the transform tree. Mass properties, prop guards and the flight
controller's own model belong to the airframe package, and putting them here would mean
two places to edit the same drone.

The rotor links are present as *frames only*, because `roxx_landing_ctrl` needs the
airframe's half-extent to decide whether the pad is under the propellers or under the
pads, and a number that lives only in a C++ constant cannot be checked against the
hardware. The half-extent is read from `tools/roxx_airframe.py` -- never typed here.
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
FRAMES = ROOT / "ros2_ws" / "src" / "roxx_bringup" / "config" / "global_frames.yaml"
OUT = ROOT / "hardware" / "urdf" / "roxx_x4.urdf"

sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "roxx_bringup" / "launch"))
from static_frames_publisher import load_frames, transforms_from_config  # noqa: E402
sys.path.insert(0, str(ROOT / "tools"))
from roxx_airframe import AIRFRAME  # noqa: E402

HEADER = """<?xml version="1.0"?>
<!--
  GENERATED FILE. Do not edit.

  Produced by tools/gen_urdf.py from
      ros2_ws/src/roxx_bringup/config/global_frames.yaml
  Regenerate with `tools/gen_urdf.py`; `tools/run_all_tests.sh` fails if this file is stale
  (tools/gen_urdf.py check mode).

  Links and static joints only. Mass, collision and visual geometry live with the airframe
  model; this file exists so that the transform tree the nodes see is the same tree the
  mechanical drawing shows.
-->
<robot name="roxx_x4">
"""

FOOTER = """</robot>
"""


def link(name: str, indent: str = "  ") -> str:
    return f'{indent}<link name="{name}"/>\n'


def joint(parent: str, child: str, xyz, rpy_deg) -> str:
    x, y, z = xyz
    r, p, yw = rpy_deg
    import math
    return (
        f'  <joint name="{parent}_to_{child}" type="fixed">\n'
        f'    <parent link="{parent}"/>\n'
        f'    <child link="{child}"/>\n'
        f'    <origin xyz="{x:.6g} {y:.6g} {z:.6g}" '
        f'rpy="{math.radians(r):.6g} {math.radians(p):.6g} {math.radians(yw):.6g}"/>\n'
        f'  </joint>\n'
    )


def build() -> str:
    cfg = load_frames(str(FRAMES))
    tf = transforms_from_config(cfg)

    frames = cfg.get("roxx_frames", {})
    # Root plus every frame the YAML names but which has no static transform
    # (map/odom are published at run time; they must not be in the URDF as links
    # *of the robot*, or tf2 would have two sources for them).
    links = ["base_link"]
    for key in ("camera", "camera_optical", "lidar", "downward_cam", "tof", "imu"):
        name = frames.get(key)
        if name and name not in links:
            links.append(name)

    # Rotor frames: positions are the airframe's, distances only, and they exist so that
    # the landing controller's half-extent can be checked against a drawing. The value
    # comes from tools/roxx_airframe.py so there is one place to change it.
    half = AIRFRAME.half_extent_m
    rotors = {
        "rotor_fl": (half, half, 0.045),
        "rotor_fr": (half, -half, 0.045),
        "rotor_rl": (-half, half, 0.045),
        "rotor_rr": (-half, -half, 0.045),
    }
    for name in rotors:
        links.append(name)

    out = [HEADER]
    for name in links:
        out.append(link(name))
    out.append("\n")
    for name, xyz in rotors.items():
        out.append(
            f'  <joint name="base_link_to_{name}" type="fixed">\n'
            f'    <parent link="base_link"/>\n'
            f'    <child link="{name}"/>\n'
            f'    <origin xyz="{xyz[0]:.6g} {xyz[1]:.6g} {xyz[2]:.6g}" rpy="0 0 0"/>\n'
            f'  </joint>\n'
        )
    out.append("\n")
    for t in tf:
        out.append(joint(t["parent"], t["child"], t["xyz"], t["rpy_deg"]))
    out.append(FOOTER)
    text = "".join(out)

    # XML forbids "--" inside a comment and "<" or ">" outside a tag. This generator has
    # already shipped one URDF that no parser would read because a comment said "--".
    # Fail loudly here instead of at the launch pad.
    for chunk in re.findall(r"<!--(.*?)-->", text, flags=re.S):
        assert "--" not in chunk, "a comment contains '--', which XML forbids"
    return text


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true",
                    help="fail if the checked-in URDF differs from the generated one")
    args = ap.parse_args(argv)

    try:
        text = build()
    except ImportError as e:
        print(f"gen_urdf: {e}", file=sys.stderr)
        return 2
    if args.check:
        if not OUT.exists():
            print(f"MISSING {OUT.relative_to(ROOT)}; run tools/gen_urdf.py", file=sys.stderr)
            return 1
        if OUT.read_text() != text:
            print(f"STALE {OUT.relative_to(ROOT)}: frames have changed.\n"
                  f"      Run tools/gen_urdf.py and re-run the tests.", file=sys.stderr)
            return 1
        print("urdf: up to date with global_frames.yaml")
        return 0

    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(text)
    print(f"wrote {OUT.relative_to(ROOT)} ({len(text)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
