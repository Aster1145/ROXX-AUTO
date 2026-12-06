#!/usr/bin/env python3
"""Publish the static transforms declared in ``global_frames.yaml``.

There is exactly one place that knows the camera mount offset, the lidar height and
the optical-frame rotation: the YAML file.  Both the URDF and this publisher read it,
so the simulated drone and the real drone cannot disagree about where the camera is.

Using one source matters more than it sounds.  A 100 mm camera offset mis-modelled
in the URDF but correct in the detector shifts every survivor tag by 100 mm along the
flight direction, invisible on a map thumbnail, and half a grid cell at 3 m range.

WHAT THIS DOES *NOT* PUBLISH
----------------------------
`map -> odom` is not here and must never be here: roxx_gtsam_align owns it, and a
static publisher that also emitted it would race the estimator.  See
roxx_gtsam_align/include/roxx_gtsam_align/anchor_estimator.hpp.

Run standalone (no ROS needed) to sanity-check the numbers:

    python3 static_frames_publisher.py --print
    python3 static_frames_publisher.py --json      # machine-readable, for tests
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from typing import Dict, List, Tuple


def quat_from_rpy(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """RPY (rad) -> quaternion (x, y, z, w), REP-103 fixed-axis roll-pitch-yaw."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    w = cr * cp * cy + sr * sp * sy
    return (x, y, z, w)


def _default_config_path() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    # Installed layout: share/roxx_bringup/launch/ -> share/roxx_bringup/config/
    return os.path.join(os.path.dirname(here), "config", "global_frames.yaml")


def load_frames(path: str) -> Dict:
    """Load ``global_frames.yaml``.

    PyYAML is present on every ROS 2 Jazzy image, so the real parser is the normal path.
    There used to be a hand-rolled fallback so that ``--print`` worked on a laptop with
    nothing installed. It silently produced a *different* tree for this file -- it could
    not read the list of mappings under ``static_transforms`` and returned no transforms
    at all -- and the generated URDF lost every frame. A fallback that returns a plausible
    but wrong answer is worse than an honest ImportError, because the wrong answer gets
    committed.

    So: PyYAML, or a clear error that says what to install.
    """
    try:
        import yaml  # type: ignore
    except ImportError as e:
        raise ImportError(
            "PyYAML is required to read global_frames.yaml: "
            "`sudo apt install python3-yaml` (python3-yaml is a dependency of every "
            "ROS 2 image this stack runs on)."
        ) from e
    with open(path, "r", encoding="utf-8") as fh:
        doc = yaml.safe_load(fh)
    if not isinstance(doc, dict):
        raise ValueError(f"{path}: expected a mapping at the top level")
    return doc


def _scalar(text: str):
    text = text.strip()
    if text.startswith("[") and text.endswith("]"):
        return [_scalar(p) for p in text[1:-1].split(",") if p.strip()]
    if text in ("true", "True"):
        return True
    if text in ("false", "False"):
        return False
    try:
        return float(text) if "." in text or "e" in text.lower() else int(text)
    except ValueError:
        return text.strip("'\"")


def transforms_from_config(cfg: Dict) -> List[Dict]:
    """Turn the YAML into a list of ``{parent, child, xyz, rpy_deg, quat}`` dicts.

    The transforms live under ``roxx_frames.static_transforms`` as an explicit list,
    rather than as a parent->child nest, because the list form says in one glance what
    the tree is: six edges, all rooted at base_link. A nested form hides the fact that
    ``oakd_link_optical`` hangs off ``oakd_link`` and not off base_link, which is exactly
    the mistake that puts the optical rotation in the wrong order.
    """
    frames = cfg.get("roxx_frames", cfg) or {}
    entries = frames.get("static_transforms") or []
    out: List[Dict] = []
    for spec in entries:
        if not isinstance(spec, dict) or "parent" not in spec or "child" not in spec:
            continue
        xyz = list(spec.get("translation", [0.0, 0.0, 0.0]))
        rpy_deg = list(spec.get("rpy_deg", [0.0, 0.0, 0.0]))
        rpy = [math.radians(v) for v in (rpy_deg + [0.0, 0.0, 0.0])[:3]]
        out.append({
            "parent": spec["parent"],
            "child": spec["child"],
            "xyz": [float(v) for v in (xyz + [0.0, 0.0, 0.0])[:3]],
            "rpy_deg": [float(v) for v in (rpy_deg + [0.0, 0.0, 0.0])[:3]],
            "quat": quat_from_rpy(*rpy),
        })
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", default=_default_config_path())
    ap.add_argument("--print", action="store_true", help="print the transform tree")
    ap.add_argument("--json", action="store_true", help="print machine-readable JSON")
    args = ap.parse_args(argv)

    cfg = load_frames(args.config)
    tf = transforms_from_config(cfg)

    if args.json:
        print(json.dumps(tf, indent=2))
        return 0
    if args.print or not args.config:
        for t in tf:
            print(f"{t['parent']:>16s} -> {t['child']:<20s} "
                  f"xyz={t['xyz']} rpy_deg={t['rpy_deg']}")
        return 0

    # ---- live publishing -------------------------------------------------
    try:
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import TransformStamped
        from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
    except ImportError:
        print("rclpy not available; run with --print for the offline check",
              file=sys.stderr)
        return 1

    rclpy.init()
    node = Node("static_frames")
    broadcaster = StaticTransformBroadcaster(node)
    msgs = []
    for t in tf:
        m = TransformStamped()
        m.header.stamp = node.get_clock().now().to_msg()
        m.header.frame_id = t["parent"]
        m.child_frame_id = t["child"]
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = t["xyz"]
        (m.transform.rotation.x, m.transform.rotation.y,
         m.transform.rotation.z, m.transform.rotation.w) = t["quat"]
        msgs.append(m)
    broadcaster.sendTransform(msgs)
    node.get_logger().info(f"published {len(msgs)} static transforms")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
