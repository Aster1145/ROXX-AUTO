#!/usr/bin/env python3
"""Publish the static transforms declared in ``global_frames.yaml``.

There is exactly one place that knows the camera mount offset, the lidar height and
the optical-frame rotation: the YAML file.  Both the URDF and this publisher read it,
so the simulated drone and the real drone cannot disagree about where the camera is.

Using one source matters more than it sounds.  A 100 mm camera offset mis-modelled
in the URDF but correct in the detector shifts every survivor tag by 100 mm along the
flight direction -- invisible on a map thumbnail, and half a grid cell at 3 m range.

Run standalone (no ROS needed) to sanity-check the numbers:

    python3 static_frames_publisher.py --print
    python3 static_frames_publisher.py --json
"""

from __future__ import annotations

import argparse
import json
import math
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


def load_frames(path: str) -> Dict:
    """Load ``global_frames.yaml``.

    Uses PyYAML when it is installed (it always is on a ROS 2 system, it comes with
    ``python3-yaml``).  When it is not -- e.g. on a reviewer's laptop or in a bare
    CI image -- a small block-YAML parser handles the subset this file uses:
    nested mappings, block sequences of mappings, flow sequences of scalars,
    booleans, numbers and quoted strings.  It deliberately raises rather than
    guessing, so a config the parser cannot read is a loud failure and never a
    silently-misplaced camera.
    """
    try:
        import yaml  # type: ignore
        with open(path, "r", encoding="utf-8") as fh:
            return yaml.safe_load(fh)
    except ImportError:
        pass

    with open(path, "r", encoding="utf-8") as fh:
        lines = [
            (len(raw) - len(raw.lstrip()), raw.split("#", 1)[0].rstrip())
            for raw in fh
            if raw.split("#", 1)[0].strip()
        ]
    value, _ = _parse_block(lines, 0, lines[0][0])
    return value


def _parse_block(lines, idx: int, indent: int):
    """Parse one block at ``indent``.  Returns ``(value, next_index)``."""
    if idx >= len(lines):
        return {}, idx
    is_list = lines[idx][1].lstrip().startswith("- ")
    result = [] if is_list else {}

    while idx < len(lines) and lines[idx][0] == indent:
        text = lines[idx][1].strip()

        if is_list:
            if not text.startswith("- "):
                raise ValueError(f"expected a list item at line {idx}: {text!r}")
            item_text = text[2:].strip()
            item_indent = indent + 2
            if ":" in item_text.split("[")[0] and not item_text.startswith("["):
                # a mapping whose first key is on the dash line
                first_key, _, first_val = item_text.partition(":")
                item = {}
                if first_val.strip():
                    item[first_key.strip()] = _coerce(first_val)
                # nested keys of this item
                idx += 1
                if idx < len(lines) and lines[idx][0] > indent:
                    nested, idx = _parse_block(lines, idx, lines[idx][0])
                    if not isinstance(nested, dict):
                        raise ValueError(f"expected a mapping inside a list item at line {idx}")
                    item.update(nested)
                result.append(item)
                continue
            result.append(_coerce(item_text))
            idx += 1
            continue

        key, sep, rest = text.partition(":")
        if not sep:
            raise ValueError(f"expected 'key: value' at line {idx}: {text!r}")
        key = key.strip()
        rest = rest.strip()
        idx += 1
        if rest:
            result[key] = _coerce(rest)
            continue
        # nested block
        if idx < len(lines) and lines[idx][0] > indent:
            child, idx = _parse_block(lines, idx, lines[idx][0])
            result[key] = child
        else:
            result[key] = {}
    return result, idx


def _coerce(text: str):
    text = text.strip().strip('"')
    if text.startswith("[") and text.endswith("]"):
        inner = text[1:-1].strip()
        if not inner:
            return []
        return [_coerce(part) for part in inner.split(",")]
    if text.lower() in ("true", "false"):
        return text.lower() == "true"
    try:
        return int(text)
    except ValueError:
        pass
    try:
        return float(text)
    except ValueError:
        return text


def build_transforms(frames: Dict) -> List[Dict]:
    """Convert the YAML static_transforms into plain dicts with quaternions."""
    out: List[Dict] = []
    for tf in frames.get("roxx_frames", {}).get("static_transforms", []):
        rpy = tf.get("rpy_deg", [0.0, 0.0, 0.0])
        roll, pitch, yaw = (math.radians(v) for v in rpy)
        qx, qy, qz, qw = quat_from_rpy(roll, pitch, yaw)
        out.append(
            {
                "parent": tf["parent"],
                "child": tf["child"],
                "translation": [float(v) for v in tf.get("translation", [0, 0, 0])],
                "rotation": [qx, qy, qz, qw],
            }
        )
    return out


def _check_chain(transforms: List[Dict]) -> List[str]:
    """Every child must have exactly one parent, and the graph must be a tree."""
    problems: List[str] = []
    seen: Dict[str, str] = {}
    for tf in transforms:
        child = tf["child"]
        if child in seen:
            problems.append(f"{child} has two parents: {seen[child]} and {tf['parent']}")
        seen[child] = tf["parent"]
    # detect cycles
    for child in seen:
        path = [child]
        cur = seen.get(child)
        while cur is not None:
            if cur in path:
                problems.append("cycle in transform chain: " + " -> ".join(path + [cur]))
                break
            path.append(cur)
            cur = seen.get(cur)
    return problems


def main(argv: List[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--config",
        default="roxx_bringup/config/global_frames.yaml",
        help="path to global_frames.yaml",
    )
    ap.add_argument("--print", action="store_true", help="human-readable dump")
    ap.add_argument("--json", action="store_true", help="machine-readable dump")
    args = ap.parse_args(argv)

    try:
        frames = load_frames(args.config)
    except FileNotFoundError:
        print(f"config not found: {args.config}", file=sys.stderr)
        return 2

    transforms = build_transforms(frames)
    problems = _check_chain(transforms)

    if args.json:
        print(json.dumps({"transforms": transforms, "problems": problems}, indent=2))
        return 1 if problems else 0

    if args.print or not (args.json or args.print):
        for tf in transforms:
            print(
                f"{tf['parent']:>12s} -> {tf['child']:<18s} "
                f"t={[round(v, 4) for v in tf['translation']]} "
                f"q={[round(v, 4) for v in tf['rotation']]}"
            )
        for p in problems:
            print(f"ERROR: {p}", file=sys.stderr)
        if not problems:
            print(f"OK: {len(transforms)} static transforms, chain is a tree")
    return 1 if problems else 0


# --------------------------------------------------------------------------- #
#  ROS node (only defined when rclpy is importable)
# --------------------------------------------------------------------------- #
def _run_ros_node() -> None:  # pragma: no cover - requires ROS 2
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.node import Node
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

    class StaticFramesPublisher(Node):
        def __init__(self) -> None:
            super().__init__("static_frames_publisher")
            self.declare_parameter("config_path", "")
            self.declare_parameter("roxx_frames.map", "map")
            path = self.get_parameter("config_path").value
            if not path:
                from ament_index_python.packages import get_package_share_directory
                path = get_package_share_directory("roxx_bringup") + "/config/global_frames.yaml"
            frames = load_frames(path)
            transforms = build_transforms(frames)
            problems = _check_chain(transforms)
            for p in problems:
                self.get_logger().error(f"transform chain problem: {p}")

            broadcaster = StaticTransformBroadcaster(self)
            msgs = []
            for tf in transforms:
                m = TransformStamped()
                m.header.stamp = self.get_clock().now().to_msg()
                m.header.frame_id = tf["parent"]
                m.child_frame_id = tf["child"]
                m.transform.translation.x = tf["translation"][0]
                m.transform.translation.y = tf["translation"][1]
                m.transform.translation.z = tf["translation"][2]
                (m.transform.rotation.x, m.transform.rotation.y,
                 m.transform.rotation.z, m.transform.rotation.w) = tf["rotation"]
                msgs.append(m)
            broadcaster.sendTransform(msgs)
            self.get_logger().info(
                f"published {len(msgs)} static transforms from {path}"
            )

    rclpy.init()
    node = StaticFramesPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        import rclpy  # noqa: F401
        _run_ros_node()
    except ImportError:
        sys.exit(main())
