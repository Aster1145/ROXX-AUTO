#!/usr/bin/env python3
"""Publish confirmed survivor tags (latched) so a late GCS never misses them.

Split from the detector node on purpose: the detector can be restarted (a crashed
model load, a re-recorded blob) without losing the tag list, because this node holds
it.  It also means the tag list survives a detector crash, and a detector crash at
minute 20 must not cost 240 marks.
"""

from __future__ import annotations

import json
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
for _cand in (
    os.path.join(_HERE, "..", "..", "..", "roxx_core"),
    os.path.join(_HERE, "..", "..", "..", "..", "roxx_core"),
):
    if os.path.isdir(_cand) and _cand not in sys.path:
        sys.path.insert(0, os.path.abspath(_cand))

from roxx_core.grid import GridMap   # noqa: E402

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
except Exception:                                        # pragma: no cover
    rclpy = None
    Node = object                                        # type: ignore[misc,assignment]


class SurvivorMapReporterNode(Node):                     # pragma: no cover
    def __init__(self) -> None:
        super().__init__("survivor_map_reporter")
        self.declare_parameter("grid_cell_m", 1.0)
        self.declare_parameter("grid_width", 15)
        self.declare_parameter("grid_height", 15)
        self.declare_parameter("grid_origin_x", -0.5)
        self.declare_parameter("grid_origin_y", -0.5)

        self.grid = GridMap(
            width=int(self.get_parameter("grid_width").value),
            height=int(self.get_parameter("grid_height").value),
            cell_size=float(self.get_parameter("grid_cell_m").value),
            origin_xy=(float(self.get_parameter("grid_origin_x").value),
                       float(self.get_parameter("grid_origin_y").value)),
        )
        self.tags = {}

        latched = QoSProfile(
            depth=6,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.tag_pub = self.create_publisher(String, "/roxx/survivor/tagged", latched)
        self.create_subscription(String, "/roxx/survivor/tagged_json",
                                 self._on_tag, latched)
        self.create_timer(1.0, self._republish)
        self.get_logger().info("survivor_map_reporter up (latched, %dx%d grid)"
                               % (self.grid.width, self.grid.height))

    def _on_tag(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        items = payload.get("survivors") if isinstance(payload, dict) else None
        if items is None and isinstance(payload, dict) and "survivor_id" in payload:
            items = [payload]
        for item in items or []:
            self.tags[item["survivor_id"]] = item
        self._republish()

    def _republish(self) -> None:
        out = sorted(self.tags.values(), key=lambda t: t.get("grid_ref", ""))
        self.tag_pub.publish(String(data=json.dumps(
            {"count": len(out), "survivors": out}, separators=(",", ":"))))


def main(args=None) -> int:                              # pragma: no cover
    if rclpy is None:
        print("rclpy not available", file=sys.stderr)
        return 1
    rclpy.init(args=args)
    node = SurvivorMapReporterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":                               # pragma: no cover
    sys.exit(main())
