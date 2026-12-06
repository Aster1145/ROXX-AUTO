#!/usr/bin/env python3
"""Survivor detection node: OAK-D RGB + depth -> tagged survivors on the 1 m grid.

Pipeline (one frame, ~15 Hz on the Q6A with YOLOv6n -- on the Q6A's own 12 TOPS NPU):

    /oakd/rgb/image_raw ──► YOLOv6n (VPU)  ──► boxes  ──┐
    /oakd/stereo/image_raw + /oakd/depth ──► depth  ────┤
                                                         ├─► DepthProjector ──►
    /roxx/odom/fused + /roxx/localisation/trustworthy ───┘        │
                                                                  ▼
                                              SurvivorDeduplicator (XY NMS)
                                                                  │
                                                                  ▼
                                          SurvivorMapReporter ──► /roxx/survivor/tagged
                                                              ──► /roxx/survivor/ready

Design rules enforced here, each with a scoring consequence:

* **Never publish a tag while localisation is untrusted.**  A tag derived from a
  0.5 m pose error is in the wrong grid cell, which is worth 0 marks -- and worse,
  it consumes one of the six reportable slots.  Holding the observation until
  localisation recovers costs a few seconds; publishing it costs 40 marks.
* **Never publish a tag from a single frame.**  One frame of a YOLO false positive
  becomes a permanent tag otherwise, and tags are never withdrawn.
* **Stop reporting at six well-separated tags.**  The score is capped at six, and a
  seventh tag can only displace a real one.
* **Report the grid reference we computed onboard.**  The jury scores the reference on
  the map; deriving it in the GCS would make the two disagree whenever the GCS and the
  drone disagree about the grid origin.

The node degrades gracefully: without ``roxx_interfaces`` it publishes JSON strings, so
the whole pipeline can be exercised on a laptop or in CI with no ROS message build.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from typing import List, Optional, Tuple

# The mission kernel is a plain-python package; make it importable whether this node
# runs from an installed ROS workspace or straight from the source tree.
_HERE = os.path.dirname(os.path.abspath(__file__))
for _cand in (
    os.path.join(_HERE, "..", "..", "..", "roxx_core"),
    os.path.join(_HERE, "..", "..", "..", "..", "roxx_core"),
):
    if os.path.isdir(_cand) and _cand not in sys.path:
        sys.path.insert(0, os.path.abspath(_cand))

from roxx_core.grid import GridMap                     # noqa: E402
from roxx_core.survivor import CameraIntrinsics        # noqa: E402

from .depth_projection import CameraMount, DepthProjector  # noqa: E402
from .survivor_dedup import SurvivorDeduplicator       # noqa: E402
from .survivor_map_reporter import SurvivorMapReporter  # noqa: E402

try:                                                    # pragma: no cover
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import Bool, Int32, String
    _HAVE_ROS = True
except Exception:                                       # pragma: no cover
    _HAVE_ROS = False
    Node = object                            # type: ignore[misc,assignment]

try:                                                    # pragma: no cover
    from roxx_interfaces.msg import SurvivorDetection, SurvivorWorldXY
    _HAVE_MSGS = True
except Exception:                                       # pragma: no cover
    _HAVE_MSGS = False


class SurvivorDetectorCore:
    """All the logic, with no ROS in it, so it is testable and reusable.

    The ROS node below is a thin shell over this class.
    """

    def __init__(
        self,
        grid: GridMap,
        intrinsics: CameraIntrinsics,
        mount: Optional[CameraMount] = None,
        *,
        min_confidence: float = 0.40,
        target_survivors: int = 6,
        wall_test=None,
    ) -> None:
        self.grid = grid
        self.projector = DepthProjector(intrinsics, mount)
        self.dedup = SurvivorDeduplicator(
            min_confidence=min_confidence,
            max_survivors=target_survivors,
            wall_test=wall_test,
        )
        self.reporter = SurvivorMapReporter(grid, max_survivors=target_survivors)
        self.target_survivors = target_survivors

    # ------------------------------------------------------------------ input
    def on_detections(
        self,
        detections,
        depth_patch,
        pose_xy: Tuple[float, float],
        yaw_rad: float,
        altitude_m: float,
        t_s: float,
        *,
        localisation_trusted: bool,
    ) -> List[dict]:
        """Process one frame's detections.  Returns newly published tags."""
        if not localisation_trusted:
            return []

        for det in detections:
            if float(det.get("score", 0.0)) < self.dedup.registry.min_confidence:
                continue
            if det.get("class_label", "person") not in ("person", "survivor", "human"):
                continue
            obs = self.projector.project(
                det["bbox"], depth_patch, pose_xy, yaw_rad, altitude_m,
                detector_score=float(det["score"]),
            )
            if obs is None:
                continue
            self.dedup.observe(obs.x, obs.y, obs.confidence, t_s)

        tagged = self.dedup.tagged(self.grid)
        return self.reporter.update(tagged)

    @property
    def survivors_found(self) -> int:
        return len(self.reporter.all_tags())

    def is_search_complete(self) -> bool:
        return self.survivors_found >= self.target_survivors

    def status(self) -> dict:
        return {
            "survivors": self.survivors_found,
            "target": self.target_survivors,
            "merge": self.dedup.report.to_dict(),
            "summary": self.reporter.summary_line(),
        }


# --------------------------------------------------------------------------- #
#  ROS shell
# --------------------------------------------------------------------------- #
if _HAVE_ROS:                                            # pragma: no cover
    class SurvivorDetectorNode(Node):
        """ROS 2 wrapper.  Subscribes to sensors, calls SurvivorDetectorCore."""

        def __init__(self) -> None:
            super().__init__("survivor_detector")
            self.declare_parameter("min_confidence", 0.40)
            self.declare_parameter("target_survivors", 6)
            self.declare_parameter("grid_cell_m", 1.0)
            self.declare_parameter("grid_width", 15)
            self.declare_parameter("grid_height", 15)
            self.declare_parameter("grid_origin_x", -0.5)
            self.declare_parameter("grid_origin_y", -0.5)
            self.declare_parameter("mount_forward_m", 0.0739)
            self.declare_parameter("mount_left_m", 0.0)
            self.declare_parameter("mount_up_m", 0.0396)
            self.declare_parameter("mount_pitch_down_deg", 0.0)
            self.declare_parameter("altitude_m", 0.75)
            self.declare_parameter("model_path", "yolov6n_survivor.blob")

            grid = GridMap(
                width=int(self.get_parameter("grid_width").value),
                height=int(self.get_parameter("grid_height").value),
                cell_size=float(self.get_parameter("grid_cell_m").value),
                origin_xy=(
                    float(self.get_parameter("grid_origin_x").value),
                    float(self.get_parameter("grid_origin_y").value),
                ),
            )
            mount = CameraMount(
                forward_m=float(self.get_parameter("mount_forward_m").value),
                left_m=float(self.get_parameter("mount_left_m").value),
                up_m=float(self.get_parameter("mount_up_m").value),
                pitch_down_rad=math.radians(
                    float(self.get_parameter("mount_pitch_down_deg").value)
                ),
            )
            # A provisional intrinsics; replaced as soon as CameraInfo arrives.
            self.core = SurvivorDetectorCore(
                grid, CameraIntrinsics(), mount,
                min_confidence=float(self.get_parameter("min_confidence").value),
                target_survivors=int(self.get_parameter("target_survivors").value),
            )
            self.t_start = time.monotonic()
            self.pose_xy = (0.0, 0.0)
            self.yaw = 0.0
            self.trusted = False
            self.pending: List[dict] = []
            self.depth_patch: List[float] = []

            self.create_subscription(
                PoseWithCovarianceStamped, "/roxx/odom/fused", self._on_pose, 5)
            self.create_subscription(Bool, "/roxx/localisation/trustworthy",
                                     self._on_trust, 1)
            self.create_subscription(CameraInfo, "/oak/rgb/camera_info",
                                     self._on_camera_info, 1)
            # In the real stack a depthai node publishes detections; the blob is run
            # on the Myriad X, so this node never sees the raw RGB.
            self.create_subscription(String, "/oakd/detections_json",
                                     self._on_detections_json, 5)
            self.create_subscription(Image, "/roxx/oakd/depth_gated",
                                     self._on_depth, 1)

            latched = None
            try:
                from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
                latched = QoSProfile(depth=6,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                     reliability=ReliabilityPolicy.RELIABLE)
            except Exception:
                pass

            self.tagged_pub = self.create_publisher(
                String, "/roxx/survivor/tagged_json", latched or 6)
            self.status_pub = self.create_publisher(String, "/roxx/survivor/status", 5)
            # The mission manager's "have we found everything?" test, and the GCS's
            # headline number. Published from the deduplicated set, not from the raw
            # detection stream: an inflated count makes the mission return early with
            # survivors still unvisited.
            self.count_pub = self.create_publisher(Int32, "/roxx/survivors/count", latched)
            self.world_pub = None
            if _HAVE_MSGS:
                # Typed survivor positions for the NBV sampler. Without the interface
                # package the JSON topic still carries the scored data, so this is a
                # degraded run rather than a crashed one.
                self.world_pub = self.create_publisher(
                    SurvivorWorldXY, "/roxx/survivors/world", latched or 6)
            self.create_timer(1.0, self._republish)
            self.get_logger().info(
                "survivor_detector up: target %d survivors, grid %dx%d m cells"
                % (self.core.target_survivors, grid.width, grid.height))

        # ---- callbacks ------------------------------------------------
        def _on_pose(self, msg: PoseWithCovarianceStamped) -> None:
            self.pose_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
            q = msg.pose.pose.orientation
            self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        def _on_trust(self, msg: Bool) -> None:
            self.trusted = bool(msg.data)

        def _on_camera_info(self, msg: CameraInfo) -> None:
            self.core.projector = DepthProjector.from_camera_info(
                msg, self.core.projector.mount)

        def _on_depth(self, msg: Image) -> None:
            # Decode depth in the driver and hand us a flat list; see
            # roxx_drivers/oakd_pipeline_node.cpp.  Here we keep the newest frame.
            try:
                self.depth_patch = list(json.loads(msg.data.decode("utf-8")))
            except Exception:
                self.depth_patch = []

        def _on_detections_json(self, msg: String) -> None:
            try:
                dets = json.loads(msg.data)
            except Exception:
                return
            new_tags = self.core.on_detections(
                dets, self.depth_patch, self.pose_xy, self.yaw,
                float(self.get_parameter("altitude_m").value),
                time.monotonic() - self.t_start,
                localisation_trusted=self.trusted,
            )
            for tag in new_tags:
                self.get_logger().info(
                    "SURVIVOR id=%d at %s (%.2f, %.2f) obs=%d conf=%.2f"
                    % (tag["survivor_id"], tag["grid_ref"], tag["x"], tag["y"],
                       tag["observations"], tag["confidence"]))
                self.tagged_pub.publish(String(data=json.dumps(tag)))
            if self.core.is_search_complete():
                self.status_pub.publish(String(data=json.dumps({
                    "complete": True, "count": self.core.survivors_found})))

        def _republish(self) -> None:
            # 1 Hz full-set republish: a second line of defence for volatile
            # subscribers, and it keeps the GCS map honest if a tag is ever added.
            self.tagged_pub.publish(String(data=self.core.reporter.json()))
            self.status_pub.publish(String(data=json.dumps(self.core.status())))
            self._publish_counts()

        def _publish_counts(self) -> None:
            """The mission manager's and the NBV sampler's view of the confirmed set.

            Count and positions are published from the *reporter* (the deduplicated set),
            never from the raw detections: a count inflated by duplicates makes the
            mission manager decide it has found all six survivors and fly home with
            three, which is 120 points and two rooms.
            """
            tags = self.core.reporter.all_tags()
            count = Int32()
            count.data = len(tags)
            self.count_pub.publish(count)
            if self.world_pub is None:
                return
            for t in tags:
                m = SurvivorWorldXY()
                m.header.stamp = self.get_clock().now().to_msg()
                m.header.frame_id = "map"
                m.survivor_id = int(t["survivor_id"])
                m.x = float(t["x"])
                m.y = float(t["y"])
                m.grid_ref = str(t["grid_ref"])
                m.cell_i = int(t["cell_i"])
                m.cell_j = int(t["cell_j"])
                m.observations = int(t["observations"])
                m.confidence = float(t["confidence"])
                m.first_seen_s = float(t["first_seen_s"])
                m.last_seen_s = float(t["last_seen_s"])
                m.confirmed_in_person = bool(t["confirmed_in_person"])
                self.world_pub.publish(m)


def main(args=None) -> int:                              # pragma: no cover
    if not _HAVE_ROS:
        print("rclpy not available: this entry point needs a ROS 2 environment.",
              file=sys.stderr)
        return 1
    rclpy.init(args=args)
    node = SurvivorDetectorNode()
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
