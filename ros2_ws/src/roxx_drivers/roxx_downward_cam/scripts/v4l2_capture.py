#!/usr/bin/env python3
"""Publish the downward camera as ROS images.

    python3 v4l2_capture.py --selftest          # no ROS: did the camera open, at what fps?
    ros2 run roxx_downward_cam v4l2_capture.py  # publish on /roxx/downward/image_raw

WHY THIS IS A SCRIPT AND NOT A C++ NODE
---------------------------------------
The decision logic lives in `DownwardCamNode` (quality gate, staleness, exposure-lock
policy). This script only moves bytes: V4L2 buffers out, `sensor_msgs/Image` in. Two places
deciding what a frame *means* would be one too many, and a capture path that needs a
compiler is a capture path you cannot debug at the bench with the camera in your hand.

`--selftest` is the important half. It answers the three questions that matter before any
ROS is involved -- did the device open, what format did the driver actually give me, and
is it delivering frames fast enough for the landing gate's 0.20 s staleness budget.

FORMAT MATTERS
--------------
On the Q6A the IMX708 through the MIPI CSI pipeline usually gives YUYV at 480x480, not
GREY. Publishing
those packed bytes under an `rgb8` label makes the quality gate report `too_blurry` on a
perfectly sharp frame, because the Y/U/Y/V pairs are interpreted as three colour channels.
So the conversion happens here, where the format knowledge lives, and the *negotiated*
format is logged rather than the requested one -- a driver silently substituting 640x480
for 480x480 changes what the corner test means.
"""

from __future__ import annotations

import argparse
import sys
import time


def yuyv_to_rgb(data: bytes, width: int, height: int) -> bytes:
    """YUYV 4:2:2 -> packed RGB8 (BT.601, integer). Testable without a camera.

    A short buffer is padded rather than raised on. V4L2 hands back a short `bytesused` at
    the end of a stream and after a torn frame, and an IndexError here would kill the
    capture loop -- which the landing gate then reports as `camera_stalled`, pointing the
    operator at the camera when the bug is in the converter. The padding is Y=0x10 with
    neutral chroma, i.e. BT.601 black, and it occupies a region the marker is never in.
    """
    need = width * height * 2
    if len(data) < need:
        data = data + b"\x10" * (need - len(data))
    out = bytearray(width * height * 3)
    o = 0
    for i in range(0, need, 4):
        y0, u, y1, v = data[i], data[i + 1], data[i + 2], data[i + 3]
        d, e = u - 128, v - 128
        for y in (y0, y1):
            c = y - 16
            r = (298 * c + 409 * e + 128) >> 8
            g = (298 * c - 100 * d - 208 * e + 128) >> 8
            b = (298 * c + 516 * d + 128) >> 8
            out[o] = 0 if r < 0 else (255 if r > 255 else r)
            out[o + 1] = 0 if g < 0 else (255 if g > 255 else g)
            out[o + 2] = 0 if b < 0 else (255 if b > 255 else b)
            o += 3
    return bytes(out)


class Capture:
    """Four-buffer V4L2 mmap capture.

    Four, not two: at 30 Hz two buffers leave no slack for a 20 ms scheduling hiccup on a
    Pi that is also running Cartographer, and a missed frame in the landing gate is
    reported as `camera_stalled` for one frame -- which the landing controller acts on.
    """

    def __init__(self, device: str, width: int, height: int, fourcc: bytes = b"YUYV"):
        import os
        self._os = os
        try:
            import v4l2  # noqa: F401
        except ImportError as e:
            raise OSError(
                "python3-v4l2 is not installed (sudo apt install python3-v4l2). "
                "The alternative is `v4l2-ctl --stream-mmap`, but then the format "
                "negotiation below has to be redone by hand, and it is the part that "
                "goes wrong."
            ) from e
        self.fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
        self.buffers = []
        self._negotiate(width, height, fourcc)

    def _xioctl(self, req, arg):
        import fcntl
        fcntl.ioctl(self.fd, req, arg)

    def _negotiate(self, width: int, height: int, fourcc: bytes) -> None:
        import struct
        from v4l2 import (V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_CAP_VIDEO_CAPTURE,
                          V4L2_FIELD_NONE, V4L2_MEMORY_MMAP, VIDIOC_QBUF,
                          VIDIOC_QUERYBUF, VIDIOC_QUERYCAP, VIDIOC_REQBUFS,
                          VIDIOC_S_FMT, v4l2_buffer, v4l2_capability, v4l2_format,
                          v4l2_requestbuffers)

        cap = v4l2_capability()
        self._xioctl(VIDIOC_QUERYCAP, cap)
        if not (cap.capabilities & V4L2_CAP_VIDEO_CAPTURE):
            raise OSError(f"{cap.card.decode(errors='replace')} is not a capture device")

        fmt = v4l2_format()
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        fmt.fmt.pix.width = width
        fmt.fmt.pix.height = height
        fmt.fmt.pix.pixelformat = struct.unpack("I", fourcc)[0]
        fmt.fmt.pix.field = V4L2_FIELD_NONE
        self._xioctl(VIDIOC_S_FMT, fmt)
        # What the driver chose, not what was asked for.
        self.width = fmt.fmt.pix.width
        self.height = fmt.fmt.pix.height
        self.pixelformat = struct.pack("I", fmt.fmt.pix.pixelformat).decode(errors="replace")
        self.stride = fmt.fmt.pix.bytesperline or self.width * 2

        req = v4l2_requestbuffers()
        req.count = 4
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        req.memory = V4L2_MEMORY_MMAP
        self._xioctl(VIDIOC_REQBUFS, req)
        if req.count < 2:
            raise OSError(f"need at least 2 buffers, driver gave {req.count}")

        for i in range(req.count):
            buf = v4l2_buffer()
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            buf.memory = V4L2_MEMORY_MMAP
            buf.index = i
            self._xioctl(VIDIOC_QUERYBUF, buf)
            import mmap
            m = mmap.mmap(self.fd, buf.length, mmap.MAP_SHARED,
                          mmap.PROT_READ | mmap.PROT_WRITE, offset=buf.m.offset)
            self.buffers.append((buf, m))
            self._xioctl(VIDIOC_QBUF, buf)

    def stream_on(self) -> None:
        from v4l2 import V4L2_BUF_TYPE_VIDEO_CAPTURE, VIDIOC_STREAMON
        self._xioctl(VIDIOC_STREAMON, V4L2_BUF_TYPE_VIDEO_CAPTURE)

    def stream_off(self) -> None:
        from v4l2 import V4L2_BUF_TYPE_VIDEO_CAPTURE, VIDIOC_STREAMOFF
        try:
            self._xioctl(VIDIOC_STREAMOFF, V4L2_BUF_TYPE_VIDEO_CAPTURE)
        except OSError:
            pass

    def read(self, timeout_s: float = 1.0):
        """One frame as (bytes, width, height), or None on timeout."""
        import select
        from v4l2 import (V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_MMAP, VIDIOC_DQBUF,
                          VIDIOC_QBUF, v4l2_buffer)

        r, _, _ = select.select([self.fd], [], [], timeout_s)
        if not r:
            return None
        buf = v4l2_buffer()
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        buf.memory = V4L2_MEMORY_MMAP
        self._xioctl(VIDIOC_DQBUF, buf)
        _, m = self.buffers[buf.index]
        data = bytes(m[:buf.bytesused])
        self._xioctl(VIDIOC_QBUF, buf)
        return data, self.width, self.height


def selftest(device: str, width: int, height: int, seconds: float) -> int:
    try:
        cap = Capture(device, width, height)
    except OSError as e:
        print(f"cannot open {device}: {e}", file=sys.stderr)
        print("  check: ls -l /dev/video*; v4l2-ctl --list-devices; is another process "
              "holding it?", file=sys.stderr)
        return 1

    print(f"negotiated {cap.width}x{cap.height} {cap.pixelformat} stride {cap.stride}")
    if (cap.width, cap.height) != (width, height):
        print(f"  WARNING: asked for {width}x{height}, got {cap.width}x{cap.height}. The "
              f"quality gate's thresholds are calibrated on square frames; a 4:3 frame "
              f"changes what 'one edge' means to the structure test.")

    cap.stream_on()
    t0 = time.time()
    last = t0
    n = 0
    gaps = []
    while time.time() - t0 < seconds:
        frame = cap.read()
        if frame is None:
            print("  timeout waiting for a frame", file=sys.stderr)
            break
        n += 1
        now = time.time()
        gaps.append(now - last)
        last = now
    cap.stream_off()

    dt = time.time() - t0
    fps = n / dt if dt > 0 else 0.0
    gaps.sort()
    p50 = gaps[len(gaps) // 2] * 1000 if gaps else 0.0
    p99 = gaps[min(len(gaps) - 1, int(len(gaps) * 0.99))] * 1000 if len(gaps) > 1 else p50
    print(f"{n} frames in {dt:.1f}s = {fps:.1f} fps "
          f"(inter-frame p50 {p50:.1f} ms, p99 {p99:.1f} ms)")

    if fps < 20.0:
        print("  FAIL: below 20 fps. The landing gate rejects frames older than 0.20 s, so "
              "at this rate it will report camera_stalled during a normal descent.")
        return 1
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", default="/dev/video0")
    ap.add_argument("--width", type=int, default=480)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--seconds", type=float, default=5.0, help="with --selftest")
    ap.add_argument("--selftest", action="store_true",
                    help="open the camera, report the negotiated format and fps, publish nothing")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest(args.device, args.width, args.height, args.seconds)

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
    except ImportError:
        print("rclpy not available. Use --selftest to check the camera without ROS.",
              file=sys.stderr)
        return 1

    rclpy.init()
    node = Node("v4l2_capture")
    device = node.declare_parameter("device", args.device).value
    width = node.declare_parameter("image_width", args.width).value
    height = node.declare_parameter("image_height", args.height).value
    fmt = str(node.declare_parameter("format", "yuyv").value).lower()
    pub = node.create_publisher(Image, "/roxx/downward/image_raw", qos_profile_sensor_data)

    fourcc = b"GREY" if fmt == "grey" else b"YUYV"
    try:
        cap = Capture(device, width, height, fourcc)
    except OSError as e:
        node.get_logger().error(f"cannot open {device}: {e}")
        rclpy.shutdown()
        return 1

    node.get_logger().info(
        f"capturing {cap.width}x{cap.height} {cap.pixelformat} on {device}"
        + ("" if (cap.width, cap.height) == (width, height)
           else f" (requested {width}x{height}: the driver substituted)"))
    cap.stream_on()
    try:
        while rclpy.ok():
            frame = cap.read(timeout_s=0.5)
            if frame is None:
                continue
            data, w, h = frame
            msg = Image()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = "down_cam_link_optical"
            msg.width, msg.height = w, h
            if cap.pixelformat.startswith("YUYV"):
                msg.encoding = "rgb8"
                msg.data = yuyv_to_rgb(data, w, h)
                msg.step = w * 3
            elif cap.pixelformat.startswith("GREY"):
                msg.encoding = "mono8"
                msg.data = data
                msg.step = w
            else:
                node.get_logger().warn(f"unsupported format {cap.pixelformat}; dropping")
                continue
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        cap.stream_off()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
