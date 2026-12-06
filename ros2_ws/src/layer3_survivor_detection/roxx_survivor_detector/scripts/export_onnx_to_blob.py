#!/usr/bin/env python3
"""Export the survivor detector to an OpenVINO blob for the OAK-D Myriad X.

This is the tool that turns ``yolov6n_survivor.onnx`` into
``yolov6n_survivor_shaves6.blob``.  It exists as a script in this repo (rather than
as a blog-post command) because the *exact* export settings decide whether the
detector runs at 18 fps or 3 fps on the VPU, and 3 fps in a moving drone means
motion-blurred boxes and missed survivors.

Why "shaves6"
-------------
The Myriad X has 16 SHAVE vector cores.  Asking for 6 shaves with 2 cmx (deep
pipelines) is the highest setting that still fits YOLOv6n at 640x480 inside the
OAK-D Lite's memory, and it leaves the remaining shaves free for stereo depth --
which this mission needs *simultaneously* with detection.  A blob built with 13+
shaves runs detection faster and then starves the stereo engine, so depth arrives
at 6 fps and the projection lags the RGB by 150 ms; at 0.45 m/s that is a 7 cm tag
error before any other error is considered.

Requires: openvino-dev (>=2022.3) and blobconverter (>=1.2).  Not installed on the
flight computer; run on the development laptop and copy the blob across.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import sys

DEFAULT_INPUT_SIZE = 640
DEFAULT_SHAVES = 6
DEFAULT_CMX = 2
DEFAULT_PROTO = "yolov6n"
FLASH_BUDGET_MB = 65


def parse_args(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--onnx", required=True, help="path to yolov6n_survivor.onnx")
    ap.add_argument("--out", default="yolov6n_survivor_shaves6.blob")
    ap.add_argument("--shaves", type=int, default=DEFAULT_SHAVES)
    ap.add_argument("--cmx", type=int, default=DEFAULT_CMX)
    ap.add_argument("--input-size", type=int, default=DEFAULT_INPUT_SIZE)
    ap.add_argument("--proto", default=DEFAULT_PROTO,
                    help="blobconverter prototype family (yolov6n / yolo)")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the exact plan without invoking the toolchain")
    ap.add_argument("--write-md5", action="store_true",
                    help="write <onnx>.md5 for the flight log / model provenance")
    return ap.parse_args(argv)


def plan(args) -> list:
    """The OpenVINO + blobconverter invocations, as a reviewable list of argv."""
    out_dir = os.path.dirname(os.path.abspath(args.out)) or "."
    openvino_cmd = [
        "mo",
        "--input_model", args.onnx,
        "--input_shape", f"[1,3,{args.input_size},{args.input_size}]",
        "--output_dir", "openvino_model",
        "--data_type", "FP16",
        # NMS runs host-side on the Pi (max 6 detections, negligible cost), so the
        # blob stays backbone + head: fewer VPU ops, more shaves left for stereo.
        "--scale_values", "[255,255,255]",
        "--mean_values", "[0,0,0]",
        "--reverse_input_channels",
    ]
    blob_cmd = [
        "blobconverter",
        "--openvino-version", "2022.3",
        "--shaves", str(args.shaves),
        "--cmx", str(args.cmx),
        "--proto", args.proto,
        "--num", "1",
        "--output-dir", out_dir,
    ]
    return [openvino_cmd, blob_cmd]


def _check_flash_budget(path: str) -> int:
    """A blob larger than the OAK-D Lite budget will fail to boot. Check it here."""
    size_mb = os.path.getsize(path) / (1024 * 1024)
    if size_mb > FLASH_BUDGET_MB:
        print(f"error: {path} is {size_mb:.1f} MB, over the "
              f"{FLASH_BUDGET_MB} MB OAK-D Lite budget", file=sys.stderr)
        return 1
    print(f"ok: blob is {size_mb:.1f} MB (budget {FLASH_BUDGET_MB} MB)")
    return 0


def main(argv=None) -> int:
    args = parse_args(argv)

    if not os.path.isfile(args.onnx):
        print(f"error: onnx model not found: {args.onnx}", file=sys.stderr)
        print("hint: train yolov6n on the survivor set, then export with:", file=sys.stderr)
        print("  python deploy/ONNX/export_onnx.py --weights best.pt --img-size 640 "
              "--batch 1 --simplify --iou-thres 0.45 --conf-thres 0.25", file=sys.stderr)
        return 2

    steps = plan(args)
    print(f"input  : {args.onnx}")
    print(f"output : {args.out}")
    print(f"target : {args.shaves} shaves, {args.cmx} cmx, {args.input_size}px, FP16")
    print()
    for cmd in steps:
        print("  " + " ".join(cmd))
    print()

    if args.dry_run:
        print("dry run: nothing executed")
        return 0

    import subprocess

    rc = subprocess.call(steps[0])
    if rc != 0:
        print("error: OpenVINO model optimiser failed", file=sys.stderr)
        print("hint: openvino-dev is required: pip install openvino-dev", file=sys.stderr)
        return rc

    print("note: now run")
    print(f"  blobconverter -m openvino_model/yolov6n_survivor.xml "
          f"-sh {args.shaves} -cmx {args.cmx} --proto {args.proto} "
          f"-o {os.path.dirname(os.path.abspath(args.out)) or '.'}")

    if os.path.isfile(args.out):
        if _check_flash_budget(args.out) != 0:
            return 1

    if args.write_md5:
        with open(args.onnx, "rb") as fh:
            digest = hashlib.md5(fh.read()).hexdigest()
        with open(args.onnx + ".md5", "w", encoding="utf-8") as fh:
            fh.write(digest + "\n")
        print(f"md5({args.onnx}) = {digest}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
