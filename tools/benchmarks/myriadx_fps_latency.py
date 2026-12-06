#!/usr/bin/env python3
"""Measure what the detection pipeline actually delivers, host-side.

    tools/benchmarks/myriadx_fps_latency.py --seconds 60
    tools/benchmarks/myriadx_fps_latency.py --json > docs/reports/detections_bench.json

WHY THIS EXISTS
---------------
`roxx_survivor_detector` is tuned against two numbers that appear nowhere in the blob:

  * **effective frame rate** -- the rate at which *usable* detections arrive, after the VPU
    queue drops frames under load. The nominal 15 fps is not the number the mission flies
    on; a 9 fps effective rate at 0.45 m/s means a survivor can pass through the camera's
    3.5 m detection range between two frames.
  * **latency** -- the time from photon to a detection record. This sets the *minimum*
    speed at which a survivor cannot be missed: at 3.5 m and 55 deg half-FOV the camera
    sees a given survivor for 3.5 m / 0.45 m/s = 7.8 s, so anything under ~300 ms is
    comfortable -- but only if the frame rate is what it claims.

The script does not talk to ROS, because the question is about the *pipeline*, and a
pipeline that only works when a DDS graph is up is a pipeline whose bottlenecks are hidden
behind a graph. It reads the JSON detection stream from stdin if available, or synthesises
the timing from a folder of saved frames with --frames.

WHAT IT REPORTS
---------------
p50 / p95 / p99 inter-arrival, effective fps, drop fraction, and the implied *maximum safe
speed* for a 0.30 m detection window:

    v_max = (window_m) / (p99_latency_s + 1/fps_eff)

That last number is the one that matters. If it comes out below the mission's cruise speed,
the correct response is to slow the survey, not to raise the confidence threshold.
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from typing import List, Optional


def percentile(values: List[float], p: float) -> float:
    if not values:
        return float("nan")
    s = sorted(values)
    k = max(0, min(len(s) - 1, int(round((p / 100.0) * (len(s) - 1)))))
    return s[k]


def summarise(stamps_ms: List[float], window_m: float = 0.30,
              nominal_fps: float = 15.0) -> dict:
    """Turn a list of detection timestamps (ms) into the numbers the mission needs."""
    if len(stamps_ms) < 3:
        return {"error": "need at least 3 samples", "samples": len(stamps_ms)}

    spans = [b - a for a, b in zip(stamps_ms, stamps_ms[1:]) if b > a]
    if not spans:
        return {"error": "non-increasing timestamps", "samples": len(stamps_ms)}

    total_s = (stamps_ms[-1] - stamps_ms[0]) / 1000.0
    fps_eff = (len(stamps_ms) - 1) / total_s if total_s > 0 else 0.0
    drop_frac = max(0.0, 1.0 - fps_eff / nominal_fps)

    p50 = percentile(spans, 50)
    p95 = percentile(spans, 95)
    p99 = percentile(spans, 99)
    # One frame of exposure is assumed to be the whole inter-arrival; the mission cares
    # about the tail, so the safe-speed calculation uses p99, not the mean.
    latency_s = p99 / 1000.0
    period_s = (1.0 / fps_eff) if fps_eff > 0 else float("inf")
    v_max = window_m / (latency_s + period_s) if (latency_s + period_s) > 0 else 0.0

    return {
        "samples": len(stamps_ms),
        "duration_s": round(total_s, 3),
        "fps_effective": round(fps_eff, 2),
        "fps_nominal": nominal_fps,
        "drop_fraction": round(drop_frac, 3),
        "inter_arrival_ms": {"p50": round(p50, 1), "p95": round(p95, 1),
                             "p99": round(p99, 1),
                             "max": round(max(spans), 1)},
        "max_safe_speed_mps": round(v_max, 3),
        "window_m": window_m,
    }


def read_stream(seconds: float) -> List[float]:
    """Consume JSON detection records from stdin for a fixed wall-clock duration."""
    stamps: List[float] = []
    t_end = time.time() + seconds
    sys.stderr.write(f"reading detections for {seconds:.0f}s (Ctrl-C to stop early)\n")
    for line in sys.stdin:
        if time.time() > t_end:
            break
        line = line.strip()
        if not line:
            continue
        try:
            rec = json.loads(line)
        except json.JSONDecodeError:
            continue          # a partial line from a pipe is normal at exit
        # prefer the capture stamp: the detection stamp includes our own processing time,
        # which is exactly the quantity being measured
        t = rec.get("header", {}).get("stamp") or rec.get("stamp_ms") or rec.get("t_ms")
        if t is None:
            t = time.time() * 1000.0
        if isinstance(t, dict):             # {'sec': .., 'nanosec': ..}
            t = t.get("sec", 0) * 1000.0 + t.get("nanosec", 0) / 1e6
        stamps.append(float(t))
    return stamps


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--nominal-fps", type=float, default=15.0,
                    help="what the camera/pipeline claims (oakd_pipeline.yaml)")
    ap.add_argument("--window", type=float, default=0.30,
                    help="metres of travel during which a survivor must be detectable")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--stamps", help="comma-separated ms timestamps (for replay/testing)")
    args = ap.parse_args(argv)

    if args.stamps:
        stamps = [float(x) for x in args.stamps.split(",") if x.strip()]
    else:
        stamps = read_stream(args.seconds)

    out = summarise(stamps, window_m=args.window, nominal_fps=args.nominal_fps)
    out["verdict"] = verdict(out)

    if args.json:
        print(json.dumps(out, indent=2))
        return 0 if out.get("verdict", {}).get("ok") else 1

    if "error" in out:
        print(f"cannot summarise: {out['error']} ({out.get('samples', 0)} samples)")
        return 1
    ia = out["inter_arrival_ms"]
    print(f"samples            {out['samples']} over {out['duration_s']:.1f} s")
    print(f"effective fps      {out['fps_effective']:.2f}  (nominal {out['fps_nominal']:.0f}, "
          f"drop {out['drop_fraction'] * 100:.0f} %)")
    print(f"inter-arrival      p50 {ia['p50']:.1f} ms   p95 {ia['p95']:.1f} ms   "
          f"p99 {ia['p99']:.1f} ms   max {ia['max']:.1f} ms")
    print(f"max safe speed     {out['max_safe_speed_mps']:.2f} m/s "
          f"for a {out['window_m']:.2f} m detection window")
    v = out["verdict"]
    print()
    print(f"{'PASS' if v['ok'] else 'FAIL'}: {v['why']}")
    return 0 if v["ok"] else 1


def verdict(out: dict) -> dict:
    """The decision, in one place, so the JSON and the text cannot disagree."""
    if "error" in out:
        return {"ok": False, "why": out["error"]}
    # The mission cruises at 0.45 m/s (Nav2 vx_max) and surveys at 0.75 m AGL. If the
    # pipeline cannot support that speed with a 0.30 m window, survivors are missed for
    # reasons that have nothing to do with the detector.
    cruise = 0.45
    if out["max_safe_speed_mps"] < cruise:
        return {
            "ok": False,
            "why": (f"the pipeline supports at most {out['max_safe_speed_mps']:.2f} m/s but "
                    f"the mission cruises at {cruise:.2f} m/s; slow the survey or accept "
                    f"missed survivors"),
        }
    # 10 %, not 20 %. Drops are bursty: at 15 fps a 600 ms VPU stall removes nine
    # consecutive frames, and at cruise speed that is 0.27 m of travel with no detections
    # -- most of a survivor-sized window. A 20 % *average* drop rate therefore contains
    # several of those bursts per minute.
    if out["drop_fraction"] > 0.10:
        return {
            "ok": False,
            "why": (f"{out['drop_fraction'] * 100:.0f} % of frames are being dropped; "
                    f"check the VPU queue depth and cloud_stride before the flight"),
        }
    return {"ok": True,
            "why": f"{out['fps_effective']:.1f} fps effective, "
                   f"{out['max_safe_speed_mps']:.2f} m/s safe > {cruise:.2f} m/s cruise"}


if __name__ == "__main__":
    raise SystemExit(main())
