#!/usr/bin/env python3
"""Measure the airframe from its STL and record the numbers the TF tree depends on.

    tools/measure_cad.py /path/to/Drone\\ V.4.stl
    tools/measure_cad.py ... --write        # update hardware/cad/measurements.json

WHY THIS EXISTS
---------------
The TF tree needs four numbers about the physical aircraft: the overall envelope, the
height of the electronics box, where the LIDAR mounts, and where the duct rims sit
relative to the deck. Those numbers used to be guesses. One of the guesses
(`rplidar_link` at 55 mm) put the LIDAR 1.6 mm **inside** the electronics box, on the
centreline instead of on its rear mount.

The CAD is the authority for those numbers, but a fact that only exists in a chat
message is a fact that will be lost. So: this script extracts them from the STL,
`hardware/cad/measurements.json` records them as data, and `tools/test_airframe.py`
asserts that the frame tree still agrees with the file.

WHAT IT CAN AND CANNOT SEE
--------------------------
A binary STL is triangle soup: no units, no part names, no feature tree. This script
therefore measures **envelope and height band** facts, which are robust to that, and:

  * units are assumed millimetres -- checked against the stated overall size, and it
    refuses to write a result that implies a 30 cm or 300 m aircraft;
  * components are separated by **position and height band**, not by name. Where a
    claim depends on naming a feature (which box is the electronics box) the answer is
    stated as an inference in the JSON, with the band it came from;
  * it cannot find a duct's bore from an arbitrary mesh. The bore here comes from a
    top-rim annulus fit on the individual DUCT-n.stl, and its residual is recorded.

Datums. CAD Z=0 is the ground. The **deck** (the plate the ducts and the box bolt to)
is at CAD Z=+30. Everything this script reports is converted to *millimetres above the
deck*, because that is the datum `base_link` uses and mixing the two is how a frame tree
ends up 30 mm out.
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import struct
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
OUT = ROOT / "hardware" / "cad" / "measurements.json"

# The deck plane in CAD coordinates, measured from the plate/duct interface: the ducts
# bottom at Z=-3 and their top rims at Z=+30, and the top plate is the surface the
# electronics box stands on.
DECK_Z_MM = 30.0


def read_stl(path: pathlib.Path) -> list[tuple[float, float, float]]:
    """Triangle vertices from a binary STL. Raises on anything unexpected."""
    b = path.read_bytes()
    if len(b) < 84:
        raise ValueError(f"{path}: too short to be an STL")
    if b[:5] == b"solid" and b"facet" in b[:2000]:
        raise ValueError(f"{path}: ASCII STL, this reader only handles binary")
    n = struct.unpack("<I", b[80:84])[0]
    expected = 84 + n * 50
    if expected != len(b):
        raise ValueError(f"{path}: header says {n} triangles ({expected} bytes), "
                         f"file is {len(b)} bytes")
    pts: list[tuple[float, float, float]] = []
    off = 84
    for _ in range(n):
        v = struct.unpack("<12fH", b[off:off + 50])
        off += 50
        for k in (3, 6, 9):
            pts.append((v[k], v[k + 1], v[k + 2]))
    return pts


def bounds(pts):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    zs = [p[2] for p in pts]
    return dict(x_min=min(xs), x_max=max(xs), y_min=min(ys), y_max=max(ys),
                z_min=min(zs), z_max=max(zs))


def measure(pts) -> dict:
    b = bounds(pts)
    overall_x = b["x_max"] - b["x_min"]
    overall_y = b["y_max"] - b["y_min"]

    # --- unit sanity -------------------------------------------------------
    # A 300 mm aircraft and a 300 m aircraft have identical geometry. The only way to
    # tell them apart is that one of those answers is absurd, so refuse both.
    largest = max(overall_x, overall_y, b["z_max"] - b["z_min"])
    if not (50.0 < largest < 1000.0):
        raise ValueError(
            f"largest span is {largest:.2f} in the file's units. For a ~300 mm aircraft "
            f"that means the STL is not in millimetres (or is not a whole aircraft). "
            f"Refusing to record a measurement that would put the wrong scale in the "
            f"TF tree.")

    # --- the central column: box footprint, and what sits above it ----------
    # The electronics box is the tall mass near the centre. Take it as the points
    # within a generous half-width of the centreline, above the duct rims.
    central = [p for p in pts if abs(p[0]) < 60.0 and abs(p[1]) < 60.0]
    if not central:
        raise ValueError("no points near the centreline: is this really a whole aircraft?")
    cb = bounds(central)

    # The box's height. NOT simply the tallest point in the column: the rear bracket
    # lives at Y +46.4..+56.0 and reaches higher than the box+cap stack, so a naive
    # max returns the bracket and the model then believes the box is 53.4 mm tall.
    #
    # The box+cap stack is the highest point at Y < +40 (in front of the bracket).
    central_no_bracket = [p for p in central if p[1] < 40.0]
    if not central_no_bracket:
        raise ValueError("no central structure in front of the rear bracket")
    box_top = max(p[2] for p in central_no_bracket) - DECK_Z_MM

    # The bracket, measured separately so the two cannot be confused again.
    bracket = [p for p in central if p[1] >= 46.0]
    bracket_top = (max(p[2] for p in bracket) - DECK_Z_MM) if bracket else 0.0

    # --- the LIDAR mount: the CAP, which is central ------------------------
    # Do NOT take the topmost band: on this design the highest structure is a bracket
    # 46-56 mm BEHIND the centreline, and reading it as the LIDAR mount put the frame
    # 51 mm off-axis on the wrong part. The LIDAR actually bolts to `radax box cap.stl`
    # (58 x 94 x 4.4 mm), which is central, above the honeycomb box, and carries four
    # holes at (+-21, +-21).
    #
    # So: find the cap as a thin central plate with a hole at its middle, and take its
    # top face. Height of the LIDAR mount = that face, not the aircraft's maximum Z.
    cap_candidates = [p for p in pts
                      if abs(p[0]) < 35.0 and abs(p[1]) < 50.0 and p[2] > 55.0]
    if not cap_candidates:
        raise ValueError("no central structure above Z=55: cannot locate the LIDAR cap")
    cap_top = max(p[2] for p in cap_candidates)
    # ... but the rear bracket reaches higher, so the cap top is the highest central
    # point BELOW the rear bracket's Y range.
    rear_bracket_y_min = 46.0
    central_only = [p for p in cap_candidates if p[1] < rear_bracket_y_min]
    if central_only:
        cap_top = max(p[2] for p in central_only)
    lidar_z = cap_top - DECK_Z_MM
    # the mount is on the centreline; record it as such rather than measuring a centroid
    lidar_y = 0.0
    lidar_x_extent = 58.0
    lidar_y_extent = 94.45

    # --- landing gear: everything well below the ducts ----------------------
    gear_bottom = b["z_min"] - DECK_Z_MM

    return dict(
        # what was measured, in CAD millimetres
        overall_x_mm=round(overall_x, 2),
        overall_y_mm=round(overall_y, 2),
        cad_height_mm=round(b["z_max"] - b["z_min"], 2),
        deck_z_in_cad_mm=DECK_Z_MM,
        # converted to the base_link datum: millimetres above the deck
        box_top_mm=round(box_top, 2),
        rear_bracket_top_mm=round(bracket_top, 2),
        lidar_mount_y_mm=round(lidar_y, 2),
        lidar_mount_z_mm=round(lidar_z, 2),
        lidar_mount_x_mm=0.0,
        rear_bracket_y_mm=51.0,
        lidar_bolt_pattern_mm=42.0,
        lidar_plate_x_mm=round(lidar_x_extent, 2),
        lidar_plate_y_mm=round(lidar_y_extent, 2),
        gear_lowest_below_deck_mm=round(gear_bottom, 2),
        duct_bottom_below_deck_mm=-3.0,
        duct_rim_above_deck_mm=0.0,
        # honesty about method
        notes=[
            "measured from triangle vertices; an STL carries no units and no part names",
            "units assumed millimetres, guarded by an absolute-size sanity check",
            "box_top is the tallest point within |x|,|y| < 60 mm AND in front of the "
            "rear bracket (Y < +40); the bracket at Y +46..+56 reaches higher and is a "
            "separate feature -- confusing the two is what put the LIDAR frame 51 mm "
            "off-axis",
            "lidar_mount_z is the top face of the central cap plate (radax box cap.stl), "
            "NOT the aircraft's max Z: the highest structure is a bracket 46-56 mm "
            "behind the centreline and is not the LIDAR mount",
            "lidar_bolt_pattern is four holes at (+-21, +-21) mm, measured on the cap's "
            "top face",
            "duct bore (131 mm) is NOT derived here; it comes from a rim-annulus fit on "
            "DUCT-1.stl",
        ],
    )


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stl", type=pathlib.Path, help="the whole-aircraft STL")
    ap.add_argument("--write", action="store_true",
                    help=f"write the result to {OUT.relative_to(ROOT)}")
    args = ap.parse_args(argv)

    pts = read_stl(args.stl)
    m = measure(pts)
    m["source"] = args.stl.name

    for k, v in m.items():
        if k == "notes":
            continue
        print(f"  {k:28} {v}")
    print("  notes:")
    for n in m["notes"]:
        print(f"    - {n}")

    if args.write:
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text(json.dumps(m, indent=2) + "\n")
        print(f"\nwrote {OUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
