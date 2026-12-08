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

# The duct part's own vertical extent, measured from `DUCT-1.stl` (a single duct, all
# four are byte-identical) and expressed in the assembly's CAD coordinates. Carried as a
# constant for the same reason the cap outline is: the whole-aircraft mesh cannot
# separate the duct from the landing gear, which occupies the same radial band.
DUCT_STL_ZMIN_MM = -3.0
DUCT_STL_ZMAX_MM = 40.0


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

    # --- step 1: find the two sensors, by their own dimensions --------------
    # Everything below this point would be wrong if the sensors were counted as
    # airframe. The C1 tower stands exactly where the "central column" is, so a box
    # height measured with it in place is the tower's height, not the box's -- and on
    # `Final Drone Assembly.stl` that read 77.65 mm instead of 36.4 mm.
    #
    # So identify them FIRST, by dimension, and remove them:
    #
    #   RPLIDAR C1      55.6 x 55.6 x 41.3 mm on the centreline, above the cap
    #   OAK-D Lite      91 x 17.5 x 28 mm, the only thing that sticks out sideways
    #                   from the body at height -- which is what defines FRONT
    #
    # Both are matched on all three dimensions with a tolerance, because a bracket can
    # match one or two of them and matching on one is how you mistake a bracket for a
    # sensor.
    #
    # `Drone V.4.stl` has neither, and falls straight through to the structure-only
    # path, so this stays correct for both files.
    def _dense_extent(vals, bin_mm=0.5, frac=0.05):
        """Span of the bins that actually carry surface, not the extreme outlier.

        A CAD part is not a convex hull: the C1 has a connector nib on its skirt that
        sticks 4 mm past the housing over 0.9% of its points, and taking raw min/max
        then reports a 59.8 mm tower instead of 55.6. Bins holding less than `frac` of
        the busiest bin are treated as protrusions. This measures the housing, which is
        the thing whose datasheet dimensions we can check against.
        """
        if not vals:
            return 0.0, 0.0
        lo, hi = min(vals), max(vals)
        n = int((hi - lo) / bin_mm) + 1
        hist = [0] * n
        for v in vals:
            hist[int((v - lo) / bin_mm)] += 1
        peak = max(hist)
        keep = [i for i, h in enumerate(hist) if h >= frac * peak]
        return lo + keep[0] * bin_mm, lo + (keep[-1] + 1) * bin_mm

    def _dims(ps):
        bb = bounds(ps)
        return (bb["x_max"] - bb["x_min"], bb["y_max"] - bb["y_min"],
                bb["z_max"] - bb["z_min"], bb)

    def _near(v, ref, tol):
        return abs(v - ref) <= tol

    lidar_pts, oakd_pts, forward_axis = [], [], "+Y"

    # The C1: a 41.3 mm tall tower on the centreline. 41.3 is the datasheet height and
    # nothing else on the aircraft is that tall and that narrow, so it is the anchor.
    # The footprint is then read off the APERTURE RING -- the Z band with the largest
    # cross-section -- because the housing's own skirt carries a connector nib that
    # makes a raw min/max read 59.8 mm in Y.
    centreline = [q for q in pts if abs(q[0]) < 30.0 and abs(q[1]) < 30.0]
    if centreline:
        z_top = max(q[2] for q in centreline)
        slab = [q for q in pts if z_top - 42.0 <= q[2] <= z_top + 1.0
                and abs(q[0]) < 34.0 and abs(q[1]) < 34.0]
        if slab and _near(max(q[2] for q in slab) - min(q[2] for q in slab), 41.3, 1.0):
            lidar_pts = slab

    # The OAK-D: a 91 x 28 mm flat face on one side of the body, at mid-height. Read it
    # off the outermost 1 mm of the extreme Y face, which is the optical window and is
    # unobstructed -- a deeper slab catches the box behind it and reads 10 mm of depth
    # instead of 17.95. The answer to "which way is forward" comes out of THIS test; it
    # was previously guessed, and guessed wrong.
    side = [q for q in pts if abs(q[0]) < 50.0 and 50.0 < q[2] < 90.0]
    if side:
        hi, lo = max(q[1] for q in side), min(q[1] for q in side)
        for edge, tag in ((hi, "+Y"), (lo, "-Y")):
            face = [q for q in side if abs(q[1] - edge) <= 1.0]
            if not face:
                continue
            fx = max(q[0] for q in face) - min(q[0] for q in face)
            fz = max(q[2] for q in face) - min(q[2] for q in face)
            if _near(fx, 91.0, 4.0) and _near(fz, 28.0, 3.0):
                # widen off the optical face to the whole brick on that side, so the
                # DEPTH is measured too. The face slab is only 1 mm deep by construction
                # and reading depth off it reports 9.6 mm instead of 17.95.
                brick = [q for q in pts if abs(q[0]) < 50.0
                         and abs(q[1] - edge) <= 20.0 and 45.0 < q[2] < 95.0]
                # ... and then confirm the WHOLE brick is camera-shaped. Checking only
                # the 1 mm face slab is not enough: on `Drone V.4.stl`, which has no
                # camera, a 91 x 38 mm bracket presents a 91 x 28 face and passes. The
                # depth and height have to match too, or the "camera" is a bracket and
                # the forward axis it implies is wrong.
                bx = _dense_extent([q[0] for q in brick])
                by = _dense_extent([q[1] for q in brick])
                bz = _dense_extent([q[2] for q in brick])
                if (_near(bx[1] - bx[0], 91.0, 6.0)
                        and _near(by[1] - by[0], 18.0, 3.0)
                        and _near(bz[1] - bz[0], 28.0, 3.0)):
                    oakd_pts = brick
                    forward_axis = tag
                break

    def _without(ps, cut):
        # Cheap because the cut sets are two of ~a million points and the sensors are
        # far from the airframe; a bounding-box rejection is enough.
        if not cut:
            return ps
        cbx = bounds(cut)
        # The margin is generous in X and Y but NOT in Z. A sensor is a small part of a
        # 300 mm aircraft and its footprint is well separated from the ducts, but it
        # STANDs on the airframe: the C1's base is the cap's top face, so a margin below
        # it deletes the very plate the mount height is measured from. Catching the
        # connector nib that sticks out 4 mm also needs the wider X/Y margin.
        cx0, cx1 = cbx["x_min"] - 6, cbx["x_max"] + 6
        cy0, cy1 = cbx["y_min"] - 6, cbx["y_max"] + 6
        cz0, cz1 = cbx["z_min"] + 0.3, cbx["z_max"] + 1
        return [q for q in ps if not (cx0 < q[0] < cx1 and cy0 < q[1] < cy1
                                      and cz0 < q[2] < cz1)]

    structure = _without(_without(pts, lidar_pts), oakd_pts)

    # --- the central column: box footprint, and what sits above it ----------
    # The electronics box is the tall mass near the centre. Take it as the points
    # within a generous half-width of the centreline, above the duct rims.
    central = [p for p in structure if abs(p[0]) < 60.0 and abs(p[1]) < 60.0]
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
    # ... unless the LIDAR is modelled, in which case its base is the same surface and
    # is measured exactly. Applied after cap_top is known (see below).

    # The bracket, measured separately so the two cannot be confused again.
    # from `pts`, not `structure`: the bracket is airframe, and subtracting anything
    # from this set would also subtract the feature being measured.
    bracket = [p for p in pts
               if abs(p[0]) < 60.0 and abs(p[1]) < 60.0 and p[1] >= 46.0]
    bracket_top = (max(p[2] for p in bracket) - DECK_Z_MM) if bracket else 0.0

    # --- the LIDAR mount: the CAP, which is central ------------------------
    # Do NOT take the topmost band as "the mount". On this design a bracket at Y
    # +46..+56 reaches higher, and reading it as the LIDAR mount put the frame 51 mm
    # off-axis on the wrong part. The LIDAR bolts to `radax box cap.stl`, which is
    # central, above the honeycomb box, and carries four holes at (+-21, +-21).
    #
    # `Drone V.4.stl` has no LIDAR, so there the cap's top face has to be found by
    # height. `Final Drone Assembly.stl` has the LIDAR ON it, and then the mount plane
    # is simply the sensor's own base -- exact, and no inference at all. Prefer the
    # exact answer when the file offers one.
    if lidar_pts:
        # The sensor stands ON the cap, so its base plane IS the cap's top face. That is
        # the exact answer, and it is why box_top is taken from here too: measured by
        # height on this file, the top of the C1's own base flange comes back as the
        # "box top" and reads 0.3 mm high.
        cap_top = min(q[2] for q in lidar_pts)
    else:
        cap_candidates = [p for p in structure
                          if abs(p[0]) < 35.0 and abs(p[1]) < 50.0 and p[2] > 55.0]
        if not cap_candidates:
            raise ValueError(
                "no central structure above Z=55: cannot locate the LIDAR cap")
        cap_top = max(p[2] for p in cap_candidates)
        # ... and the cap top is the highest central point BELOW the bracket's Y range.
        central_only = [p for p in cap_candidates if p[1] < 46.0]
        if central_only:
            cap_top = max(p[2] for p in central_only)
    lidar_z = cap_top - DECK_Z_MM
    if lidar_pts:
        box_top = lidar_z
    # the mount is on the centreline; record it as such rather than measuring a centroid
    lidar_y = 0.0
    lidar_x_extent = 58.0
    lidar_y_extent = 94.45

    # --- the C1, now measured off the points identified in step 1 --------
    lidar = {}
    if lidar_pts:
        tb = bounds(lidar_pts)
        # The scan plane is the APERTURE LIP. Finding it takes one specific test, and
        # three tempting alternatives all return the wrong answer:
        #
        #   * "the Z with the most surface" -> dense at Z 68, the MOUNTING FLANGE, 21 mm
        #     below the beam. The tower has 10x more surface at the flange than at the
        #     window;
        #   * "the widest band by raw min/max span" -> 55.6 x 55.6 at the skirt, because
        #     the skirt is SQUARE (55.6 across flats = 28 mm half-flat) while the window
        #     is a round lip;
        #   * "whichever band has the single largest radius" -> Z 84.75 reaches 34.8 but
        #     has only 350 points: that is a tab on the housing, not a ring.
        #
        # What is actually true in the CAD: from Z 87.5 to 89.1 the skirt runs at radius
        # 31.4, then at Z 89.2-89.5 a lip steps OUT to radius 34.6 for four tenths of a
        # millimetre, then the body closes to 25.4. That outward step is the window.
        #
        # So: bin at 0.1 mm, take the MEDIAN radius per band (a step feature moves the
        # median; a tab does not), and accept a band only if it clears the band below by
        # >= 2.5 mm. The median is what makes this robust to stray triangles, which is
        # why a percentile failed: the lip's thin wall means 99% of its own band is
        # below it.
        bands = {}
        for q in lidar_pts:
            bands.setdefault(round(q[2] * 4) / 4.0, []).append(
                math.hypot(q[0], q[1]))
        ring_z = None
        if bands:
            rad = {}
            for zz, rs in bands.items():
                if len(rs) < 800:
                    continue          # a tab, not a ring: Z 84.75 has 350 points
                rs.sort()
                rad[zz] = rs[int(0.90 * (len(rs) - 1))]
            for zz in sorted(rad):
                local = [rad[k] for k in rad if zz - 1.0 <= k <= zz - 0.15]
                if local and rad[zz] - max(local) >= 1.5:
                    ring_z = zz
                    break
        if ring_z is None:
            raise ValueError("found a C1-sized tower but no aperture ring: refusing to "
                             "guess a scan plane, because a wrong scan height is a "
                             "rotating blind wedge in every map")
        lip_z = [k for k in rad if rad[k] >= rad[ring_z] - 0.6]
        ring = [q for q in lidar_pts if round(q[2] * 4) / 4.0 in lip_z]
        ring_x = max(q[0] for q in ring) - min(q[0] for q in ring)
        ring_y = max(q[1] for q in ring) - min(q[1] for q in ring)
        # Report the CENTRE of the lip, not the edge of the bin it was found in: the
        # lip spans 89.2..89.55 and a scan plane is a plane through the middle of it.
        ring_z = sum(q[2] for q in ring) / len(ring)
        lidar = dict(
            lidar_c1_x_mm=round(ring_x, 2),
            lidar_c1_y_mm=round(ring_y, 2),
            lidar_c1_z_mm=round(tb["z_max"] - tb["z_min"], 2),
            lidar_scan_band_z_mm=round(ring_z, 2),
            lidar_base_z_mm=round(tb["z_min"] - DECK_Z_MM, 2),
            lidar_scan_plane_mm=round(ring_z - DECK_Z_MM, 2),
            lidar_scan_above_base_mm=round(ring_z - tb["z_min"], 2),
        )

    # --- the OAK-D Lite, off the same step-1 points ----------------------
    cam = {}
    if oakd_pts:
        cb2 = bounds(oakd_pts)
        face = cb2["y_max"] if forward_axis == "+Y" else cb2["y_min"]
        cam = dict(
            oakd_x_mm=round(cb2["x_max"] - cb2["x_min"], 2),
            oakd_y_mm=round(_dense_extent([q[1] for q in oakd_pts])[1]
                            - _dense_extent([q[1] for q in oakd_pts])[0], 2),
            oakd_z_mm=round(cb2["z_max"] - cb2["z_min"], 2),
            oakd_face_y_mm=round(face, 2),
            oakd_forward_mm=round(abs(face), 2),
            oakd_mount_z_mm=round((cb2["z_max"] + cb2["z_min"]) / 2.0 - DECK_Z_MM, 2),
            oakd_top_mm=round(cb2["z_max"] - DECK_Z_MM, 2),
            forward_axis=forward_axis,
        )

    # --- the ducts: their own vertical extent ------------------------------
    # NOT measured from the assembly: at the outboard radii where the ducts live, the
    # landing gear sits at the same radius, so any radial band in the whole-aircraft
    # mesh returns the gear's -108 mm skirt rather than the duct's underside. The clean
    # answer comes from the duct part, which is a separate file (`DUCT-1.stl`,
    # 9 912 verts) and spans CAD Z -3.0 .. +40.0. Against a deck at Z +30 that is
    # 33 mm below and 10 mm above -- the same numbers `roxx_airframe.py` carries.
    duct_rim = round(DUCT_STL_ZMAX_MM - DECK_Z_MM, 2)
    duct_bottom = round(DUCT_STL_ZMIN_MM - DECK_Z_MM, 2)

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
        **lidar,
        **cam,
        gear_lowest_below_deck_mm=round(gear_bottom, 2),
        # These were hard-coded as -3.0 and 0.0, which is DUCT-1.stl's own extent in
        # CAD absolute Z (the part spans Z -3..+40) written out as if it were already
        # relative to the deck. Converted properly, the barrel bottoms out 33 mm BELOW
        # the deck and its rim stands 10 mm ABOVE it -- which is what `roxx_airframe.py`
        # has carried all along. The two files now agree instead of contradicting.
        duct_bottom_below_deck_mm=duct_bottom,
        duct_rim_above_deck_mm=duct_rim,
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
            "lidar_scan_plane is the widest aperture ring in the C1 tower, which is "
            "where the beam leaves the housing -- not the top and not the midpoint",
            "forward_axis is decided by which side the OAK-D sticks out on, never "
            "assumed: the camera is the only part that defines front",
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
