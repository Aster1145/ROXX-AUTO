# ROXX AirMouse — nested ArUco landing pad

## Why nested

Two codes at two scales, concentric on one printed sheet:

| marker | dictionary | id | physical size | legible from |
|---|---|---|---|---|
| outer | `DICT_6X6_250` | 0 | 0.240 m | up to ~4.5 m |
| inner | `DICT_4X4_50`  | 1 | 0.100 m | ~0.4 m to 1.2 m |

A *single* marker cannot do both jobs. 24 cm is unreadable at 5 m on a 640×480 stream
(35 px across, at the edge of the corner-refinement floor), and 24 cm is larger than the
frame at touchdown (the pad fills 900 px of a 640 px image). Nesting puts each code in its
own comfortable regime, and because both encode *different* ids the detector can tell
which one it is looking at rather than guessing from size.

## Layout

```
+--------------------------------+
|  ##########################    |
|  #                        #    |
|  #   +--------------+     #    |    outer: 6x6, id 0, 0.240 m
|  #   |  ##########  |     #    |    inner: 4x4, id 1, 0.100 m
|  #   |  #        #  |     #    |    white gap between: 0.030 m
|  #   |  ##########  |     #    |
|  #   +--------------+     #    |
|  #                        #    |
|  ##########################    |
+--------------------------------+
        white border: 0.030 m
        total sheet: 0.300 m = 11.8 in A4 width
```

## Printing — get this right or nothing else matters

1. **Matte, never gloss.** A glossy laminate produces a specular highlight that erases a
   corner at exactly the incidence angles the drone sees during a descent. The failure
   looks like "the detector loses the marker at 0.6 m", which reads as a software bug.
2. **Black ink at 100 %, no colour management.** Print the generated PNG directly; do not
   let a print driver "enhance" it. The 6x6 code needs sharp square edges.
3. **Measure the printed outer square with calipers and set `outer_size_m` to what you
   measured**, not to 0.240. A 2 % scale error is a 2 % range error on every pose, and it
   is invisible until the scoring sheet comes back.
4. **Mount it flat.** A pad that is 3 mm proud on one edge tilts the pose by ~0.7 degrees,
   which at 2 m is a 2.4 cm position error that never washes out.
5. **Laminate the underside, not the top.** The underside gets the arena floor; the top
   gets the camera.

## Generating the sheet

```bash
python3 -c "
import cv2
d6 = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
d4 = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
outer = cv2.aruco.generateImageMarker(d6, 0, 480)
inner = cv2.aruco.generateImageMarker(d4, 1, 200)
# Compose on a 600 px white sheet per the layout above, then print at 300 dpi so the
# 480 px outer code lands at 0.240 m (480/300 in = 1.6 in = 0.0406 m ... scale to size).
"
```

Print the output at exactly 300 dpi with "actual size", **not** "fit to page". Then measure.

## Calibration loop

The detector's own reprojection error is the check that the printed size is right: hold the
pad at a measured 2.000 m, and the reported `range_m` should read 2.00 ± 0.02. If it reads
2.04, the printed size is 2 % small. Re-measure, do not "correct" in software.

## Files in this directory

- `pad_layout.svg` — the printable sheet.
- `verify_print.py` — reads a photo of the printed pad and reports the measured size and
  the decode ids, so the above checks are one command instead of a caliper and a prayer.
