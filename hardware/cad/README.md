# CAD

The airframe is designed in the Google Drive folder **NIDAR Drone** (22 files: individual
`DUCT-1..4.stl`, `ARM-1..4.dxf`, `Base plate.dxf`, `Top plate.dxf`, `radax box.stl`,
`Landing*.stl`, and the complete `Drone V.4.stl`).

**The meshes are not in this repository.** They are binary, they do not diff, and every
clone would carry them forever — the same reason flight bags are excluded. `.gitignore`
covers them under `hardware/cad/*.stl` etc.

## What *is* tracked

`measurements.json` — the handful of numbers the TF tree depends on, extracted from
`Drone V.4.stl` by `tools/measure_cad.py`. `tools/test_airframe.py` asserts that
`global_frames.yaml` still agrees with it.

```
tools/measure_cad.py ~/Downloads/"Drone V.4.stl" --write
```

## Why the numbers are tracked but the mesh is not

Because a frame transform is a *claim about a physical object*, and a claim that lives only
in a chat message is a claim that will be lost. The mesh is the evidence; the measurement is
the fact. Git is good at facts and bad at evidence.

This is not hypothetical. The repository previously carried `rplidar_link` at
`[0, 0, 0.055]` — a guess inherited from a Raspberry Pi layout. Measured against the CAD,
that put the LIDAR scan plane **1.6 mm inside the electronics box** and on the centreline
instead of on its rear mount. Nothing in the test suite could have caught it, because
nothing in the test suite knew what the aircraft looked like.

## The measurements

From `Drone V.4.stl`, millimetres, datum = the deck the ducts and box bolt to (CAD Z +30):

| Quantity | Value | Used by |
|---|---|---|
| Overall envelope | 300.97 × 300.99 | `Airframe.overall_mm`, Nav2 footprint |
| Electronics box top | 53.4 above deck | LIDAR clearance check |
| LIDAR mount | (0.0, +51.2) — rear, not centreline | `rplidar_link` |
| LIDAR plate | 89.8 × 9.6 | identifies the mount |
| Duct rim | +10 above deck (DUCT-1 spans CAD Z −3..+40) | occlussion check |
| Duct bottom | −3 below deck | ground clearance |
| Landing gear | to −108 below deck | ground clearance |
| CAD overall height | 161.4 | sanity check on units |

`Drone V.4.stl` measures **300.97 × 300.99 mm**, which independently confirms the stated
300 × 300 mm envelope — the CAD agrees with the operator.

## Known inferences

An STL has no units, no part names and no feature tree, so three things here are
**inferences from geometry**, flagged as such in `measurements.json`:

1. **Units are millimetres.** Guarded by an absolute-size check: `measure_cad.py` refuses
   to record anything that implies a 30 cm or 300 m aircraft.
2. **"The electronics box" is the tall central mass.** Identified as the tallest points
   within |x|,|y| < 60 mm, not by name.
3. **"The LIDAR mount" is the topmost plate** (the top 1 mm band), a 89.8 × 9.6 mm plate at
   Y ≈ +51 mm. Its *height* is measured; the 75 mm scan-plane figure adds ~21.6 mm for the
   C1's housing to its optical centre, which is the one number here not taken from the CAD.

The duct **bore of 131 mm is measured separately**, from a top-rim annulus fit on
`DUCT-1.stl` (a 33 mm barrel, inner radius ~59 mm, outer ~69 mm). That fit has a residual
and should be re-run if the ducts are reprinted; `measure_cad.py` does not attempt it
because an arbitrary mesh's bore is not robustly recoverable.
