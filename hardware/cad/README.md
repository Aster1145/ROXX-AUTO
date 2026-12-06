# CAD

The airframe is designed in the Google Drive folder **NIDAR Drone** (22 files: individual
`DUCT-1..4.stl`, `ARM-1..4.dxf`, `Base plate.dxf`, `Top plate.dxf`, `radax box.stl`,
`Landing*.stl`, the complete `Drone V.4.stl`, and **`Final Drone Assembly.stl`** — the same
airframe with the OAK-D Lite and the RPLIDAR C1 modelled in place).

**The meshes are not in this repository.** They are binary, they do not diff, and every
clone would carry them forever — the same reason flight bags are excluded. `.gitignore`
covers them under `hardware/cad/*.stl` etc.

## What *is* tracked

`measurements.json` — the handful of numbers the TF tree depends on, extracted from
`Final Drone Assembly.stl` by `tools/measure_cad.py`. `tools/test_airframe.py` asserts that
`global_frames.yaml` still agrees with it.

```
tools/measure_cad.py ~/Downloads/"Final Drone Assembly.stl" --write
```

Run it against `Drone V.4.stl` too: that file has no sensors on it, so it exercises the
structure-only path and is the check that the sensor-detection step has not started
hallucinating cameras. It still reports 36.4 / 53.4 unchanged.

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

Two files, and they answer different questions. `Drone V.4.stl` is the airframe.
**`Final Drone Assembly.stl` is the airframe with the OAK-D Lite and the RPLIDAR C1
modelled in place**, so it is the authority for sensor placement — and it is the file
`measurements.json` is currently generated from.

```
tools/measure_cad.py ~/Downloads/"Final Drone Assembly.stl" --write
```

Millimetres, datum = the deck the ducts and box bolt to (CAD Z +30):

| Quantity | Value | Used by |
|---|---|---|
| Overall envelope | 300.97 × 300.99 | `Airframe.overall_mm`, Nav2 footprint |
| Honeycomb box + cap top | 36.4 above deck | box height |
| **LIDAR mount** | sensor base 36.35 above deck, **centreline**, 42 mm bolt pattern | `rplidar_link` |
| **C1 tower** | 54.4 × 54.4 × **41.3** (datasheet: 55.6 × 55.6 × 41.3) | confirms it is a C1 |
| **C1 scan plane** | **59.4 above deck** (aperture lip, CAD Z 89.2..89.6) | `rplidar_link`, occlusion |
| Camera bracket | top 53.4, at Y +46.4..+56.0 | clears the scan by 6.0 mm |
| **OAK-D Lite** | 91.2 × 18.0 × **28.4** (datasheet: 91 × 17.5 × 28) | confirms it is an OAK-D |
| **OAK-D optical face** | **73.9 forward**, body centre 39.6 above deck, **flat** | `oakd_link`, `CameraMount` |
| **Forward axis** | **CAD +Y** | the whole frame tree |
| Duct rim | +10 above deck (DUCT-1 spans CAD Z −3..+40) | occlusion check |
| Landing gear | to −108 below deck | ground clearance |

`Drone V.4.stl` measures **300.97 × 300.99 mm**, which independently confirms the stated
300 × 300 mm envelope — the CAD agrees with the operator.

### The stack, as-built

```
receiver (Q6A)  ->  honeycomb box  ->  cap (radax box cap.stl)  ->  RPLIDAR C1
                     Z 30..64           Z 62..66.4 (58 x 94 x 4.4)    Z 66.35..107.65
                                         4 bolt holes at (+-21, +-21)   scan at Z 89.4
OAK-D Lite      ->  flat on the box FRONT face, which is CAD +Y, at Y +55.96..+73.90
```

### Three things that were read wrong, and why

Each of these produced a wrong number in the TF tree, and each is the reason
`measure_cad.py` now does what it does.

**"The LIDAR is on a rear bracket at Y +51 mm."** The tallest structure in
`Drone V.4.stl` is a bracket at Y +46.4..+56.0 reaching Z 83.4. It is the **camera's**
mounting bracket, not the LIDAR mount. The LIDAR stands on the cap, on the centreline.
Taking the max-Z band as the mount put the frame 51 mm off-axis on the wrong part.

**"The box is 53.4 mm tall."** Same confusion: 53.4 is the bracket. The box plus cap
stack is 36.4 mm.

**"Forward is CAD −Y."** It is not. The OAK-D is at **+Y**, and the front of the
aircraft is wherever the camera is. Assuming the axis instead of measuring it led to a
concluded "the camera is inside the box looking through the front face", which was
wrong in every particular. The way out was a voxel diff of the assembly against
`Drone V.4.stl`: the *added* geometry is the C1 tower and the camera, and the camera is
at +Y.

A fourth, smaller one: the **scan plane**. "Cap top + 25 mm for the C1 casing" was an
estimate. The C1's aperture lip is at CAD Z 89.2..89.6 — a band that steps out from
radius 31.4 to 34.6 — so the beam leaves at **23.05 mm above the sensor base**, not 25.
Three tempting ways to find that band all give the wrong answer, and the comments in
`measure_cad.py` record which ones so they are not tried again.

## Known inferences

An STL has no units, no part names and no feature tree, so a few things here are
**inferences from geometry**, flagged as such in `measurements.json`:

1. **Units are millimetres.** Guarded by an absolute-size check: `measure_cad.py` refuses
   to record anything that implies a 30 cm or 300 m aircraft.
2. **"The electronics box" is the tall central mass.** Identified as the tallest points
   within |x|,|y| < 60 mm, not by name.
3. **The cap is a 58 × 94 × 4.4 mm plate.** Its *top face* is measured; its outline is
   not, and is carried as a constant in `measure_cad.py` from `radax box cap.stl`.
4. **"This part is a C1 / an OAK-D" is a dimension match.** Both are matched on all three
   of their datasheet dimensions with a tolerance, which is how a bracket was excluded
   from being read as a camera on `Drone V.4.stl`.

The duct **bore of 131 mm is measured separately**, from a top-rim annulus fit on
`DUCT-1.stl` (a 33 mm barrel, inner radius ~59 mm, outer ~69 mm). That fit has a residual
and should be re-run if the ducts are reprinted; `measure_cad.py` does not attempt it
because an arbitrary mesh's bore is not robustly recoverable.
