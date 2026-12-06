# Calibration

Three calibrations. Two are conventional. The third is the one that decides the score.

| # | What | Tool | Rerun when | Where the result lives |
|---|---|---|---|---|
| 1 | Camera intrinsics (OAK-D RGB, IMX708 downward) | `depthai` calibration or a checkerboard | lens or focus ring touched; never otherwise | flashed to the OAK-D EEPROM / `camera_info` |
| 2 | IMU: accel bias, gyro bias, level | ArduCopter's own routine | new FC, new mount, hard landing | FC parameters |
| 3 | **Camera mount geometry** | this document | any change to the bracket | `ros2_ws/src/roxx_bringup/config/global_frames.yaml` |

## 3. Camera mount geometry — why it matters more than the others

The OAK-D's mount offset (100 mm forward, 20 mm left, 30 mm up, 15° down) appears in exactly
two places: `global_frames.yaml`, and the URDF generated from it. Every node gets it through
TF. Get it wrong by 20 mm and every survivor tag moves by 20 mm — invisible on the map
thumbnail, and occasionally exactly one grid cell, which is 40 points per survivor.

The 15° down-tilt is the interesting number. It is what keeps a 1.6 m survivor's feet in
frame at survey altitude, and it was chosen from the geometry, not from a photograph: with
the camera at 0.75 m AGL and tilted 15°, the optical axis meets the floor at 2.8 m ahead,
and the vertical field (±22° with the 480P mode's 55° vertical FOV) spans from 0.9 m to
∞. That is the band the detector's `max_detect 3.5 m` and `max_useful 5.0 m` are tuned to.

**So the tilt must be measured, not assumed.** A 2° error moves the far edge of the
detection band by 0.4 m.

### Procedure (20 minutes, two people)

1. Place the drone on a level surface with the pad at a measured distance **D = 2.000 m**
   along `base_link +X`. Measure D with a tape from the drone's CoM mark to the pad centre,
   not from the camera: the camera offset is a *result*, not an input.
2. Put a target (the ArUco sheet is fine) centred at pad height.
3. Read `/oakd_link_optical` → `odom` from TF and compare with the YAML. The *difference*
   is the mount error. `ros2 run tf2_ros tf2_echo base_link oakd_link_optical`.
4. Repeat at D = 1.000 m and 3.000 m. An offset error is constant in metres; an angular
   error grows with range. That is how you tell which of the two you have — and they need
   different fixes, because an angular error that is "fixed" by shifting the translation
   will be right at one range and wrong at every other.
5. Record in `docs/reports/calibration_<date>.md`, then edit `global_frames.yaml` and run
   `tools/gen_urdf.py`. **Never edit the URDF** — it is generated and the gate will fail.

### Acceptance

| Quantity | Tolerance | Rationale |
|---|---|---|
| translation x/y | ±5 mm | 5 mm is a fifth of the narrowest thing the grid can resolve |
| translation z | ±5 mm | height error biases the depth-derived ground plane |
| pitch (the 15° tilt) | ±0.3° | ±0.3° moves the far detection edge by 6 cm at 3.5 m |
| roll | ±0.3° | roll turns a symmetric band into a lopsided one; the detector's NMS then favours one side |
| yaw | ±0.5° | yaw error rotates every tag position about the drone |

If a tolerance cannot be met with the current bracket, the fix is the bracket, not the
number. A calibratable error is still an error.

## 2. IMU, specifically

ArduCopter's `EK3_SRC` is switched to ExternalNav, which means the EKF trusts our VIO for
position and the FC's IMU for attitude. Two consequences worth stating:

* **Level matters more than bias.** A 1° level error becomes a 1° position drift per metre
  of travel once the external position stops disagreeing with it. Calibrate level on the
  surface the drone will launch from, not on the bench.
* **`INS_ACCEL_FILTER` and vibration.** With the OAK-D and the LIDAR tower on a 7 in frame,
  the flight controller sees propeller vibration the bench never does. Check
  `VIBE.VIBX/Y/Z` in a hover before the first mission: above 30 m/s² the EKF's attitude
  becomes noise, and every downstream number becomes fiction.
