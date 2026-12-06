# Flight report — <date> — <run id>

Copy this file to `docs/reports/<date>_<run-id>.md`. Fill it in **the same day**, while you
still remember which noise was the drone and which was the wind. A report written on Tuesday
about a Sunday flight is a work of fiction with numbers in it.

Two rules:

* **Record what happened, not what should have happened.** If the drone drifted 0.4 m, write
  0.4 m. The plan's tolerance is not a fact about the flight.
* **Any number you did not measure gets "not measured".** Not an estimate, not a range.

---

## 1. Conditions

| | |
|---|---|
| Location / arena | |
| Ambient temperature | °C |
| Lighting (direct sun on pad? reflective floor?) | |
| Wind / air movement (indoors is not calm: HVAC and prop wash) | |
| Battery packs used (id, cycles, resting V/cell) | |
| Firmware / software: git commit `git rev-parse --short HEAD` | |
| Calibration date (camera mount, IMU) | |

## 2. Pre-flight

- [ ] Preflight checklist complete, all boxes ticked (attach the sheet)
- [ ] `tools/run_all_tests.sh` → ____ passed, ____ failed. **If the watchdog was skipped,
      say so here:** 
- [ ] AUW measured: ______ g (BOM says 1429 g flying; a difference is a line item nobody
      recorded)
- [ ] Anchor seen exactly once: count ______

## 3. What was flown

| Phase | Planned | Actual | Notes |
|---|---|---|---|
| Takeoff → survey altitude | 25 s to 0.75 m | | |
| Explore | ≤ 1200 s budget, min 90 s | | |
| Survivors tagged | ≤ 6 | | grid refs: |
| Return | escape budget 240 s | | |
| Align | settle 4 s, timeout 30 s | | |
| Land | touchdown 0.05 m, timeout 40 s | | |
| **Total** | ≤ 1800 s, bonus ≤ 900 s | | |

## 4. The four numbers that decide the score

| | Value | Pass? |
|---|---|---|
| Survivors tagged with correct grid ref | ____ / 6 | |
| Grid cells correct (1 m reference grid) | ____ / 41 free cells | |
| GCS showed grid + every tag (screenshot attached?) | Y / N | |
| Autonomous exit completed (no manual input) | Y / N | |

Attach the GCS screenshot **that shows the tags**. It is the evidence for 50 all-or-nothing
points, and a screenshot taken after the page was closed does not exist.

## 5. Deviations

Every unexpected event, in order, with the time from mission start. Link to the blackbox
window and the bag (bag name, size, `/tmp/...`):

| t (s) | What happened | Watchdog decision | What the operator did |
|---|---|---|---|
| | | | |

## 6. Root causes (not symptoms)

For each deviation: what was *actually* wrong. "VIO drifted" is a symptom; "the corridor had
no texture for 6 m and the LIDAR odometry was confidence-gated to 0.35 so nothing else
contributed" is a cause.

## 7. Actions before the next flight

| Action | Owner | Done |
|---|---|---|
| | | |

A software cause gets a **test**, not just a fix. A crash that produces no test produces a
second crash.

## 8. Numbers worth keeping

| Quantity | Predicted | Measured | Ratio |
|---|---|---|---|
| Detection rate on a known survivor at 2.0 m | | | |
| Effective fps (`tools/benchmarks/myriadx_fps_latency.py`) | 15 | | |
| Altitude error vs tape, at 0.75 m | ≤ 0.02 m | | |
| Marker σ_pos at 1.0 m | 0.0019 m | | |
| Landing offset from pad centre | ≤ 0.135 m (on-pad) | | |

The predicted column is what the models in this repository say. When a ratio sits near 1.0,
the model was right and can be trusted further; when it does not, the model is now known to
be wrong, and every other number derived from it is suspect. That is the most valuable thing
a flight produces, and it is the thing most often left out of the report.
