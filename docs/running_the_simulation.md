# Running the simulation — and what to show a mentor

This is the practical guide. It has one rule: **only show what actually runs.**
Everything in Tier 1 below runs today, on a laptop, with no ROS and no drone.
The Gazebo tier does *not* run yet, and Section 5 says exactly why, because a
mentor will ask.

---

## 0. The 60-second version

```bash
git clone https://github.com/Aster1145/ROXX-AUTO.git && cd ROXX-AUTO

# 1. the mission, in the pure-Python simulator. No dependencies at all.
./tools/run_offline_mission.sh --show-map

# 2. the operator dashboard, in a browser. No ROS at all.
python3 ros2_ws/src/roxx_bringup/scripts/gcs_bridge.py --selftest --port 8080
#    then open http://localhost:8080/
```

That is the whole demo. It takes about ten seconds and needs nothing installed
beyond Python 3.

---

## 1. What "simulation" means here

There are **three** different things in this repository that people call "the
simulation". They are not interchangeable, and knowing which is which is most of
what makes a demo credible.

| Tier | What it is | Needs | Runs today? |
|---|---|---|---|
| **1** | `roxx_core` — the mission kernel, simulated end to end in Python | Python 3.8+ | **Yes** |
| **2** | The GCS dashboard, fed by its own selftest data | Python 3 | **Yes** |
| **3** | Gazebo/ROS 2 arena | Ubuntu 24.04 + ROS 2 Jazzy + Gazebo | **No** — see §5 |

Tier 1 is the important one. It is not a toy: it contains the actual mission
logic — frontier exploration, the TSP tour, survivor detection and deduplication,
depth noise, lidar raycasting, and the scoring function — and the scored run
executes *that* code. Tier 2 is what the judges' 50 points depend on. Tier 3 adds
physics and a rendered camera, which is genuinely useful, but it is not ready.

---

## 2. Tier 1 — the mission run

### 2.1 The single most convincing command

```bash
./tools/run_offline_mission.sh --show-map
```

Expected output ends with:

```
==============================================================
 NIDAR AirMouse — Phase 4D mission score (predicted)
==============================================================
 1 Survivor detect + grid tag ...  240.0 / 240
    hits 6/6   false tags 0
 2 2D grid mapping .............  220.0 / 220
    exact cells 41  partial 0 / 41 scorable
 3 GCS map display .............   50.0 /  50
 4 Autonomous exit .............   50.0 /  50
 5 Fast completion bonus .......   25.0 /  25
 6 Safe mission completion .....   15.0 /  15
   penalties ...................   -0.0
--------------------------------------------------------------
   TOTAL .......................  600.0 / 600
==============================================================
```

`--show-map` prints the estimated 1 m grid **first**, before the score:

```
+   +   +   +   +   +   +   +   +   +   +
  ?   ? | ?   ? | ? | ?   ?   ?   ?   ?  
+   +---+---+---+---+---+---+---+   +   +
| ?   ? |             S         | ?   ?  
+---+---+   +---+   +---+   +---+---+   +
| S     |   |###|     S |         S | ?  
+   +   +   +---+   +   +   +   +   +---+
```

`?` is an unexplored cell, `S` is a confirmed survivor cell, `@` is the drone, and
`###` is a known obstacle; the `+`/`-`/`|` runs are the walls the lidar has actually
measured. Note how much of the inner border is drawn with a *gap* rather than a
line: an edge the aircraft has not yet observed is left visibly open instead of
being guessed solid. Then the survivor tags, with cell reference, observed
position, observation count and confidence:

```
Survivor tags:
  A07  (+0.01, +5.99)  obs=  8  conf=0.82
  E06  (+4.00, +5.01)  obs=  5  conf=0.82
```

Eight independent observations of A07 all landing inside cell A07 is the
deduplication working; one survivor per cell, no double-counting.

### 2.2 Prove it is not a single lucky seed

This is the question a good mentor asks, and you should have the answer ready
*before* they ask it:

```bash
for s in 1 7 13 42 99 2024; do
  ./tools/run_offline_mission.sh --seed "$s" --json > /tmp/run_$s.json
  SEED="$s" python3 -c '
import json, os
d = json.load(open("/tmp/run_%s.json" % os.environ["SEED"]))
print("seed %-5s %6.1f/600  hits %d/6  false %d  cells %d/%d" % (
    os.environ["SEED"], d["total"], d["survivors"]["hits"],
    d["survivors"]["false_tags"],
    d["grid"]["exact_cells"], d["grid"]["scorable_cells"]))'
done
```

Measured result — real output, not an illustration:

```
seed 1      600.0/600  hits 6/6  false 0  cells 41/41
seed 7      600.0/600  hits 6/6  false 0  cells 41/41
seed 13     600.0/600  hits 6/6  false 0  cells 41/41
seed 42     600.0/600  hits 6/6  false 0  cells 41/41
seed 99     600.0/600  hits 6/6  false 0  cells 41/41
seed 2024   600.0/600  hits 6/6  false 0  cells 41/41
```

Change `2024` to `$(seq 1 12)` and you get the stronger version — **all twelve**
seeds at 600.0/600, hits 6/6, zero false tags, 41/41 cells:

```
seed 1      600.0/600  hits 6/6  false 0  cells 41/41
seed 2      600.0/600  hits 6/6  false 0  cells 41/41
...
seed 12     600.0/600  hits 6/6  false 0  cells 41/41
```

**Be precise about what the seed does**, because a sharp mentor will push here.
It does not change the mission plan — the path is the same every time, which is
why the score is identical. What it changes is the *sensor noise*: the reported
survivor positions wander by up to 108 mm across seeds, and every one still lands
inside the correct 1 m cell:

| Survivor | worst X spread | worst Y spread |
|---|---|---|
| 1 | 55 mm | 36 mm |
| 2 | 0 mm | 81 mm |
| 3 | 108 mm | 49 mm |
| 4 | 56 mm | 20 mm |
| 5 | 22 mm | 44 mm |
| 6 | 59 mm | 13 mm |

So the honest claim is: **the detection and cell-assignment margin absorbs real
sensor noise**, not "the whole simulation is stochastic". Planning robustness is a
different question, and the answer to that one is that the planner is
deterministic — its margins come from the 1 m cell size against a 6.5 m room.

### 2.3 The other switches

```bash
./tools/run_offline_mission.sh --json             # machine-readable, for a slide
./tools/run_offline_mission.sh --no-detections     # mapping only: isolates the 220
./tools/run_offline_mission.sh --speed 0.3         # slower flight, longer mission
```

`--no-detections` is worth showing: it proves the 220 grid points are scored
independently of the survivor logic, not riding on it.

---

## 3. Tier 2 — the operator dashboard

```bash
python3 ros2_ws/src/roxx_bringup/scripts/gcs_bridge.py --selftest --port 8080
```

Open `http://localhost:8080/`, or whatever host the laptop is on — the page is
served over plain HTTP with no CDN and no build step, so it loads on the phone in
a judge's pocket as well as the operator's laptop.

What is on the page:

| Panel | What it shows |
|---|---|
| **Arena grid** | 15 × 15 at 1 m, unexplored / free / wall, survivor cells in amber, the aircraft with a live trail of where it has been |
| **Mission** | the phase stepper — PREFLIGHT → TAKEOFF → EXPLORE → RETURN → ALIGN → LAND → DONE, ABORT in red |
| **Vehicle** | altitude with a 70-sample sparkline, position, cell reference, frontier count, watchdog decision, exit reason |
| **Tagged survivors** | one row per survivor: scored cell reference, observed x/y, observation count, confidence bar |

Everything is live at 1 Hz. The `--freeze` flag makes the demo data age instead of
refreshing, which is how you show the staleness behaviour on purpose.

The staleness behaviour is the actual safety feature, and it is worth pointing at
while the page is up. When a topic stops arriving, three things happen:

- the affected panel dims and gets a **`STALE`** badge
- the header link pill turns amber and counts the dead topics
- a banner names them: **`Not receiving map grid, mission phase. Values on this
  page may be out of date — do not fly on them.`**

The aircraft card stays lit while pose is only momentarily stale; a genuinely dead
link turns the pill red and says `link lost` rather than leaving a plausible frozen
screen.

```
# watch it decay, then recover
python3 ros2_ws/src/roxx_bringup/scripts/gcs_bridge.py --selftest --freeze
```

Each feed carries its own `stale` flag in `/api/state`, so one dead topic dims one
panel rather than blanking the whole display:

```bash
curl -s http://localhost:8080/api/state \
  | python3 -c "import json,sys; print(json.load(sys.stdin)['stale'])"
```

> A GCS that shows a frozen altitude as a healthy hover is how an operator stops
> looking at it. This one refuses to lie quietly.

The page is a single HTML string in `gcs_bridge.py`, so there is no asset pipeline
to break and no dependency to install. It is read-only by construction: the module
contains no publisher at all, which is what Brief 4 requires and what
`test_bridge_has_no_write_path` enforces.

Check the JSON the page is polling:

```bash
curl -s http://localhost:8080/api/state | head -c 400
curl -s http://localhost:8080/api/healthz
```

---

## 4. The full verification gate

If the mentor wants evidence the whole repository is self-consistent:

```bash
python3 -m venv /tmp/venv
/tmp/venv/bin/pip install pyyaml pytest
./tools/run_all_tests.sh
```

Expected: **`28 passed, 0 failed, 1 skipped`**.

The skip is the Rust safety watchdog: `cargo` is not installed on a clean laptop,
and the gate refuses to pretend it verified the safety ladder when it did not.
That is intentional — and worth pointing out, because it shows the gate is honest
about its own blind spots.

> `run_all_tests.sh` prefers an interpreter that already has `yaml` — it tries
> `python3`, then `/tmp/venv/bin/python`. If you see ten suites fail with
> `No module named pytest`, that is the venv missing, not the code. You can also
> force one: `PYTHON=/tmp/venv/bin/python ./tools/run_all_tests.sh`.
> The offline mission in §2 needs neither.

### Know the gate's blind spot before you claim 28/28

Be precise about what 28 passing suites cover, because the gate has a real gap and
it is better to name it yourself.

The 14 C++ suites compile **ROS-free cores** — the maths classes, with a bare
`g++`. The ROS nodes that wrap them are not compiled by the gate; the script's own
header says they are "syntax-checked only; see tools/check_ros_sources.sh".
**That script does not exist in the repository.** So the ROS node layer is
currently checked by nobody.

That gap is not theoretical. `roxx_cartographer/src/grid_extractor_node.cpp`
includes roxx_core/occupancy.hpp and roxx_core/grid.hpp. Neither header
exists — `roxx_core` is a Python package. The node cannot compile, and the gate
does not notice, because `colcon build` is exactly the 4 GB workspace the gate was
designed to avoid.

So the accurate sentence is: **"28 suites cover the ROS-free cores and the
generators; the ROS nodes are not build-verified yet."** If your mentor asks "does
it build", the answer is: the cores do, the nodes have not been built on this
machine.

Fixing it is a contained job: write roxx_core/occupancy.hpp and roxx_core/grid.hpp
as thin C++ ports of the Python `occupancy.py` and `grid.py` (the Python is the
reference and has 190 tests), or reimplement that node against the existing
headers. Either way, write the missing check script so the claim stops being
aspirational.

---

## 5. Tier 3 — Gazebo: what it would take

Do **not** lead with this, and do not promise it. Here is the honest state:

```bash
ros2 launch simulation sim_full_stack.launch.py
```

This launches Gazebo with the arena world, wires the gz↔ROS bridges, and starts
the real mission stack with `use_sim_time:=true`. Three things are already in
place and worth showing as the *design*:

- **`simulation/worlds/arena_demo.sdf`** — a 15 × 15 m arena with a 2.44 m
  ceiling, four rooms, **1.0 m doorways** and a 1.0 m exit gap at +X, plus the
  ArUco pad at the origin. It is built to the competition's constraints on
  purpose, so a planner tuned here doesn't discover its corridor width on the day.
- **`simulation/launch/sim_full_stack.launch.py`** — reuses the *real* mission
  launch unmodified, so the thing that flies the simulation is the thing that
  flies the drone.
- The bridge quirks are already handled and commented: Ignition's `image` →
  `image_raw` rename, the missing `is_bigendian` on point clouds, and `/clock`
  (without which every node silently falls back to wall time).

**Two things are missing, and the second one is easy to trip over.**

First, the drone itself: the world contains the arena and the pad, there is no
quadrotor model in it, and the launch file does not spawn one. The current launch
opens a correct, empty arena. Bridging sensors that no model publishes produces
silence, not a flight.

Second, `simulation/` is **not a ROS 2 package**. It has no `package.xml`, and no
other package installs its launch files, so the command above cannot resolve —
`ros2 launch` will report that it cannot find the package `simulation`. There are
18 packages in this repository and none of them is called `simulation`. The README
line at §"Full ROS 2 stack" is aspirational. Fixing it means adding a
`package.xml` with an `install(DIRECTORY launch worlds models …)`, or moving the
launch into `roxx_bringup` — the second is less to maintain.

To close the gap you need, in rough order of effort:

1. Make `simulation/` installable — a `package.xml`, or move the launch into
   `roxx_bringup`. Half an hour, and nothing else works until it is done.
2. A quadrotor SDF model with the four ducts as collision geometry, and a spawn
   step in the launch file. `ros_gz_sim`'s stock `x500` is the usual starting
   point and would need re-sizing to the 300 mm / 234 mm diagonal airframe.
3. Sensor models on that drone: a 2D lidar at `rplidar_link` height (59.4 mm
   above the deck), a stereo pair at `oakd_link`, a downward camera.
4. A controller that accepts `/roxx/cmd_vel` — the stock `x500` multicopter
   plugin, or PX4 SITL bridged over MAVLink.
5. Then the existing bridges will start carrying data.

Expect a day or two for someone comfortable with Gazebo, and treat step 1 as
required rather than cosmetic. It is a real and worthwhile next step; it is not
something to claim in the meeting.

---

## 6. A demo script for the meeting

About fifteen minutes, in this order. The last row is the one that earns trust.

| Min | Say this | Run this |
|---|---|---|
| 0 | "Two things run today without ROS. Here's both." | `./tools/run_offline_mission.sh --show-map` |
| 2 | "Each survivor is tagged with its 1 m cell — that is 40 points each, 240 total." | point at the `A07 … I07` lines |
| 4 | "The grid is scored cell by cell: 41 of 41 exact." | point at `exact cells 41` |
| 5 | "The noise moves the detections, not the score." | the seed loop in §2.2 |
| 8 | "The dashboard the judges score 50 points on." | the GCS, §3 |
| 11 | "And the ROS-free cores are gated: 28 suites." | `./tools/run_all_tests.sh` |
| 13 | "Here's what's **not** done — the Gazebo drone model." | §5 |

### The three questions they will ask

**"Is 600/600 real?"**
No — and say so first. It is a prediction from a model, not a flight. The
repository has no flight data in it. `docs/validation_plans.md` lists, row by row,
what is proven by a test and what is only a specification. Volunteering this is
what makes the rest of the numbers believable.

And be exact about the noise claim: the *planner* is deterministic, so the score
does not move between seeds. What moves is the sensor noise — survivor positions
shift by up to 108 mm and still land in the right cell. Selling the seed sweep as
full Monte-Carlo validation would be overclaiming; call it what it is: the
detection margin absorbs noise.

**"Have you flown it?"**
No. There are 12 bench tests defined in `docs/validation_plans.md` §"Bench tests
that must happen before the first flight", with pass criteria and a named file
for each result. None has been run yet. Two of them (11 and 12) exist specifically
because the camera mount and the lidar height were *wrong in this repo for a whole
revision* and no bench test would have caught it.

**"What is the drone actually doing in that simulation?"**
Frontier exploration under a TSP tour, at 0.75 m survey altitude, 0.45 m/s,
83 lidar frames over 83 m in 184 s — against a 900 s fast-completion target and an
1800 s cap.

---

## 7. If something breaks

| Symptom | Cause | Fix |
|---|---|---|
| `No module named pytest` (10 suites) | venv missing | §4, make the venv |
| `No module named yaml` | system Python is minimal | `PYTHON=/tmp/venv/bin/python ./tools/run_all_tests.sh` |
| GCS page loads, all panels grey | no ROS topics — correct behaviour | run with `--selftest` for demo data |
| `--host` rejected | the flag is `--bind` | `--bind 0.0.0.0` |
| Port 8080 in use | something else is there | `--port 8081` |
| Gazebo opens, nothing flies | no drone model — see §5 | expected; do not debug it |

---

## 8. Files worth opening while you talk

- `roxx_core/roxx_core/sim.py` — the simulation itself: raycast lidar, depth noise
  scaled by range, dedup, the mission state machine
- `roxx_core/roxx_core/scoring.py` — the 600-point model, written as code, so the
  scoring rule cannot drift from the mission
- `docs/validation_plans.md` — what is proven and what is not, row by row
- `docs/build_manual/roxx_master_manual.tex` — the full build manual, if they want
  the engineering detail
- `simulation/worlds/arena_demo.sdf` — the arena, with its constraints documented
  in the header

**The strongest single sentence you can say in that meeting:**

> "The score is 600 out of 600 across twelve noise seeds, running the same mission
> kernel the aircraft runs — and no, it hasn't flown yet, here's the list of what
> has to happen first."

Note the wording: `roxx_core` is the mission kernel, and the ROS 2 layer calls the
same frontier, tagging and scoring code. But the ROS 2 nodes themselves have not
executed against a live Gazebo or a real drone — only their interfaces are tested
(23 bringup tests, 25 mission-manager tests). Saying "the same code that flies the
aircraft" invites a challenge the repository cannot win. Saying "the same mission
kernel" is both true and precise.
