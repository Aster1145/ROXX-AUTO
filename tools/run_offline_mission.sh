#!/usr/bin/env bash
# Run the full mission in the offline simulator and print the predicted Phase 4D
# score.  No ROS, no Gazebo, no drone.
#
# This is the command to run before every hardware session, and the one CI runs on
# every commit.  If the predicted score drops, something in the perception / mapping
# / localisation chain regressed, and you find out here instead of at the arena.
#
#   ./tools/run_offline_mission.sh                # human summary
#   ./tools/run_offline_mission.sh --json         # machine-readable
#   ./tools/run_offline_mission.sh --show-map     # render the estimated 1 m grid
#   ./tools/run_offline_mission.sh --seed 42      # different sensor noise
#   ./tools/run_offline_mission.sh --no-detections  # mapping-only check
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

PYTHON="${PYTHON:-python3}"
export PYTHONPATH="$ROOT/roxx_core${PYTHONPATH:+:$PYTHONPATH}"

exec "$PYTHON" - "$@" <<'PY'
import argparse
import json
import sys

from roxx_core.scoring import MissionResult, score_mission
from roxx_core.sim import run_mission_sim

ap = argparse.ArgumentParser(description="ROXX AirMouse offline mission run")
ap.add_argument("--seed", type=int, default=7)
ap.add_argument("--json", action="store_true")
ap.add_argument("--no-detections", action="store_true")
ap.add_argument("--speed", type=float, default=0.45)
ap.add_argument("--show-map", action="store_true")
args = ap.parse_args()

mission = run_mission_sim(
    seed=args.seed,
    speed_mps=args.speed,
    include_detections=not args.no_detections,
)
result = MissionResult(
    detected_survivors=mission["survivors"],
    ground_truth_survivors=mission["ground_truth_survivors"],
    estimated_grid=mission["estimated_grid"],
    truth_grid=mission["truth_grid"],
    gcs_shows_map=True,
    gcs_shows_pose=True,
    gcs_shows_survivor_tags=True,
    gcs_shows_progress=True,
    autonomous_exit=True,
    mission_time_s=mission["mission_time_s"],
)
score = score_mission(result)

if args.json:
    payload = score.to_dict()
    payload["sim"] = {
        "frames": mission["frames"],
        "travelled_m": round(mission["travelled_m"], 2),
        "mission_time_s": round(mission["mission_time_s"], 2),
        "survivors": [s.to_dict() for s in mission["survivors"]],
        "grid": mission["estimated_grid"].to_dict(),
    }
    print(json.dumps(payload, indent=2))
    sys.exit(0)

if args.show_map:
    print(mission["estimated_grid"].ascii_art(
        survivor_cells=[mission["estimated_grid"].world_to_cell(s.x, s.y)
                        for s in mission["survivors"]]
    ))
    print()

print(f"Simulated {mission['frames']} lidar frames over "
      f"{mission['travelled_m']:.1f} m in {mission['mission_time_s']:.0f} s")
print()
print(score.report())
print()
print("Survivor tags:")
for s in mission["survivors"]:
    print(f"  {s.grid_ref}  ({s.x:+.2f}, {s.y:+.2f})  obs={s.observations:3d}"
          f"  conf={s.confidence:.2f}")
PY
