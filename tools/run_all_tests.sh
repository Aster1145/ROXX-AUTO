#!/usr/bin/env bash
# Run every test in the repository that can run without a ROS install.
#
#   tools/run_all_tests.sh
#
# Exit code is the number of failing suites (0 = everything green).
#
# WHY THIS EXISTS
# ---------------
# The C++ in this repo is written to be buildable without ROS precisely so that this
# script can exist: on the night before the mission nobody wants to discover a compile
# error that needs a 4 GB colcon workspace to reproduce. Every ROS-free core is compiled
# with a bare g++ here, and the Python suites run against the real roxx_core.
#
# Suites that need ROS (the nodes themselves) are syntax-checked only; see
# tools/check_ros_sources.sh.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

CXX="${CXX:-g++}"

# Two of the generators need PyYAML (the frame file is YAML, and a hand-rolled reader for
# it produced a silently different tree once already). Prefer an interpreter that has it.
PYTHON="${PYTHON:-}"
if [ -z "$PYTHON" ]; then
  for cand in python3 /tmp/venv/bin/python; do
    if command -v "$cand" >/dev/null 2>&1 && "$cand" -c 'import yaml' >/dev/null 2>&1; then
      PYTHON="$cand"; break
    fi
  done
  PYTHON="${PYTHON:-python3}"
fi
CXXFLAGS="-std=c++17 -O2 -Wall -Wextra -Werror -Wno-unused-parameter"
TMP="$(mktemp -d)"
FAILED=0
PASSED=0
SKIPPED=0

green() { printf '\033[32m%s\033[0m\n' "$*"; }
red()   { printf '\033[31m%s\033[0m\n' "$*"; }
dim()   { printf '\033[2m%s\033[0m\n' "$*"; }

run_cpp() {
  local name="$1" src="$2" inc="$3"
  local bin="$TMP/$name"
  if ! $CXX $CXXFLAGS -I"$inc" "$src" -o "$bin" 2>"$TMP/$name.err"; then
    red "FAIL  $name (compile)"
    sed 's/^/      /' "$TMP/$name.err" | head -15
    FAILED=$((FAILED + 1)); return
  fi
  if "$bin" >"$TMP/$name.out" 2>&1; then
    PASSED=$((PASSED + 1)); green "pass  $name"
  else
    red "FAIL  $name"
    grep -E 'FAIL|FAILURE' "$TMP/$name.out" | head -10 | sed 's/^/      /'
    FAILED=$((FAILED + 1))
  fi
}

run_py() {
  local name="$1" dir="$2" args="$3" path="$4"
  if ( cd "$dir" && PYTHONPATH="$path" "$PYTHON" -m pytest $args ) >"$TMP/$name.out" 2>&1; then
    PASSED=$((PASSED + 1)); green "pass  $name  ($(grep -oE '[0-9]+ passed' "$TMP/$name.out" | head -1))"
    # A suite that passed while running zero tests is not a pass. This is the failure mode
    # that makes a green board meaningless: a renamed file, a collection error swallowed by
    # a `-k` filter, a test class that no longer matches.
    if ! grep -qE '[0-9]+ passed' "$TMP/$name.out"; then
      red "      ^ collected no tests; check the path and any -k filter"; FAILED=$((FAILED + 1))
    fi
  else
    red "FAIL  $name"
    tail -12 "$TMP/$name.out" | sed 's/^/      /'
    FAILED=$((FAILED + 1))
  fi
}

echo "=== C++ cores (no ROS) ================================================"
S=ros2_ws/src
run_cpp anchor_estimator           "$S/layer1_state_estimation/roxx_gtsam_align/test/test_anchor_estimator.cpp" \
                                   "$S/layer1_state_estimation/roxx_gtsam_align/include"
run_cpp fuel_tsp_tour              "$S/layer4_exploration/roxx_frontier_planner/test/test_fuel_tsp_tour.cpp" \
                                   "$S/layer4_exploration/roxx_frontier_planner/include"
run_cpp observation_value          "$S/layer4_exploration/roxx_nbv_3d/test/test_observation_value.cpp" \
                                   "$S/layer4_exploration/roxx_nbv_3d/include"
run_cpp landing_profile            "$S/layer5_precision_landing/roxx_landing_ctrl/test/test_landing_profile.cpp" \
                                   "$S/layer5_precision_landing/roxx_landing_ctrl/include"
run_cpp marker_pose                "$S/layer5_precision_landing/roxx_marker_detector/test/test_marker_pose.cpp" \
                                   "$S/layer5_precision_landing/roxx_marker_detector/include"
run_cpp stereo_depth               "$S/roxx_drivers/roxx_oakd_bridge/test/test_stereo_depth.cpp" \
                                   "$S/roxx_drivers/roxx_oakd_bridge/include"
run_cpp scan_filter                "$S/roxx_drivers/roxx_rplidar_driver/test/test_scan_filter.cpp" \
                                   "$S/roxx_drivers/roxx_rplidar_driver/src"
run_cpp normalize_scan             "$S/roxx_drivers/roxx_rplidar_driver/test/test_normalize_scan.cpp" \
                                   "$S/roxx_drivers/roxx_rplidar_driver/src"
run_cpp altitude_estimator         "$S/roxx_drivers/roxx_optflow_tof/test/test_altitude_estimator.cpp" \
                                   "$S/roxx_drivers/roxx_optflow_tof/src"
# image_quality: the test includes the header and calls out-of-line functions, so the
# implementation is linked as a second translation unit (run_cpp takes one source).
if $CXX $CXXFLAGS \
     -I"$S/roxx_drivers/roxx_downward_cam/include" \
     "$S/roxx_drivers/roxx_downward_cam/test/test_image_quality.cpp" \
     "$S/roxx_drivers/roxx_downward_cam/src/quality.cpp" \
     -o "$TMP/image_quality" 2>"$TMP/iq.err"; then
  if "$TMP/image_quality" >"$TMP/image_quality.out" 2>&1; then
    PASSED=$((PASSED + 1)); green "pass  image_quality"
  else
    red "FAIL  image_quality"
    grep -E 'FAIL' "$TMP/image_quality.out" | head -10 | sed 's/^/      /'
    FAILED=$((FAILED + 1))
  fi
else
  red "FAIL  image_quality (compile)"
  head -15 "$TMP/iq.err" | sed 's/^/      /'
  FAILED=$((FAILED + 1))
fi
run_cpp imu_prediction             "$S/layer1_state_estimation/roxx_vio/test/test_imu_prediction.cpp" \
                                   "$S/layer1_state_estimation/roxx_vio/include"
# These two #include their implementation .cpp, so the include path is src/, not include/.
run_cpp health_gated_ekf           "$S/layer1_state_estimation/roxx_state_fusion/test/test_health_gated_ekf.cpp" \
                                   "$S/layer1_state_estimation/roxx_state_fusion/src"
run_cpp human_xy_localizer         "$S/layer3_survivor_detection/roxx_survivor_detector/src/human_xy_localizer_test.cpp" \
                                   "$S/layer3_survivor_detection/roxx_survivor_detector/src"

# The scan matcher's test needs the implementation translation unit as well.
if ! $CXX $CXXFLAGS -I"$S/layer1_state_estimation/roxx_lidar_odom/include" \
     "$S/layer1_state_estimation/roxx_lidar_odom/src/scan_matcher.cpp" \
     "$S/layer1_state_estimation/roxx_lidar_odom/test/test_scan_matcher.cpp" \
     -o "$TMP/scan_matcher_full" 2>"$TMP/smfull.err"; then
  red "FAIL  scan_matcher (with implementation)"
  head -10 "$TMP/smfull.err" | sed 's/^/      /'
  FAILED=$((FAILED + 1))
elif "$TMP/scan_matcher_full" >"$TMP/smfull.out" 2>&1; then
  PASSED=$((PASSED + 1)); green "pass  scan_matcher (with implementation)"
else
  red "FAIL  scan_matcher (with implementation)"
  FAILED=$((FAILED + 1))
fi

echo
echo "=== Python suites ====================================================="
# NOTE: no "-q" here. roxx_core/pyproject.toml already sets addopts="-q"; a second -q
# becomes -qq, which suppresses the "N passed" line and makes the suite's result
# unreadable in the summary.
run_py roxx_core       roxx_core                                                 ""      "$ROOT/roxx_core"
run_py survivor_detect $S/layer3_survivor_detection/roxx_survivor_detector      ""      "$ROOT/roxx_core"
run_py mission_manager $S/layer6_nav_planning/roxx_mission_manager              "test"  "."
run_py bag_eval        "$ROOT/tools/bag_scripts"                                   ""      "$ROOT/roxx_core"
run_py downward_cam    $S/roxx_drivers/roxx_downward_cam                          "test"  "$ROOT/roxx_core"
run_py bench_logic     "$ROOT/tools/benchmarks"                                    ""      "$ROOT/roxx_core"
run_py bringup         $S/roxx_bringup                                           "test"  "$ROOT/roxx_core"
# Airframe geometry: every derived constant (Nav2 footprint, inflation, landing
# half-extent, LIDAR self-filter) must match tools/roxx_airframe.py.
run_py airframe        "$ROOT/tools"                                              "test_airframe.py" "$ROOT/tools:$ROOT/roxx_core:$ROOT/ros2_ws/src/layer3_survivor_detection/roxx_survivor_detector"

echo
echo "=== Rust (needs cargo; skipped when absent) ==========================="
if command -v cargo >/dev/null 2>&1; then
  if ( cd "$S/layer6_nav_planning/roxx_watchdog_rs" && cargo test --quiet ) >"$TMP/rust.out" 2>&1; then
    PASSED=$((PASSED + 1)); green "pass  watchdog_rs"
  else
    red "FAIL  watchdog_rs"; tail -15 "$TMP/rust.out" | sed 's/^/      /'
    FAILED=$((FAILED + 1))
  fi
else
  # Deliberately NOT dim, and deliberately not a failure either. This is the safety
  # process: its absence from a run must be visible in the summary, not whispered.
  red "skip  watchdog_rs (cargo not installed - the safety ladder was NOT verified)"
  SKIPPED=$((SKIPPED + 1))
fi

echo
echo "=== Offline mission prediction ========================================"
# All-up weight is upstream of every endurance claim in the docs. The parts list is data;
# this is the arithmetic that keeps the claim true after a motor swap.
if "$PYTHON" tools/check_bom.py --quiet >"$TMP/bom.out" 2>&1; then
  PASSED=$((PASSED + 1)); green "pass  bom_budget  ($(grep -oE '[0-9]+ g' "$TMP/bom.out" | head -1))"
else
  red "FAIL  bom_budget"; "$PYTHON" tools/check_bom.py 2>/dev/null | grep FAIL | head -6 | sed 's/^/      /'
  FAILED=$((FAILED + 1))
fi

# The URDF is generated from the frame YAML; a stale one means the camera mount in the
# transform tree disagrees with the camera mount every node uses, which moves every
# survivor tag by the difference.
if "$PYTHON" tools/gen_urdf.py --check >"$TMP/urdf.out" 2>&1; then
  PASSED=$((PASSED + 1)); green "pass  urdf_matches_frames"
else
  red "FAIL  urdf_matches_frames"; sed 's/^/      /' "$TMP/urdf.out" | head -5
  FAILED=$((FAILED + 1))
fi

# The ICD is generated from the source for the same reason: a hand-maintained list of
# topics is a list that stops being true.
if "$PYTHON" tools/gen_icd.py --check >"$TMP/icd.out" 2>&1; then
  PASSED=$((PASSED + 1)); green "pass  icd_matches_code"
else
  red "FAIL  icd_matches_code"; sed 's/^/      /' "$TMP/icd.out" | head -12
  FAILED=$((FAILED + 1))
fi

# Hand-written data files: XML comments, duplicate names, BT nodes that do not exist,
# pad dimensions that disagree with the pose maths.
if python3 tools/check_artifacts.py --quiet >"$TMP/artifacts.out" 2>&1; then
  PASSED=$((PASSED + 1)); green "pass  artifact_checks"
else
  red "FAIL  artifact_checks"; python3 tools/check_artifacts.py 2>/dev/null | grep FAIL | head -10 | sed 's/^/      /'
  FAILED=$((FAILED + 1))
fi

# Wiring: node name vs parameter-file key, launch executables, config paths, topic
# closure, and the single owner of map->odom. This is the check that caught a real
# double-broadcast of map->odom and two config keys that silently loaded nothing.
if python3 tools/check_wiring.py --quiet 2>"$TMP/wiring.err"; then
  PASSED=$((PASSED + 1)); green "pass  wiring_checks"
else
  red "FAIL  wiring_checks"; python3 tools/check_wiring.py 2>/dev/null \
    | grep FAIL | sed 's/^/      /' | head -15
  FAILED=$((FAILED + 1))
fi

if ./tools/run_offline_mission.sh >"$TMP/mission.out" 2>&1; then
  score=$(grep -oE 'TOTAL.*[0-9]+\.?[0-9]* */ *600' "$TMP/mission.out" | head -1 \
          | sed 's/TOTAL *\.* *//')
  PASSED=$((PASSED + 1)); green "pass  offline_mission  ($score)"
else
  red "FAIL  offline_mission"; tail -15 "$TMP/mission.out" | sed 's/^/      /'
  FAILED=$((FAILED + 1))
fi

echo
echo "======================================================================"
echo "  passed: $PASSED   failed: $FAILED   skipped: $SKIPPED"
rm -rf "$TMP"
exit $FAILED
