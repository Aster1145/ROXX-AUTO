#!/usr/bin/env bash
# Build everything, in the order the dependencies require, and say plainly what failed.
#
#   ros2_ws/build_all.sh              # colcon build of every package
#   ros2_ws/build_all.sh --tests      # build and run colcon test
#   ros2_ws/build_all.sh --rust       # also cargo build the watchdog
#
# WHY NOT JUST `colcon build`
# ---------------------------
# Three reasons, and each has cost an evening:
#
#  1. `roxx_interfaces` must be built and sourced before any C++ package can compile
#     against its messages. Plain `colcon build` figures this out, but the *symptoms* when
#     it does not -- "roxx_interfaces/msg/foo.hpp: No such file" from twelve packages at
#     once -- read like a code problem, not an ordering problem.
#  2. `roxx_watchdog_rs` is a Rust crate with no ament wrapper. colcon skips it silently,
#     which means a build that reports success and a watchdog that does not exist.
#  3. `--symlink-install` for the launch and config files is not optional here: the configs
#     are generated and gate-checked (URDF, ICD), and a copy-instead-of-link install means
#     the robot runs yesterday's parameters with today's code.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT/ros2_ws"
RUN_TESTS=0
RUST=0
for arg in "$@"; do
  case "$arg" in
    --tests) RUN_TESTS=1 ;;
    --rust)  RUST=1 ;;
    -h|--help) sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "unknown argument: $arg" >&2; exit 2 ;;
  esac
done

if ! command -v colcon >/dev/null 2>&1; then
  echo "colcon not found. On the Pi:  sudo apt install python3-colcon-common-extensions" >&2
  echo "Nothing was built; this is a setup problem, not a code problem." >&2
  exit 1
fi

# The gates first. A build that succeeds on code whose launch files point at packages that
# do not exist is a build that fails at the launch pad.
echo "=== pre-build gates ==================================================="
if ! "$ROOT/tools/run_all_tests.sh"; then
  echo
  echo "Gates failed. Fix them before building: the gates are cheap and the flight is not." >&2
  exit 1
fi

echo
echo "=== colcon build ====================================================="
cd "$WS"
# shellcheck disable=SC2086
colcon build \
  --symlink-install \
  --base-paths src \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --event-handlers console_cohesion+ \
  2>&1 | tee /tmp/roxx_colcon.log
BUILD_RC=${PIPESTATUS[0]}

if [ "$BUILD_RC" -ne 0 ]; then
  echo
  echo "colcon build FAILED (rc=$BUILD_RC). First errors:" >&2
  grep -nE "error:|Failed +<<<" /tmp/roxx_colcon.log | head -20 >&2
  exit "$BUILD_RC"
fi

# Packages that built to *nothing* are worse than packages that failed: they look successful.
echo
echo "=== executables ======================================================"
MISSING=0
# The list is *derived* from the packages, not typed here: every add_executable() and every
# console_scripts entry point is expected to appear in install/. A hand-kept list of
# executables drifts from the CMake files the moment somebody adds a node.
mapfile -t EXPECTED < <("$ROOT/tools/list_executables.sh")
for entry in "${EXPECTED[@]}"; do
  [ -z "$entry" ] && continue
  pkg="${entry%%:*}"
  exe="${entry##*:}"
  if [ ! -x "$WS/install/$pkg/lib/$pkg/$exe" ] && [ ! -x "$WS/install/$pkg/bin/$exe" ] \
     && [ ! -x "$WS/install/$pkg/lib/$exe" ]; then
    echo "  MISSING $pkg/$exe"
    MISSING=$((MISSING + 1))
  fi
done
if [ "$MISSING" -eq 0 ]; then
  echo "  all mission executables present"
else
  echo "  $MISSING executable(s) missing: the launch file will report them at start-up," >&2
  echo "  and the mission will be incomplete. Do not fly." >&2
fi

if [ "$RUST" -eq 1 ]; then
  echo
  echo "=== rust (watchdog) =================================================="
  if command -v cargo >/dev/null 2>&1; then
    ( cd "$WS/src/layer6_nav_planning/roxx_watchdog_rs" && cargo build --release )
    cp "$WS/src/layer6_nav_planning/roxx_watchdog_rs/target/release/roxx_watchdog" \
       "$WS/install/roxx_watchdog_rs/lib/roxx_watchdog_rs/" 2>/dev/null || true
  else
    echo "cargo not installed: the watchdog was NOT built. On the Pi:" >&2
    echo "  curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh" >&2
    exit 1
  fi
fi

if [ "$RUN_TESTS" -eq 1 ]; then
  echo
  echo "=== colcon test ======================================================"
  colcon test --base-paths src --event-handlers console_cohesion+ || true
  colcon test-result --verbose
fi

echo
echo "Build complete. Source it:  source $WS/install/setup.bash"
