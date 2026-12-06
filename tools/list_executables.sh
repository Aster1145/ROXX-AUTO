#!/usr/bin/env bash
# Print "<package>:<executable>" for every executable this workspace is supposed to build.
#
# Derived from CMakeLists.txt add_executable() and setup.py console_scripts/scripts=, so it
# cannot drift from the packages. Test targets (add_executable(test_*)) are excluded: they
# are built but never installed, and build_all.sh is asking "is every node installed". build_all.sh consumes it; tools/check_wiring.py does the
# same job for the *launch files*, from the other direction (launch references a source of
# truth), and between the two, a node that is announced and not built cannot hide.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

for pkgxml in "$ROOT"/ros2_ws/src/*/*/package.xml "$ROOT"/ros2_ws/src/*/package.xml; do
  [ -f "$pkgxml" ] || continue
  dir="$(dirname "$pkgxml")"
  pkg="$(basename "$dir")"

  if [ -f "$dir/CMakeLists.txt" ]; then
    grep -oE 'add_executable\([[:space:]]*[A-Za-z0-9_]+' "$dir/CMakeLists.txt" \
      | sed -E 's/add_executable\([[:space:]]*//' \
      | grep -v '^test_' \
      | sed "s/^/$pkg:/"
  fi

  if [ -f "$dir/setup.py" ]; then
    # console_scripts: "name = module:func"
    grep -oE '"([A-Za-z0-9_-]+)[[:space:]]*=[[:space:]]*[A-Za-z0-9_.]+:[A-Za-z0-9_]+"' \
      "$dir/setup.py" | sed -E 's/"//g; s/[[:space:]]*=.*//' | sed "s/^/$pkg:/"
  fi
done | sort -u
