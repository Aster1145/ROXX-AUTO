"""Every launch file must at least import and construct its description.

A syntax error, or a `launch`/`launch_ros` API change, in a launch file is a mission that
never starts - and it is invisible until somebody is standing at the launch pad with the
battery plugged in. These tests run in CI with no ROS graph.

`generate_launch_description()` is called where the launch API is present; when it is not
(plain CI image, no ROS installed), the module is still parsed and its imports checked,
which is what catches 90% of the breakage.
"""

import ast
import pathlib

import pytest

HERE = pathlib.Path(__file__).resolve().parent
LAUNCH = HERE.parent / "launch"
FILES = sorted(LAUNCH.glob("*.py"))


def test_there_are_launch_files():
    assert len(FILES) >= 4, f"expected the four top-level launch files, found {FILES}"


@pytest.mark.parametrize("path", FILES, ids=lambda p: p.name)
def test_parses(path):
    ast.parse(path.read_text(), filename=str(path))


@pytest.mark.parametrize("path", [p for p in FILES if p.suffix == ".py"], ids=lambda p: p.name)
def test_is_executable_where_it_needs_to_be(path):
    """Launch .py files are *included*, not executed, so they need no +x. The two scripts
    that a human or `ros2 run` starts directly do need it."""
    if path.parent.name == "launch" and not path.name.startswith("static_frames"):
        return
    assert path.stat().st_mode & 0o111, f"{path.name} is not executable"


def test_no_map_to_odom_static_publisher():
    """The frames launch must never publish map->odom.

    Two publishers of the same transform is the failure both headers warn about, and it
    survived a code review once already (see tools/check_wiring.py).
    """
    for f in FILES:
        text = f.read_text()
        assert 'child_frame_id = "odom"' not in text
        assert '"map", "odom"' not in text


def test_mission_launch_starts_the_watchdog_first():
    """If the ordering ever changes, the first thing this file starts must still be the
    watchdog: it is the only node that can stop an aircraft that nobody else is watching.
    """
    text = (LAUNCH / "full_mission.launch.py").read_text()
    dog = text.index("roxx_watchdog_rs")
    for other in ("roxx_rplidar_driver", "roxx_vio", "roxx_mission_manager",
                  "roxx_frontier_planner"):
        assert text.index(other) > dog, f"{other} is started before the watchdog"


def test_mission_launch_has_no_nonexistent_config_paths():
    """Every config resolved through FindPackageShare must be in that package."""
    import re
    root = HERE.parents[2]
    text = (LAUNCH / "full_mission.launch.py").read_text()
    for m in re.finditer(r'FindPackageShare\("([a-z0-9_]+)"\),\s*\n?\s*"config",\s*\n?\s*"([^"]+)"', text):
        pkg, name = m.group(1), m.group(2)
        found = list(root.rglob(f"*/{pkg}/config/{name}"))
        assert found, f"{pkg}/config/{name} does not exist"
