"""Assert that every derived geometry constant in the config files matches the airframe.

The airframe (tools/roxx_airframe.py) is the single source of truth. These tests exist
because the previous build had the half-extent 0.17 m hand-copied into six files with six
different justifications, and nothing could tell you whether they still agreed. A costmap
that thinks the aircraft is 300 mm wide when it is 400 mm is how a drone clips a door frame.

Each test names the file and the field, so a failure points at the line to change.
"""

from __future__ import annotations

import dataclasses
import pathlib
import re

import pytest
import yaml

from roxx_airframe import AIRFRAME

ROOT = pathlib.Path(__file__).resolve().parents[1]
NAV2 = ROOT / "ros2_ws/src/layer6_nav_planning/roxx_nav2_config/config/nav2_params.yaml"
LANDING_HPP = (ROOT / "ros2_ws/src/layer5_precision_landing/roxx_landing_ctrl"
               / "include/roxx_landing/landing_profile.hpp")
SCAN_FILTER = (ROOT / "ros2_ws/src/roxx_drivers/roxx_rplidar_driver"
               / "src/scan_filter.cpp")
C1_YAML = (ROOT / "ros2_ws/src/roxx_drivers/roxx_rplidar_driver"
           / "config/rplidar_c1.yaml")


# --- the arithmetic itself -------------------------------------------------

def test_adjacent_motor_spacing_is_the_diagonal_over_root_two():
    # Four motors on a square: diagonal L, side L/sqrt(2).
    assert AIRFRAME.adjacent_motor_mm == pytest.approx(
        AIRFRAME.motor_diagonal_mm / 2 ** 0.5, abs=1e-9)


def test_props_do_not_strike_each_other():
    # Independent of the duct: adjacent prop tips must clear each other or the aircraft
    # tears itself apart on the first spin-up.
    assert AIRFRAME.prop_tip_clearance_mm > 0.0


def test_half_extent_is_the_widest_thing_in_plan_view():
    # With a duct fitted the duct is the widest thing; without one the prop tips are.
    if AIRFRAME.duct_fitted:
        assert AIRFRAME.half_extent_m == pytest.approx(AIRFRAME.duct_mm / 2000.0)
    else:
        assert AIRFRAME.half_extent_m == pytest.approx(AIRFRAME.prop_envelope_mm / 2000.0)


def test_self_filter_radius_is_larger_than_the_airframe():
    # The whole point of the self-filter: it must not be inside the airframe, or the
    # LIDAR reports the deck as an obstacle ring that follows the drone.
    assert AIRFRAME.self_filter_radius_m > AIRFRAME.half_extent_m


def test_self_filter_radius_does_not_swallow_a_corridor():
    # The arena's corridors are >= 1.0 m. A self-filter radius above half of that
    # removes the walls the aircraft is flying between, which is the failure mode where
    # the map is empty and the drone never finds a room.
    assert AIRFRAME.self_filter_radius_m < 0.5


def test_geometry_problems_are_reported_not_swallowed():
    # The check must report an overhang when there is one. This is asserted against a
    # deliberately-bad airframe rather than the real one, so the test keeps its teeth
    # after the real airframe was corrected.
    bad = dataclasses.replace(AIRFRAME, motor_diagonal_mm=260.0)
    assert bad.prop_envelope_mm > bad.duct_mm
    assert bad.problems, "props overhang the duct but no problem was reported"
    assert not bad.ok
    # ... and the real airframe must NOT be in that state.
    assert not any("overhang" in p for p in AIRFRAME.problems)


def test_props_foul_a_round_duct_but_fit_a_square_one():
    # A prop disc is a circle. The same airframe that fits a 300 mm square duct needs a
    # much larger round shroud, because the disc reaches its maximum along the motor's
    # radial axis rather than along X or Y. Getting this wrong builds a shroud the props
    # cut into.
    round_duct = dataclasses.replace(AIRFRAME, duct_shape="round")
    assert AIRFRAME.problems == [] or not any("foul" in p for p in AIRFRAME.problems)
    # At 234 mm diagonal + 5 in props the disc radius is 180.5 mm, so a 300 mm round
    # duct (150 mm radius) is fouled by ~30 mm.
    assert round_duct.problems, "a 300 mm round duct with 180.5 mm disc radius must be flagged"
    min_round = 2 * AIRFRAME.prop_disc_radius_m * 1000.0
    assert min_round == pytest.approx(361.0, abs=0.1)


def test_disc_radius_is_measured_along_the_motor_axis():
    # (L + D)/2, not L/sqrt(2) + D -- the latter is an axis-aligned bounding box and is
    # not a radius. Conflating the two is how the round-duct check went wrong once.
    assert AIRFRAME.prop_disc_radius_m == pytest.approx(
        (AIRFRAME.motor_diagonal_mm + AIRFRAME.prop_diameter_mm) / 2000.0)


def test_tight_tip_clearance_is_a_warning_not_an_error():
    # 3.8 mm to the duct wall is a thrust margin, not a collision. If the module called
    # it an error the build would be blocked for something that flies; if it called it
    # nothing, the thrust penalty would be invisible. It is a warning.
    assert AIRFRAME.ok, f"the airframe should be buildable, problems: {AIRFRAME.problems}"
    gaps = [w for w in AIRFRAME.warnings if "tip vortex" in w]
    if 0.0 < (AIRFRAME.duct_mm - AIRFRAME.prop_envelope_mm) / 2.0 < 5.0:
        assert gaps, "a sub-5 mm tip gap must warn about the vortex"


def test_rotor_frames_are_at_the_motors_not_the_duct_wall():
    # The URDF rotor frames were once placed at half_extent -- the duct wall. A motor is
    # not at the duct wall; at a 234 mm diagonal it is 82.7 mm out per axis.
    urdf = (ROOT / "hardware/urdf/roxx_x4.urdf").read_text()
    m = re.search(r'name="base_link_to_rotor_fl".*?<origin xyz="([-0-9.]+) ([-0-9.]+)', urdf, re.S)
    assert m, "rotor_fl joint not found in the URDF"
    x = float(m.group(1))
    assert x == pytest.approx(AIRFRAME.motor_offset_mm / 1000.0, abs=1e-6), (
        f"rotor_fl x is {x}, motor offset is {AIRFRAME.motor_offset_mm / 1000.0}")
    assert x != pytest.approx(AIRFRAME.half_extent_m),         "rotor frames are back at the duct wall instead of the motor positions"


# --- the consumers ---------------------------------------------------------

def _nav2():
    return yaml.safe_load(NAV2.read_text())


def test_nav2_footprint_matches_the_airframe():
    cfg = _nav2()
    expected = AIRFRAME.half_extent_m
    for scope in ("local_costmap", "global_costmap"):
        footprint = cfg[scope][scope]["ros__parameters"]["footprint"]
        # "[ [0.15, 0.15], [0.15, -0.15], [-0.15, -0.15], [-0.15, 0.15] ]"
        corners = re.findall(r"-?[0-9.]+", footprint)
        xs = [float(c) for c in corners[0::2]]
        ys = [float(c) for c in corners[1::2]]
        assert max(abs(v) for v in xs) == pytest.approx(expected, abs=1e-6), (
            f"{scope} footprint x is {max(abs(v) for v in xs)}, airframe is {expected}")
        assert max(abs(v) for v in ys) == pytest.approx(expected, abs=1e-6), (
            f"{scope} footprint y is {max(abs(v) for v in ys)}, airframe is {expected}")


def test_nav2_inflation_covers_the_airframe_plus_clearance():
    cfg = _nav2()
    params = cfg["local_costmap"]["local_costmap"]["ros__parameters"]
    inflation = params["inflation_layer"]["inflation_radius"]
    # Inflation must exceed the half-extent (or the plan is a collision) and must be
    # small enough to leave a 1.0 m corridor navigable: a robot of half-width h needs
    # h < 0.5 m, and inflation is what the planner treats as the robot's width.
    assert inflation > AIRFRAME.half_extent_m, (
        f"inflation {inflation} <= half-extent {AIRFRAME.half_extent_m}: plans collide")
    clearance = inflation - AIRFRAME.half_extent_m
    assert 0.05 <= clearance <= 0.30, (
        f"inflation leaves {clearance:.2f} m of clearance: outside the 0.05-0.30 band "
        f"that keeps a 1.0 m corridor navigable")
    assert inflation < 0.5


def test_landing_half_extent_matches_the_airframe():
    text = LANDING_HPP.read_text()
    m = re.search(r"double airframe_half_extent_m\{([0-9.]+)\}", text)
    assert m, "landing_profile.hpp no longer declares airframe_half_extent_m"
    assert float(m.group(1)) == pytest.approx(AIRFRAME.half_extent_m, abs=1e-9), (
        "landing_profile.hpp airframe_half_extent_m disagrees with tools/roxx_airframe.py")


def test_landing_align_tolerance_can_still_land_on_the_pad():
    # The controller must be able to reach a pose from which the whole aircraft is over
    # the 0.61 m pad. If the airframe grows past the pad, no tolerance works and the
    # landing score is unreachable -- that has to fail loudly, not degrade silently.
    text = LANDING_HPP.read_text()
    pad = float(re.search(r"double pad_radius_m\{([0-9.]+)\}", text).group(1))
    tol = float(re.search(r"double align_tolerance_m\{([0-9.]+)\}", text).group(1))
    assert AIRFRAME.half_extent_m + tol <= pad, (
        f"airframe {AIRFRAME.half_extent_m:.3f} m + tolerance {tol:.3f} m exceeds the "
        f"{pad:.3f} m pad radius: the aircraft cannot fit on the landing pad")


def test_scan_filter_self_radius_matches_the_airframe():
    text = SCAN_FILTER.read_text()
    m = re.search(r"double self_filter_radius_m\{([0-9.]+)\}", text)
    assert m, "scan_filter.cpp no longer declares self_filter_radius_m"
    assert float(m.group(1)) == pytest.approx(AIRFRAME.self_filter_radius_m, abs=1e-9), (
        "scan_filter.cpp self_filter_radius_m disagrees with tools/roxx_airframe.py")


def test_c1_config_self_filter_radius_matches_the_airframe():
    params = yaml.safe_load(C1_YAML.read_text())["roxx_rplidar"]["ros__parameters"]
    assert params["self_filter_radius_m"] == pytest.approx(
        AIRFRAME.self_filter_radius_m, abs=1e-9), (
        "rplidar_c1.yaml self_filter_radius_m disagrees with tools/roxx_airframe.py")


def test_canonical_grid_is_not_finer_than_the_sensor():
    """The canonical grid is a consumer choice; it must not be finer than the sensor.

    A 0.5 deg canonical grid built from a 0.72 deg sensor invents beams by
    nearest-neighbour duplication, which makes the scan matcher think it has twice the
    information it does. The grid must be coarser than or equal to the beam width.
    """
    params = yaml.safe_load(C1_YAML.read_text())["roxx_rplidar"]["ros__parameters"]
    sensor_increment_deg = 360.0 / params["beams_per_revolution"]
    canonical_deg = params["canonical_angle_increment_deg"]
    assert canonical_deg >= sensor_increment_deg - 1e-9, (
        f"canonical grid {canonical_deg} deg is finer than the sensor's "
        f"{sensor_increment_deg:.2f} deg beam width")


def test_geometry_doc_tracks_the_airframe():
    """The open discrepancy is documented, and the document is not stale.

    A conflict that lives only in a test's assertion message is a conflict nobody reads.
    This keeps hardware/AIRFRAME_GEOMETRY.md honest: if the airframe is resolved, the
    document must say so rather than continuing to describe a problem that is gone.
    """
    doc = ROOT / "hardware" / "AIRFRAME_GEOMETRY.md"
    assert doc.exists(), "hardware/AIRFRAME_GEOMETRY.md is missing"
    text = doc.read_text()
    if AIRFRAME.ok:
        assert "unresolved" not in text.lower(), (
            "the airframe now closes, but AIRFRAME_GEOMETRY.md still calls it unresolved")
    else:
        assert "unresolved" in text.lower(), (
            "the airframe has open problems but AIRFRAME_GEOMETRY.md does not say so")
        # the numbers in the document must match the module
        assert f"{AIRFRAME.prop_envelope_mm:.1f} mm" in text
        assert f"{AIRFRAME.motor_diagonal_mm:.0f} mm" in text
        assert f"{AIRFRAME.duct_mm:.0f} mm" in text
