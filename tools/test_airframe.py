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
    # Independent of the duct: adjacent prop discs must clear each other or the aircraft
    # tears itself apart on the first spin-up.
    assert AIRFRAME.prop_tip_clearance_mm > 0.0


def test_each_prop_turns_inside_its_own_duct():
    # The clearance that matters for a ducted prop is the per-prop gap, (B - D)/2.
    # Measuring to some outer wall instead is the mistake this replaced.
    assert AIRFRAME.duct_tip_gap_mm == pytest.approx(
        (AIRFRAME.duct_bore_mm - AIRFRAME.prop_diameter_mm) / 2.0)
    assert AIRFRAME.duct_tip_gap_mm > 0.0


def test_the_four_ducts_do_not_merge():
    # Four individual ducts, not one shroud. If the bores overlapped they would be a
    # single shroud, which is a different aircraft with different airflow.
    assert AIRFRAME.duct_clearance_between_mm > 0.0, (
        "adjacent duct bores overlap: the per-prop ducts merge into one shroud")


def test_the_ducts_fit_inside_the_stated_overall_size():
    assert AIRFRAME.duct_envelope_mm <= AIRFRAME.overall_mm, (
        f"bores need {AIRFRAME.duct_envelope_mm:.1f} mm but the aircraft is "
        f"{AIRFRAME.overall_mm:.0f} mm")


def test_duct_wall_is_present_and_sane():
    # A wall that comes out negative or sub-millimetre is an arithmetic error somewhere,
    # not a design decision.
    assert 1.0 <= AIRFRAME.duct_wall_mm <= 10.0, (
        f"duct wall is {AIRFRAME.duct_wall_mm:.1f} mm per side")


def test_disc_radius_is_measured_along_the_motor_axis():
    # (L + D)/2, not L/sqrt(2) + D -- the latter is an axis-aligned bounding box, not a
    # radius. Conflating the two is how the round-shroud check went wrong once.
    assert AIRFRAME.prop_disc_radius_m == pytest.approx(
        (AIRFRAME.motor_diagonal_mm + AIRFRAME.prop_diameter_mm) / 2000.0)


def test_half_extent_is_half_the_overall_envelope():
    assert AIRFRAME.half_extent_m == pytest.approx(AIRFRAME.overall_mm / 2000.0)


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
    # The check must report a contradiction when there is one. Asserted against
    # deliberately-bad airframes rather than the real one, so the test keeps its teeth
    # now that the real airframe is valid.
    overhang = dataclasses.replace(AIRFRAME, motor_diagonal_mm=260.0)
    assert overhang.duct_envelope_mm > overhang.overall_mm
    assert overhang.problems, "the ducts cannot fit the stated envelope but nothing fired"
    assert not overhang.ok

    merged = dataclasses.replace(AIRFRAME, duct_bore_mm=180.0)
    assert merged.duct_clearance_between_mm < 0.0
    assert any("merge" in p for p in merged.problems), (
        "180 mm bores on 165.5 mm centres are one shroud, not four ducts")

    undersized = dataclasses.replace(AIRFRAME, duct_bore_mm=120.0)
    assert any("foul their own duct" in p for p in undersized.problems)

    # ... and the real airframe must NOT be in any of those states.
    assert AIRFRAME.problems == []


def test_thrust_loss_increases_with_tip_gap():
    # The direction matters and is counter-intuitive: for a DUCTED prop a tighter tip
    # gap is BETTER, because the duct is doing the shroud's job. A wide gap is not a
    # safer duct, it is a duct that has stopped working and gone back to blocking flow.
    #
    # This test exists because the first version of this module had the direction
    # backwards -- it treated a small gap as the risk. The published curve says
    # 0.3 % of diameter -> ~3 % loss and 3.8 % -> ~16 %.
    tight = dataclasses.replace(AIRFRAME, duct_bore_mm=128)   # 0.5 mm gap
    medium = dataclasses.replace(AIRFRAME, duct_bore_mm=132)  # 2.5 mm gap
    wide = dataclasses.replace(AIRFRAME, duct_bore_mm=140)    # 6.5 mm gap
    assert tight.tip_gap_thrust_loss < medium.tip_gap_thrust_loss
    assert medium.tip_gap_thrust_loss < wide.tip_gap_thrust_loss
    # The endpoints are the published figures, not extrapolations.
    # gap is per side, so a fraction f of the diameter needs the bore to grow by 2*f*D
    D = AIRFRAME.prop_diameter_mm
    ideal = dataclasses.replace(AIRFRAME, duct_bore_mm=D + 2 * 0.003 * D)    # 0.3 %
    assert ideal.tip_gap_thrust_loss == pytest.approx(0.03, abs=0.005)
    blocked = dataclasses.replace(AIRFRAME, duct_bore_mm=D + 2 * 0.038 * D)  # 3.8 %
    assert blocked.tip_gap_thrust_loss == pytest.approx(0.16, abs=0.005)
    assert 0.0 < AIRFRAME.tip_gap_thrust_loss <= 1.0


def test_a_tight_tip_gap_is_a_warning_not_an_error():
    # 2 mm is a performance cost, not a fault. If the module called it an error the
    # build would be blocked for something that flies; if it said nothing, the cost
    # would be invisible. It is a warning.
    assert AIRFRAME.ok, f"the airframe should be buildable, problems: {AIRFRAME.problems}"
    if AIRFRAME.tip_gap_thrust_loss > 0.05:
        assert any("thrust loss" in w for w in AIRFRAME.warnings), (
            "a lossy tip gap must warn about thrust")
        assert not any("thrust loss" in p for p in AIRFRAME.problems)


def test_rotor_frames_are_at_the_motors_not_the_duct_wall():
    # The URDF rotor frames were once placed at half_extent -- the duct wall. A motor is
    # not at the duct wall; at a 234 mm diagonal it is 82.7 mm out per axis.
    urdf = (ROOT / "hardware/urdf/roxx_x4.urdf").read_text()
    m = re.search(r'name="base_link_to_rotor_fl".*?<origin xyz="([-0-9.]+) ([-0-9.]+)', urdf, re.S)
    assert m, "rotor_fl joint not found in the URDF"
    x = float(m.group(1))
    assert x == pytest.approx(AIRFRAME.motor_offset_mm / 1000.0, abs=1e-6), (
        f"rotor_fl x is {x}, motor offset is {AIRFRAME.motor_offset_mm / 1000.0}")
    assert x != pytest.approx(AIRFRAME.half_extent_m), \
        "rotor frames are back at the duct wall instead of the motor positions"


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


# --- the CAD, which is what the parts actually are --------------------------
# Drone V.4.stl measured with tools/measure_cad.py: 300.97 x 300.99 mm. The duct bores
# and 131 mm came from the same file. If the printed parts change, this test is what
# tells you the TF tree no longer matches the aircraft.

def test_the_cad_agrees_with_the_modelled_envelope():
    cad = ROOT / "hardware" / "cad" / "measurements.json"
    if not cad.exists():
        pytest.skip("hardware/cad/measurements.json not recorded")
    import json
    m = json.loads(cad.read_text())
    assert m["overall_x_mm"] == pytest.approx(AIRFRAME.overall_mm, abs=2.0)
    assert m["overall_y_mm"] == pytest.approx(AIRFRAME.overall_mm, abs=2.0)
    assert m["box_top_mm"] == pytest.approx(AIRFRAME.box_top_mm, abs=1.0)
    assert m["lidar_mount_y_mm"] == pytest.approx(AIRFRAME.lidar_mount_y_mm, abs=1.0)

    # The sensor numbers exist only in the assembly file. When they are present they
    # must match the model exactly, because they are what the TF tree is built from.
    if "lidar_scan_plane_mm" in m:
        assert m["lidar_scan_plane_mm"] == pytest.approx(
            AIRFRAME.lidar_scan_height_mm, abs=0.2), (
            "the CAD's scan plane and the model's disagree")
        assert m["lidar_scan_above_base_mm"] == pytest.approx(
            AIRFRAME.c1_scan_above_base_mm, abs=0.2)
        assert m["lidar_c1_z_mm"] == pytest.approx(41.3, abs=0.5), (
            "the tower in the CAD is not a 41.3 mm C1")
    if "oakd_forward_mm" in m:
        assert m["oakd_forward_mm"] == pytest.approx(
            AIRFRAME.oakd_forward_mm, abs=1.0)
        assert m["oakd_mount_z_mm"] == pytest.approx(
            AIRFRAME.oakd_mount_z_mm, abs=0.5)
        assert m["oakd_top_mm"] == pytest.approx(AIRFRAME.oakd_top_mm, abs=0.5)
        # The forward axis is a measurement, and it is the one that was wrong for a
        # whole revision: the camera is at CAD +Y, so +Y is forward.
        assert m["forward_axis"] == AIRFRAME.forward_axis == "+Y", (
            "the CAD and the model disagree about which way the aircraft faces")


def test_the_tf_tree_puts_the_lidar_where_the_cad_does():
    # global_frames.yaml is the source the URDF is generated from. A LIDAR frame that
    # disagrees with the CAD silently misplaces every scan, and because the LIDAR is an
    # absolute reference for mapping, that is a whole-mission error rather than a
    # localisation wobble.
    frames = yaml.safe_load(
        (ROOT / "ros2_ws/src/roxx_bringup/config/global_frames.yaml").read_text())
    tr = {t["child"]: t for t in frames["roxx_frames"]["static_transforms"]}
    x, y, z = tr["rplidar_link"]["translation"]

    assert z * 1000.0 == pytest.approx(AIRFRAME.lidar_scan_height_mm, abs=0.1), (
        f"rplidar_link z is {z * 1000:.2f} mm, the model derives "
        f"{AIRFRAME.lidar_scan_height_mm:.2f} mm from the measured aperture ring")

    # The scan plane now has to be checked against BOTH things that sit forward of the
    # mast: the camera body and its bracket. The old test only knew about one of them.
    assert z * 1000.0 > AIRFRAME.oakd_top_mm, (
        f"scan plane {z * 1000:.1f} mm does not clear the {AIRFRAME.oakd_top_mm:.1f} mm "
        f"OAK-D top: the LIDAR would carry a blind wedge that rotates with the aircraft")
    assert z * 1000.0 > AIRFRAME.camera_bracket_top_mm, (
        f"scan plane {z * 1000:.1f} mm does not clear the "
        f"{AIRFRAME.camera_bracket_top_mm} mm camera bracket")


def test_the_lidar_is_not_inside_the_electronics_box():
    # The bug this replaced: rplidar_link at z=0.055 with a 53.4 mm box top put the
    # scan plane 1.6 mm inside the box.
    assert AIRFRAME.lidar_scan_height_mm - AIRFRAME.box_top_mm >= 20.0, (
        "the scan plane must clear the box top by the C1's own housing height and more")
    # and the mount itself is on the cap, above the box+cap stack
    assert AIRFRAME.lidar_mount_z_mm == pytest.approx(AIRFRAME.box_top_mm, abs=0.1)

    # The scan plane is MEASURED now, not "cap top + one C1 casing" (which said 25.0).
    # The C1 tower in Final Drone Assembly.stl spans Z 66.35..107.65 -- 41.30 mm, the
    # datasheet height -- and its aperture LIP, the band that steps out to the widest
    # radius, sits at Z 89.2..89.6. So the beam is 23.05 mm above the tower's base.
    assert AIRFRAME.c1_scan_above_base_mm == pytest.approx(23.05, abs=0.05), (
        "c1_scan_above_base_mm drifted from the measured aperture lip")


def test_the_oakd_mount_has_no_tilt():
    """The CAD has the OAK-D flat on the box front. The repo said 15 deg down.

    This is the highest-value assertion in the file. Survivor tagging is 240 of the
    600 points, it is a pure geometry problem, and a tilt error moves the look point
    ~0.67 m at 2.5 m range -- so a wrong tilt costs the score quietly.
    """
    frames = yaml.safe_load(
        (ROOT / "ros2_ws/src/roxx_bringup/config/global_frames.yaml").read_text())
    tr = {t["child"]: t for t in frames["roxx_frames"]["static_transforms"]}
    rpy = tr["oakd_link"]["rpy_deg"]
    assert rpy == [0.0, 0.0, 0.0], f"oakd_link has roll/pitch/yaw {rpy}, CAD is a flat mount"
    assert AIRFRAME.oakd_tilt_deg == 0.0

    # the code's camera model must agree with the frame tree
    from roxx_core.survivor import CameraPose
    import inspect
    d = inspect.signature(CameraPose.from_drone).parameters["pitch_down_rad"].default
    assert d == 0.0, f"CameraPose.from_drone defaults to {d} rad of down-tilt"


def test_the_cad_file_and_the_airframe_model_agree_on_the_ducts():
    """These two carried different duct heights, in different datums, for a revision.

    `measurements.json` said the duct rim was 0.0 above the deck and its underside -3.0;
    `roxx_airframe.py` said 10.0 and -33.0. Both were "from the CAD", and the 0.0/-3.0
    pair was DUCT-1.stl's own absolute Z range (Z -3..+40) written down as if it were
    already deck-relative. Measured off the duct part properly, the rim is +10 and the
    underside -33, so the airframe model was right and the data file was wrong.
    """
    cad = ROOT / "hardware" / "cad" / "measurements.json"
    if not cad.exists():
        pytest.skip("hardware/cad/measurements.json not recorded")
    import json
    m = json.loads(cad.read_text())
    assert m["duct_rim_above_deck_mm"] == pytest.approx(
        AIRFRAME.duct_rim_above_deck_mm, abs=0.5), (
        f"CAD says the duct rim is {m['duct_rim_above_deck_mm']} mm above the deck, "
        f"the model says {AIRFRAME.duct_rim_above_deck_mm}")
    assert m["duct_bottom_below_deck_mm"] == pytest.approx(
        AIRFRAME.duct_bottom_below_deck_mm, abs=0.5), (
        f"CAD says the duct underside is {m['duct_bottom_below_deck_mm']} mm above the "
        f"deck, the model says {AIRFRAME.duct_bottom_below_deck_mm}")
    # and the rim has to be a RIM, i.e. above the deck, if the scan-plane check is to
    # mean anything: a 0.0 rim would have made the occlusion test vacuous.
    assert m["duct_rim_above_deck_mm"] > 0.0


def test_every_config_that_mirrors_the_mount_actually_does():
    """Three config files claimed to mirror `global_frames.yaml` and two did not.

    `vio_oakd.yaml` and `survivor_detector.yaml` carried 0.100 / 0.020 / 0.030 with 15
    degrees of pitch long after the frame tree became 0.0739 / 0.0 / 0.0396 flat, and
    `survivor_detector_node.py` declared the same stale numbers as parameter defaults.
    A comment that says "MUST match" is not a mechanism; this is.
    """
    import re

    frames = yaml.safe_load(
        (ROOT / "ros2_ws/src/roxx_bringup/config/global_frames.yaml").read_text())
    tr = {t["child"]: t for t in frames["roxx_frames"]["static_transforms"]}
    x, y, z = tr["oakd_link"]["translation"]
    rpy = tr["oakd_link"]["rpy_deg"]

    def params(path):
        text = (ROOT / path).read_text()
        return {m.group(1): float(m.group(2))
                for m in re.finditer(r"^\s*([a-z_0-9]+):\s*(-?[0-9.]+)\s*$",
                                     text, re.M)}

    # roxx_vio: x / y / z / pitch
    vio = params("ros2_ws/src/layer1_state_estimation/roxx_vio/config/vio_oakd.yaml")
    assert vio["mount_offset_x"] == pytest.approx(x, abs=1e-9)
    assert vio["mount_offset_y"] == pytest.approx(y, abs=1e-9)
    assert vio["mount_offset_z"] == pytest.approx(z, abs=1e-9)
    assert vio["mount_pitch_deg"] == pytest.approx(rpy[1], abs=1e-9)

    det = params(
        "ros2_ws/src/layer3_survivor_detection/roxx_survivor_detector/config/"
        "survivor_detector.yaml")
    assert det["mount_forward_m"] == pytest.approx(x, abs=1e-9)
    assert det["mount_left_m"] == pytest.approx(y, abs=1e-9)
    assert det["mount_up_m"] == pytest.approx(z, abs=1e-9)
    assert det["mount_pitch_down_deg"] == pytest.approx(rpy[1], abs=1e-9)

    # roxx_marker_detector keeps a fourth copy, for its startup sanity log
    mk = params("ros2_ws/src/layer5_precision_landing/roxx_marker_detector/config/"
                "marker_detector.yaml")
    assert mk["camera_forward_m"] == pytest.approx(x, abs=1e-9)
    assert mk["camera_up_m"] == pytest.approx(z, abs=1e-9)
    import math as _math
    assert mk["camera_pitch_down_rad"] == pytest.approx(
        _math.radians(rpy[1]), abs=1e-6), (
        "the marker detector's startup sanity log disagrees with the TF tree")

    # and the node's parameter DEFAULTS, which apply whenever the launch file does not
    # override them -- which is how the stale set reached hardware.
    node = (ROOT / "ros2_ws/src/layer3_survivor_detection/roxx_survivor_detector/"
            "roxx_survivor_detector/survivor_detector_node.py").read_text()
    defaults = {m.group(1): float(m.group(2)) for m in re.finditer(
        r'declare_parameter\("(mount_[a-z_]+)",\s*(-?[0-9.]+)\)', node)}
    assert defaults["mount_forward_m"] == pytest.approx(x, abs=1e-9)
    assert defaults["mount_left_m"] == pytest.approx(y, abs=1e-9)
    assert defaults["mount_up_m"] == pytest.approx(z, abs=1e-9)
    assert defaults["mount_pitch_down_deg"] == pytest.approx(rpy[1], abs=1e-9)
    # the vertical offset has to be USED, not just declared
    assert "up_m=float(self.get_parameter(\"mount_up_m\").value)" in node, (
        "the node reads mount_up_m but never passes it to CameraMount")


def test_the_camera_height_reaches_the_projection():
    """`up_m` was parsed from the TF tree and then never used. That is the failure mode
    this repo keeps hitting: the frame tree is right, and the code quietly disagrees."""
    import inspect
    from roxx_core.survivor import CameraPose
    from roxx_survivor_detector.depth_projection import CameraMount

    d = inspect.signature(CameraPose.from_drone).parameters
    assert d["up_offset_m"].default == pytest.approx(AIRFRAME.oakd_mount_z_mm / 1000.0,
                                                     abs=1e-9), (
        "CameraPose.from_drone's height default is not the CAD's camera centre")

    frames = yaml.safe_load(
        (ROOT / "ros2_ws/src/roxx_bringup/config/global_frames.yaml").read_text())
    tr = {t["child"]: t for t in frames["roxx_frames"]["static_transforms"]}
    mount = CameraMount.from_dict(tr["oakd_link"])
    assert mount.up_m == pytest.approx(AIRFRAME.oakd_mount_z_mm / 1000.0, abs=1e-9)
    assert mount.forward_m == pytest.approx(AIRFRAME.oakd_forward_mm / 1000.0, abs=1e-9)

    # And it has to COMPOUND: the lens sits above the airframe, not at its height.
    cam = CameraPose.from_drone((0.0, 0.0), 0.0, altitude_m=0.75)
    assert cam.z == pytest.approx(0.75 + AIRFRAME.oakd_mount_z_mm / 1000.0, abs=1e-9), (
        "the camera pose ignores the mount height, so every ground projection is "
        "biased by ~40 mm")


def test_the_lidar_mounts_on_the_cap_centreline():
    """On `radax box cap.stl`, not on a rear bracket and not 51 mm off-axis."""
    frames = yaml.safe_load(
        (ROOT / "ros2_ws/src/roxx_bringup/config/global_frames.yaml").read_text())
    tr = {t["child"]: t for t in frames["roxx_frames"]["static_transforms"]}
    x, y, z = tr["rplidar_link"]["translation"]
    assert y == pytest.approx(AIRFRAME.lidar_mount_y_mm / 1000.0, abs=1e-6), (
        f"rplidar_link y={y}; the cap mount is on the centreline")
    assert abs(y) < 1e-6, "the LIDAR is central on the cap, not on a rear bracket"
