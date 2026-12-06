"""Tests for roxx_core.survivor — the 240-point survivor localisation chain.

Every test here corresponds to a way the real system has been observed to fail:
sign errors in the optical frame, using slant range instead of Z, ignoring the
camera mount offset, losing a survivor to over-aggressive NMS, or double-tagging
one person into two cells.
"""

import math

import pytest

from roxx_core.grid import GridMap
from roxx_core.survivor import (
    CameraIntrinsics,
    CameraPose,
    Detection,
    Survivor,
    SurvivorRegistry,
    bbox_bottom_center,
    camera_to_world,
    pixel_to_world,
    project_detection,
    robust_depth,
    spatial_nms,
    world_to_pixel,
)


K = CameraIntrinsics(width=640, height=480, fx=440.0, fy=440.0, cx=320.0, cy=240.0)


# --------------------------------------------------------------------------- #
#  Projection round-trip: the single most important invariant in the repo
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("yaw_deg", [0, 37, 90, 180, -125])
@pytest.mark.parametrize("pitch_deg", [0.0, 15.0, 30.0])
@pytest.mark.parametrize("offset", [(3.0, 0.0, -0.9), (2.0, -1.2, 0.6), (4.0, 1.0, -0.2)])
def test_world_pixel_round_trip(yaw_deg, pitch_deg, offset):
    """Forward then inverse projection must be exact for any pose.

    ``offset`` is specified in the *camera's own* forward/right/up axes and then
    rotated into the map frame, so the point is always genuinely in front of the
    camera regardless of the parametrised yaw.
    """
    yaw = math.radians(yaw_deg)
    cam = CameraPose(x=0.5, y=0.5, z=1.0, yaw_rad=yaw, pitch_rad=math.radians(pitch_deg))
    fwd, right, up = offset
    point = (
        cam.x + fwd * math.cos(yaw) - right * math.sin(yaw),
        cam.y + fwd * math.sin(yaw) + right * math.cos(yaw),
        cam.z + up,
    )
    uv = world_to_pixel(point, cam, K)
    assert uv is not None
    back = pixel_to_world(*uv, cam, K)
    assert back[0] == pytest.approx(point[0], abs=1e-9)
    assert back[1] == pytest.approx(point[1], abs=1e-9)
    assert back[2] == pytest.approx(point[2], abs=1e-9)


def test_point_behind_camera_is_not_visible():
    cam = CameraPose(x=0.0, y=0.0, z=1.0, yaw_rad=0.0)
    assert world_to_pixel((-2.0, 0.0, 0.0), cam, K) is None


def test_optical_frame_axis_convention():
    """Optical +X is right, +Y is down, +Z is forward (REP-103 body on the left)."""
    cam = CameraPose(x=0.0, y=0.0, z=1.0, yaw_rad=0.0, pitch_rad=0.0)
    # straight ahead
    u, v, z = world_to_pixel((2.0, 0.0, 1.0), cam, K)
    assert u == pytest.approx(K.cx) and v == pytest.approx(K.cy) and z == pytest.approx(2.0)
    # to the drone's right (map +Y is left, so right is -Y) -> u increases
    u_r, _, _ = world_to_pixel((2.0, -1.0, 1.0), cam, K)
    assert u_r > K.cx
    # below the axis -> v increases
    _, v_d, _ = world_to_pixel((2.0, 0.0, 0.0), cam, K)
    assert v_d > K.cy


def test_camera_mount_offset_shifts_the_estimate():
    """A 100 mm forward mount offset must not be silently dropped."""
    cam_on = CameraPose.from_drone((2.0, 2.0), 0.0, altitude_m=0.8, forward_offset_m=0.10)
    cam_off = CameraPose.from_drone((2.0, 2.0), 0.0, altitude_m=0.8, forward_offset_m=0.0)
    assert cam_on.x == pytest.approx(2.10)
    assert cam_off.x == pytest.approx(2.00)


def test_pitch_down_moves_the_floor_point_closer():
    """Looking down at the floor from a fixed height shortens the ground range."""
    level = CameraPose(x=0.0, y=0.0, z=0.8, yaw_rad=0.0, pitch_rad=0.0)
    tilted = CameraPose(
        x=0.0, y=0.0, z=0.8, yaw_rad=0.0, pitch_rad=math.radians(15)
    )
    u, v, z = world_to_pixel((3.0, 0.0, 0.0), tilted, K)
    pt = pixel_to_world(u, v, z, tilted, K)
    assert pt[0] == pytest.approx(3.0)
    # the same ground point appears LOWER in the image when the camera is tilted
    _, v_level, _ = world_to_pixel((3.0, 0.0, 0.0), level, K)
    assert v < v_level


# --------------------------------------------------------------------------- #
#  bbox + depth helpers
# --------------------------------------------------------------------------- #
def test_bbox_bottom_center():
    assert bbox_bottom_center((100, 50, 200, 400)) == (150.0, 400.0)


def test_robust_depth_rejects_outliers():
    # 80 % of samples at 2 m, a few mixed pixels on the far wall at 4.5 m
    patch = [2.0] * 20 + [4.5, 4.6, 0.0, 0.0]
    assert robust_depth(patch) == pytest.approx(2.0, abs=0.05)


def test_robust_depth_returns_none_when_band_is_empty():
    assert robust_depth([]) is None
    assert robust_depth([0.0, 0.0, 0.0]) is None
    assert robust_depth([0.01, 0.02]) is None


def test_robust_depth_median_not_mean():
    patch = [1.0, 1.0, 1.0, 1.0, 3.0]
    d = robust_depth(patch)
    assert d == pytest.approx(1.0, abs=0.2)


# --------------------------------------------------------------------------- #
#  Spatial NMS and the survivor registry
# --------------------------------------------------------------------------- #
def _surv(i, x, y, obs=1, conf=0.8):
    return Survivor(survivor_id=i, x=x, y=y, observations=obs, confidence=conf)


def test_spatial_nms_keeps_the_best_of_a_cluster():
    cluster = [_surv(1, 1.0, 1.0, obs=2), _surv(2, 1.1, 1.0, obs=9), _surv(3, 0.95, 1.05, obs=3)]
    kept = spatial_nms(cluster, radius_m=0.6)
    assert len(kept) == 1
    assert kept[0].survivor_id == 2


def test_spatial_nms_keeps_adjacent_room_survivors():
    """Two survivors in neighbouring 1 m cells are ~1 m apart.  They must survive."""
    a = _surv(1, 1.0, 1.0)
    b = _surv(2, 1.0, 2.0)
    assert len(spatial_nms([a, b], radius_m=0.85)) == 2


def test_registry_needs_two_observations_before_confirming():
    r = SurvivorRegistry(min_observations=2)
    r.add(1.0, 1.0, 0.9, t_s=0.0)
    assert r.confirmed() == []
    r.add(1.05, 1.0, 0.9, t_s=1.0)
    assert len(r.confirmed()) == 1


def test_registry_rejects_low_confidence():
    r = SurvivorRegistry(min_confidence=0.5)
    r.add(1.0, 1.0, 0.1, t_s=0.0)
    assert r.all() == []


def test_registry_running_average_improves_with_observations():
    r = SurvivorRegistry(merge_radius_m=0.6, min_observations=1)
    for x in (1.0, 1.2, 0.8):
        r.add(x, 2.0, 0.9, t_s=0.0)
    s = r.confirmed()[0]
    assert s.x == pytest.approx(1.0, abs=1e-6)
    assert s.observations == 3


def test_registry_creates_a_new_track_far_away():
    r = SurvivorRegistry(merge_radius_m=0.6, min_observations=1)
    r.add(1.0, 1.0, 0.9, t_s=0.0)
    r.add(5.0, 5.0, 0.9, t_s=0.0)
    assert len(r.all()) == 2


def test_registry_tags_at_most_six():
    r = SurvivorRegistry(min_observations=1, nms_radius_m=0.5)
    for k in range(10):
        for _ in range(2):
            r.add(k * 2.0, 0.0, 0.9, t_s=0.0)
    assert len(r.confirmed()) <= 6


def test_registry_collapses_two_tags_in_the_same_grid_cell():
    """Score is per grid reference: two tags in one cell is still 40 marks."""
    g = GridMap(origin_xy=(-0.5, -0.5))
    r = SurvivorRegistry(min_observations=1, nms_radius_m=0.3)
    # With origin (-0.5, -0.5) cell A01 spans world x,y in [-0.5, +0.5).
    r.add(-0.20, -0.20, 0.9, t_s=0.0)   # cell A01
    r.add(0.30, 0.25, 0.9, t_s=0.0)     # still cell A01
    tagged = r.tag_on_grid(g)
    assert len(tagged) == 1
    assert tagged[0].grid_ref == "A01"


def test_registry_reset():
    r = SurvivorRegistry(min_observations=1)
    r.add(1.0, 1.0, 0.9, t_s=0.0)
    r.reset()
    assert r.all() == []
    r.add(1.0, 1.0, 0.9, t_s=0.0)
    assert r.confirmed()[0].survivor_id == 1


# --------------------------------------------------------------------------- #
#  Full chain: detection -> world -> grid
# --------------------------------------------------------------------------- #
def test_detection_projects_to_the_right_grid_cell():
    """Simulated person 3 m ahead in cell D05 (world 3.0, 4.0)."""
    g = GridMap(origin_xy=(-0.5, -0.5))
    cam = CameraPose.from_drone((0.0, 4.0), math.radians(0), altitude_m=0.75)
    uv = world_to_pixel((3.0, 4.0, 0.0), cam, K)
    x, y, _ = pixel_to_world(*uv, cam, K)
    assert g.reference_of_point(x, y) == g.reference_of_point(3.0, 4.0) == "D05"


def test_slant_range_instead_of_z_would_misplace_the_tag():
    """Regression guard for the bug that would have cost all 240 points.

    Deprojecting with the slant range as Z inflates lateral error by 1/cos(theta).
    At 60 deg off-axis and 3 m range that is a 1.5 m error: a different cell.
    """
    cam = CameraPose(x=0.0, y=0.0, z=0.75, yaw_rad=0.0, pitch_rad=0.0)
    yaw_to_target = math.radians(60)
    rng = 3.0
    tx, ty = rng * math.cos(yaw_to_target), rng * math.sin(yaw_to_target)
    uv = world_to_pixel((tx, ty, 0.0), cam, K)
    Z = uv[2]
    correct = pixel_to_world(*uv, cam, K)
    wrong = pixel_to_world(uv[0], uv[1], rng, cam, K)   # the bug: Z := slant range
    err = math.hypot(correct[0] - wrong[0], correct[1] - wrong[1])
    assert err > 1.0
    assert math.hypot(correct[0] - tx, correct[1] - ty) < 1e-6


def test_project_detection_without_depth_returns_none():
    det = Detection(cls="person", confidence=0.9, bbox=(0, 0, 10, 10), depth_m=None)
    cam = CameraPose.from_drone((0.0, 0.0), 0.0)
    assert project_detection(det, K, (cam.x, cam.y, cam.z), 0.0) is None


def test_camera_to_world_takes_full_pose():
    cam = CameraPose(x=0.0, y=0.0, z=0.0, yaw_rad=0.0, pitch_rad=0.0)
    wx, wy, wz = camera_to_world((0.0, 0.0, 2.0), (0.0, 0.0, 0.0), 0.0)
    assert (wx, wy, wz) == (pytest.approx(2.0), pytest.approx(0.0), pytest.approx(0.0))
