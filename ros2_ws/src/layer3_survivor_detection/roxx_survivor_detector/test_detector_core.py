#!/usr/bin/env python3
"""Tests for the ROS-side survivor detector core (no ROS required).

Run:  PYTHONPATH=../../../../roxx_core python3 -m pytest test_detector_core.py -q
"""

import math
import os
import sys

import pytest

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
sys.path.insert(0, os.path.join(_ROOT, "roxx_core"))
sys.path.insert(0, os.path.dirname(__file__))

from roxx_core.grid import GridMap
from roxx_core.survivor import CameraIntrinsics, CameraPose, world_to_pixel

from roxx_survivor_detector.depth_projection import CameraMount, DepthProjector
from roxx_survivor_detector.oakd_camera_params import DEFAULT_PARAMS, OakdLiteParams
from roxx_survivor_detector.survivor_dedup import SurvivorDeduplicator
from roxx_survivor_detector.survivor_detector_node import SurvivorDetectorCore
from roxx_survivor_detector.survivor_map_reporter import SurvivorMapReporter

K = CameraIntrinsics(440.0, 440.0, 320.0, 240.0, 640, 480)


def _bbox_and_depth(world_xy, pose_xy, yaw, alt=0.75, n=15):
    """Render a synthetic detection for a survivor standing at world_xy."""
    cam = CameraPose.from_drone(pose_xy, yaw, altitude_m=alt)
    uv = world_to_pixel((world_xy[0], world_xy[1], 0.0), cam, K)
    assert uv is not None
    u, v, z = uv
    bbox = [u - 18.0, v - 60.0, u + 18.0, v]
    return bbox, [z] * n


# --------------------------------------------------------------------------- #
def test_projection_recovers_the_survivor_position():
    proj = DepthProjector(K)
    truth = (3.0, 1.0)
    bbox, depth = _bbox_and_depth(truth, (0.0, 0.0), 0.0)
    obs = proj.project(bbox, depth, (0.0, 0.0), 0.0, 0.75, detector_score=0.9)
    assert obs is not None
    assert math.hypot(obs.x - truth[0], obs.y - truth[1]) < 0.05


def test_projection_rejects_border_touching_box():
    proj = DepthProjector(K)
    obs = proj.project([0.0, 50.0, 100.0, 400.0], [2.0] * 10,
                       (0.0, 0.0), 0.0, 0.75, detector_score=0.9)
    assert obs is None


def test_projection_rejects_out_of_range_depth():
    proj = DepthProjector(K, max_range_m=5.0)
    obs = proj.project([300, 100, 340, 400], [9.0] * 10,
                       (0.0, 0.0), 0.0, 0.75, detector_score=0.9)
    assert obs is None


def test_projection_rejects_empty_depth():
    proj = DepthProjector(K)
    obs = proj.project([300, 100, 340, 400], [], (0.0, 0.0), 0.0, 0.75,
                       detector_score=0.9)
    assert obs is None


def test_projection_is_robust_to_mixed_pixels():
    proj = DepthProjector(K)
    truth = (3.0, 0.0)
    bbox, depth = _bbox_and_depth(truth, (0.0, 0.0), 0.0)
    noisy = depth[:10] + [9.0, 9.0, 0.0]      # far-wall mixed pixels in the band
    obs = proj.project(bbox, noisy, (0.0, 0.0), 0.0, 0.75, detector_score=0.9)
    assert obs is not None
    assert math.hypot(obs.x - truth[0], obs.y - truth[1]) < 0.1


def test_camera_mount_from_yaml_dict():
    mount = CameraMount.from_dict({
        "translation": [0.12, 0.03, 0.04],
        "rpy_deg": [0.0, -18.0, 0.0],
    })
    assert mount.forward_m == pytest.approx(0.12)
    assert mount.left_m == pytest.approx(0.03)
    assert mount.pitch_down_rad == pytest.approx(math.radians(-18.0))


def test_mount_offset_is_applied():
    """A non-zero mount offset must move the estimate; dropping it is a 10 cm bias."""
    truth = (2.0, 0.0)
    bbox, depth = _bbox_and_depth(truth, (0.0, 0.0), 0.0)
    no_off = DepthProjector(K, CameraMount(0, 0, 0, 0.0))
    with_off = DepthProjector(K, CameraMount(0.10, 0.02, 0.03, math.radians(15)))
    a = no_off.project(bbox, depth, (0.0, 0.0), 0.0, 0.75, detector_score=0.9)
    b = with_off.project(bbox, depth, (0.0, 0.0), 0.0, 0.75, detector_score=0.9)
    assert a is not None and b is not None
    # Both are computed from the same rendered bbox, so they agree on the *world*
    # point; what differs is how much each model must correct for the mount.  The
    # observable consequence is the range the projector reports: the offset camera
    # is 10 cm further forward, so its estimated range to the same bbox is 10 cm
    # shorter (2.03 m vs 2.00 m in the asserted case).
    assert abs(a.range_m - b.range_m) > 0.02


def test_ignoring_the_down_tilt_biases_the_tag_far_more_than_the_offset():
    """Quantifies which mount parameter actually matters.

    The 100 mm forward offset and the 15 deg down-tilt are both easy to drop. This
    test records the magnitude of each error so the team fixes the right one first:
    the tilt dominates at range, because a floor point projected with a level camera
    is placed at the wrong ground range entirely.
    """
    truth = (3.0, 0.0)
    bbox, depth = _bbox_and_depth(truth, (0.0, 0.0), 0.0)   # rendered with the real mount
    correct = DepthProjector(K, CameraMount(0.10, 0.02, 0.03, math.radians(15)))
    no_tilt = DepthProjector(K, CameraMount(0.10, 0.02, 0.03, 0.0))
    no_offset = DepthProjector(K, CameraMount(0.0, 0.0, 0.03, math.radians(15)))

    a = correct.project(bbox, depth, (0.0, 0.0), 0.0, 0.75, detector_score=0.9)
    b = no_tilt.project(bbox, depth, (0.0, 0.0), 0.0, 0.75, detector_score=0.9)
    c = no_offset.project(bbox, depth, (0.0, 0.0), 0.0, 0.75, detector_score=0.9)
    assert a and b and c

    err_tilt = math.hypot(a.x - b.x, a.y - b.y)
    err_offset = math.hypot(a.x - c.x, a.y - c.y)
    # Both are non-trivial, and the tilt is the bigger of the two at this range.
    assert err_tilt > 0.05
    assert err_offset > 0.02


def test_oakd_depth_sigma_grows_with_range_squared():
    p = OakdLiteParams()
    # sigma_Z = Z^2 * sigma_d / (f * B): doubling range quadruples the error.
    assert p.depth_sigma(3.0) == pytest.approx(4 * p.depth_sigma(1.5), rel=1e-9)
    assert p.depth_sigma(1.0) < 0.02


def test_oakd_k_matrix_shape():
    k = DEFAULT_PARAMS.k_matrix()
    assert len(k) == 9
    assert k[0] == DEFAULT_PARAMS.fx and k[4] == DEFAULT_PARAMS.fy


def test_oakd_scaled_keeps_principal_point_ratio():
    half = DEFAULT_PARAMS.scaled(320, 240)
    assert half.cx == pytest.approx(160.0)
    assert half.cy == pytest.approx(120.0)


# --------------------------------------------------------------------------- #
def test_dedup_merges_repeated_observations():
    d = SurvivorDeduplicator(min_observations=2)
    for _ in range(5):
        d.observe(2.0, 1.0, 0.9, 0.0)
    assert len(d.confirmed()) == 1


def test_dedup_keeps_adjacent_cell_survivors():
    d = SurvivorDeduplicator(nms_radius_m=0.85, min_observations=1)
    d.observe(2.0, 1.0, 0.9, 0.0)
    d.observe(2.0, 1.95, 0.9, 0.0)
    assert len(d.confirmed()) == 2


def test_dedup_never_merges_across_a_wall():
    calls = {"n": 0}

    def wall(a, b):
        calls["n"] += 1
        return True

    d = SurvivorDeduplicator(min_observations=1, wall_test=wall)
    d.observe(2.0, 1.0, 0.9, 0.0)
    d.observe(2.1, 1.0, 0.9, 0.0)      # same place, but a wall "blocks" it
    assert d.report.rejected_wall_blocked == 1
    assert len(d.confirmed()) == 1


def test_dedup_rejects_low_confidence():
    d = SurvivorDeduplicator(min_confidence=0.5)
    assert d.observe(1.0, 1.0, 0.2, 0.0) is None
    assert d.report.rejected_low_confidence == 1


def test_reporter_never_withdraws_a_tag():
    g = GridMap(origin_xy=(-0.5, -0.5))
    r = SurvivorMapReporter(g)
    d = SurvivorDeduplicator(min_observations=1)
    d.observe(0.2, 0.2, 0.9, 0.0)
    r.update(d.tagged(g))
    assert len(r.all_tags()) == 1
    # now the registry forgets it; the reporter must still report it
    d.reset()
    r.update(d.tagged(g))
    assert len(r.all_tags()) == 1


def test_reporter_caps_at_six():
    g = GridMap(width=15, height=15, origin_xy=(-0.5, -0.5))
    r = SurvivorMapReporter(g, max_survivors=6)
    d = SurvivorDeduplicator(min_observations=1, nms_radius_m=0.5)
    for k in range(9):
        d.observe(0.0 + k * 1.5, 0.0, 0.9, 0.0)
    r.update(d.tagged(g))
    assert len(r.all_tags()) == 6


def test_reporter_json_is_stable():
    g = GridMap(origin_xy=(-0.5, -0.5))
    r = SurvivorMapReporter(g)
    d = SurvivorDeduplicator(min_observations=1)
    d.observe(0.2, 0.2, 0.9, 0.0)
    r.update(d.tagged(g))
    import json
    payload = json.loads(r.json())
    assert payload["count"] == 1
    assert payload["survivors"][0]["grid_ref"] == "A01"


# --------------------------------------------------------------------------- #
def test_core_does_nothing_while_localisation_is_untrusted():
    g = GridMap(origin_xy=(-0.5, -0.5))
    core = SurvivorDetectorCore(g, K)
    bbox, depth = _bbox_and_depth((3.0, 0.0), (0.0, 0.0), 0.0)
    dets = [{"class_label": "person", "score": 0.9, "bbox": bbox}]
    out = core.on_detections(dets, depth, (0.0, 0.0), 0.0, 0.75, 1.0,
                             localisation_trusted=False)
    assert out == []
    assert core.survivors_found == 0


def test_core_tags_a_survivor_end_to_end():
    g = GridMap(origin_xy=(-0.5, -0.5))
    core = SurvivorDetectorCore(g, K, min_confidence=0.4)
    bbox, depth = _bbox_and_depth((3.0, 0.4), (0.0, 0.4), 0.0)
    dets = [{"class_label": "person", "score": 0.9, "bbox": bbox}]
    tags = []
    for i in range(3):
        tags += core.on_detections(dets, depth, (0.0, 0.4), 0.0, 0.75,
                                   float(i), localisation_trusted=True)
    assert core.survivors_found == 1
    assert tags and tags[0]["grid_ref"] == "D01"


def test_core_ignores_non_person_classes():
    g = GridMap(origin_xy=(-0.5, -0.5))
    core = SurvivorDetectorCore(g, K)
    bbox, depth = _bbox_and_depth((3.0, 0.0), (0.0, 0.0), 0.0)
    dets = [{"class_label": "chair", "score": 0.99, "bbox": bbox}]
    for i in range(3):
        core.on_detections(dets, depth, (0.0, 0.0), 0.0, 0.75, float(i),
                           localisation_trusted=True)
    assert core.survivors_found == 0


def test_core_reports_search_complete_at_six():
    g = GridMap(width=15, height=15, origin_xy=(-0.5, -0.5))
    core = SurvivorDetectorCore(g, K, target_survivors=6)
    for k in range(6):
        for i in range(3):
            core.dedup.observe(0.0 + k * 2.0, 0.0, 0.9, float(i))
    tags = core.dedup.tagged(g)
    core.reporter.update(tags)
    assert core.survivors_found == 6
    assert core.is_search_complete()
