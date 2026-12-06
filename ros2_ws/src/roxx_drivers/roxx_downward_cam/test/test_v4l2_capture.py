"""The YUYV converter, without a camera.

This is the one piece of the capture path that can be wrong in a way that *looks* like a
different bug: swapping U and V produces a plausible image with the colours rotated, and
the quality gate then measures a luminance that is subtly wrong on a coloured pad. So the
primaries are pinned against BT.601, not against "it looks right".
"""

import importlib.util
import pathlib

import pytest

HERE = pathlib.Path(__file__).resolve().parent
SCRIPT = HERE.parent / "scripts" / "v4l2_capture.py"


@pytest.fixture(scope="module")
def vc():
    spec = importlib.util.spec_from_file_location("v4l2_capture_under_test", SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def pair(vc, y, u, v):
    out = vc.yuyv_to_rgb(bytes([y, u, y, v]), 2, 1)
    assert len(out) == 6
    return (out[0], out[1], out[2]), (out[3], out[4], out[5])


def test_white_and_black(vc):
    # limited-range BT.601 white and black
    assert pair(vc, 235, 128, 128) == ((255, 255, 255),) * 2
    assert pair(vc, 16, 128, 128) == ((0, 0, 0),) * 2


def test_primary_colours(vc):
    red, _ = pair(vc, 81, 90, 240)
    green, _ = pair(vc, 145, 54, 34)
    blue, _ = pair(vc, 41, 240, 110)
    assert red[0] > 240 and red[1] < 12 and red[2] < 12
    assert green[1] > 240 and green[0] < 12 and green[2] < 12
    assert blue[2] > 240 and blue[0] < 12 and blue[1] < 12


def test_u_and_v_are_not_swapped(vc):
    """Swapping U and V turns red into blue. This is the mistake this test exists for."""
    red, _ = pair(vc, 81, 90, 240)
    assert red[0] > red[2], "red must have more R than B"


def test_output_length_is_exact_for_a_full_frame(vc):
    w = h = 4
    data = b"\x40" * (w * h * 2)
    assert len(vc.yuyv_to_rgb(data, w, h)) == w * h * 3


def test_a_truncated_frame_does_not_produce_garbage_length(vc):
    """v4l2 can hand back a short buffer at the end of a stream; the message must still be
    exactly width*height*3 so that the consumer's row stride maths holds."""
    out = vc.yuyv_to_rgb(b"\x40" * 5, 4, 4)      # needs 32 bytes, given 5
    assert len(out) == 4 * 4 * 3
