"""ros helpers without ROS (fake messages and ctx), and the digital pan."""

import array
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

from ramms_ui_tools import CropFollow, CropTween, crop, ease_in_out
from ramms_ui_tools import ros as rr

# ---------------------------------------------------------------- no ROS at import time


def test_importing_the_package_imports_no_ros():
    code = (
        "import sys, ramms_ui_tools, ramms_ui_tools.ros, ramms_ui_tools.preview; "
        "print([m for m in sys.modules if m.split('.')[0] in ('rclpy', 'sensor_msgs')])"
    )
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
    assert out.stdout.strip() == "[]"


# ---------------------------------------------------------------- Image <-> numpy


def test_image_data_is_an_unsigned_byte_array_of_the_pixels():
    frame = np.random.default_rng(0).integers(0, 256, (72, 72, 3), dtype=np.uint8)
    data = rr.image_data(frame)
    assert isinstance(data, array.array) and data.typecode == "B"
    assert bytes(data) == frame.tobytes()


def test_image_data_of_a_view_is_its_pixels_in_order():
    frame = np.arange(10 * 12 * 3, dtype=np.uint8).reshape(10, 12, 3)
    view = frame[2:8, 3:9]  # not contiguous
    assert bytes(rr.image_data(view)) == np.ascontiguousarray(view).tobytes()


def fake_msg(arr, encoding, pad=0):
    h, w = arr.shape[:2]
    c = 1 if arr.ndim == 2 else arr.shape[2]
    rows = np.zeros((h, w * c + pad), np.uint8)
    rows[:, : w * c] = arr.reshape(h, w * c)
    return SimpleNamespace(
        encoding=encoding, height=h, width=w, step=w * c + pad, data=rows.tobytes()
    )


@pytest.mark.parametrize("pad", [0, 4])
def test_image_array_reads_rgb_bgr_and_mono_with_row_padding(pad):
    rgb = np.random.default_rng(1).integers(0, 256, (6, 5, 3), dtype=np.uint8)
    a, bgr = rr.image_array(fake_msg(rgb, "rgb8", pad))
    assert not bgr and np.array_equal(a, rgb)
    a, bgr = rr.image_array(fake_msg(rgb, "bgr8", pad))
    assert bgr and np.array_equal(a, rgb)
    mono = rgb[..., 0].copy()
    a, bgr = rr.image_array(fake_msg(mono, "mono8", pad))
    assert not bgr and np.array_equal(a, mono)
    assert rr.image_array(fake_msg(mono, "16UC1", pad)) == (None, False)


# ---------------------------------------------------------------- taps


def test_tap_of_reads_image_taps_only():
    ev = {
        "type": "image_tapped",
        "stream_id": "engine/overlay",
        "tap_point": [1.5, 2],
        "image_size": [720, 720],
    }
    assert rr.tap_of(ev) == ((1.5, 2.0), (720, 720))
    assert rr.tap_of({"type": "button", "button_id": "stop"}) is None
    assert rr.tap_of({"type": "image_tapped"}) is None
    assert rr.tap_of(None) is None


# ---------------------------------------------------------------- Heartbeat


class FakeCtx:
    def __init__(self):
        self.sent = []
        self.other = "passed through"

    def progress(self, phase, pct, message="", pausable=True):
        self.sent.append((phase, pct, message, pausable))


def test_heartbeat_resends_the_last_progress_while_silent():
    ctx = FakeCtx()
    with rr.Heartbeat(ctx, period_s=0.05) as hb:
        hb.progress("waiting", 10.0, "Tap the cup")
        deadline = time.monotonic() + 3.0
        while len(ctx.sent) < 3 and time.monotonic() < deadline:
            time.sleep(0.02)
    assert len(ctx.sent) >= 3 and set(ctx.sent) == {("waiting", 10.0, "Tap the cup", True)}
    assert hb.other == "passed through"


def test_heartbeat_sends_nothing_before_the_first_progress():
    ctx = FakeCtx()
    with rr.Heartbeat(ctx, period_s=0.02):
        time.sleep(0.1)
    assert ctx.sent == []


# ---------------------------------------------------------------- pan

W, H = 640, 400
ROW = [(100, 150, 180, 250), (260, 150, 340, 250), (420, 150, 500, 250)]


def test_crop_keeps_the_aspect_and_contains_the_boxes_and_focus():
    for f in ROW:
        c = crop(ROW, f, W, H, max_zoom=3.0, margin=0.05)
        assert c is not None
        x0, y0, x1, y1 = c
        assert 0 <= x0 < x1 <= W and 0 <= y0 < y1 <= H
        assert abs((y1 - y0) / (x1 - x0) - H / W) < 0.02
        assert x0 <= f[0] and f[2] <= x1 and y0 <= f[1] and f[3] <= y1


def test_crop_moves_with_the_focus_and_is_at_most_max_zoom():
    left = crop(ROW, ROW[0], W, H, 4.0, 0.0)
    right = crop(ROW, ROW[2], W, H, 4.0, 0.0)
    assert left[0] <= right[0]
    one = ROW[1]
    x0, _, x1, _ = crop([one], one, W, H, max_zoom=2.0, margin=0.0)
    assert x1 - x0 >= W / 2 - 1
    x0, _, x1, _ = crop([one], one, W, H, max_zoom=4.0, margin=0.0)
    assert W / 4 - 1 <= x1 - x0 < W / 2


def test_boxes_wider_than_the_image_show_it_whole():
    wide = [(-50, 100, 200, 200), (500, 100, 700, 200)]
    assert crop(wide, wide[0], W, H, 3.0, 0.05) is None
    assert crop([], None, W, H, 3.0, 0.05) is None


def test_ease_in_out():
    assert ease_in_out(0) == 0 and ease_in_out(1) == 1 and ease_in_out(0.5) == pytest.approx(0.5)
    assert 0.05 < ease_in_out(1 / 6) < 0.08
    assert ease_in_out(-1) == 0 and ease_in_out(2) == 1


def test_the_tween_eases_and_jumps_on_a_new_image():
    full = (0, 0, W, H)
    tw = CropTween(0.25, lead=1 / 24)
    a, b = (0, 0, 320, 200), (320, 200, 640, 400)
    assert tw.at(a, full, "img", 0.0) == a
    first = tw.at(b, full, "img", 1.0)
    assert a[0] < first[0] < b[0]  # the first frame already moves
    assert tw.moving(1.1)
    assert tw.at(b, full, "img", 1.3) == b and not tw.moving(1.3)
    assert tw.at(a, full, "new", 1.31) == a  # a new image: no tween
    assert tw.at(None, full, "new", 2.0) is not None  # easing out to the whole image ...
    assert tw.at(None, full, "new", 3.0) is None  # ... and there


def test_the_follow_follows_smoothly_without_jitter():
    f, full = CropFollow(tau=0.08, deadband=2.0), (0, 0, W, H)
    a = (100.0, 50.0, 420.0, 250.0)
    assert f.at(a, full, "k", 0.0) == (100, 50, 420, 250)
    for k in range(1, 20):  # 1 px of noise: the crop stays put
        n = 1.0 if k % 2 else -1.0
        assert f.at(tuple(v + n for v in a), full, "k", k / 15) == (100, 50, 420, 250)
    b = (300.0, 50.0, 620.0, 250.0)  # a jump: moves from its first frame, there in ~3 tau
    t0 = 20 / 15
    first = f.at(b, full, "k", t0 + 1 / 15)
    assert 100 < first[0] < 300
    xs = [f.at(b, full, "k", t0 + k / 15)[0] for k in range(2, 6)]
    assert all(x1 >= x0 for x0, x1 in zip([first[0], *xs], xs, strict=False)) and xs[-1] >= 295
    assert f.at(a, full, "other", 3.0) == (100, 50, 420, 250)  # a new frame size: a jump
    assert f.at(None, full, "other", 3.0 + 10.0) is None
