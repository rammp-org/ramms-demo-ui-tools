"""Layout: the frame's geometry, and the source <-> frame mapping a tap goes through."""

import itertools

import cv2
import numpy as np
import pytest

from ramms_ui_tools import Overlay, compute_layout, fit_region, layout_for, render

SQ = {"aspect": 1.0, "height": 720}

CASES = [  # (src w, src h, crop, aspect, height, title, info)
    (640, 360, None, 1.0, 720, 78, 78),  # letterboxed top and bottom
    (640, 480, None, 1.0, 720, 78, 78),  # letterboxed left and right
    (640, 360, (160, 90, 480, 270), 1.0, 720, 78, 78),  # a 2x pan, widened to the area
    (640, 360, (500, 300, 640, 360), 1.0, 720, 78, 78),  # a corner crop, pushed inside
    (1280, 720, (100, 60, 1180, 668), 1.0, 720, 78, 78),
    (640, 360, None, 0.75, 800, 78, 78),
    (640, 360, (100, 50, 300, 150), 1.0, 1000, 0, 120),  # no title band
    (640, 360, None, None, None, 78, 78),  # the source's own size
    (848, 480, (0, 0, 848, 480), 1.0, 720, 78, 78),
]


def layouts():
    for w, h, crop, aspect, height, tb, ib in CASES:
        yield compute_layout(
            w, h, crop=crop, aspect=aspect, height=height, title_band=tb, info_band=ib
        )


def test_fit_region_widens_the_crop_inside_the_image():
    r = fit_region((160, 90, 480, 270), 640, 360, 720, 564)
    assert r[2] - r[0] == pytest.approx((r[3] - r[1]) * 720 / 564)
    assert 0 <= r[0] and r[2] <= 640 and 0 <= r[1] and r[3] <= 360
    assert r[0] <= 160 and r[2] >= 480
    assert fit_region(None, 640, 360, 720, 564) == (0.0, 0.0, 640.0, 360.0)


@pytest.mark.parametrize("lay", list(layouts()))
def test_the_layout_is_consistent(lay):
    assert lay.area == (0, lay.title_h, lay.width, lay.height - lay.info_h)
    ax0, ay0, ax1, ay1 = lay.area
    x0, y0, x1, y1 = lay.shown
    assert ax0 <= x0 < x1 <= ax1 and ay0 <= y0 < y1 <= ay1
    rx0, ry0, rx1, ry1 = lay.region
    sw, sh = lay.src_size
    assert 0 <= rx0 < rx1 <= sw and 0 <= ry0 < ry1 <= sh
    sx, sy = lay.scale
    assert sx == pytest.approx(sy, rel=0.02)  # no visible stretch


@pytest.mark.parametrize("lay", list(layouts()))
def test_source_to_frame_to_source_round_trips(lay):
    rx0, ry0, rx1, ry1 = lay.region
    for fx, fy in itertools.product((0.0, 0.13, 0.5, 0.77, 0.999), repeat=2):
        p = (rx0 + fx * (rx1 - rx0), ry0 + fy * (ry1 - ry0))
        q = lay.to_frame(p)
        assert lay.in_image(q)
        back = lay.to_source(q)
        assert back == pytest.approx(p, abs=1e-9)


@pytest.mark.parametrize("lay", list(layouts()))
def test_frame_to_source_to_frame_round_trips(lay):
    x0, y0, x1, y1 = lay.shown
    for fx, fy in itertools.product((0.0, 0.31, 0.5, 0.999), repeat=2):
        q = (x0 + fx * (x1 - x0), y0 + fy * (y1 - y0))
        p = lay.to_source(q)
        assert p is not None
        assert lay.to_frame(p) == pytest.approx(q, abs=1e-9)


@pytest.mark.parametrize("lay", list(layouts()))
def test_a_tap_measured_in_another_size_is_rescaled(lay):
    x0, y0, x1, y1 = lay.shown
    q = ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
    want = lay.to_source(q)
    for k in (0.5, 1.37, 2.0):
        size = (lay.width * k, lay.height * k)
        assert lay.to_source((q[0] * k, q[1] * k), size) == pytest.approx(want, abs=1e-9)
    assert lay.to_source(q, (lay.width, lay.height)) == want
    assert lay.to_source(q, [lay.width, lay.height]) == want  # JSON gives lists


def test_taps_on_bands_and_letterbox_are_none():
    lay = compute_layout(640, 360, **SQ)  # 16:9 in a 720 x 564 area: letterbox above and below
    x0, y0, x1, y1 = lay.shown
    assert y0 > 78 and y1 < 642
    for q, where in (
        ((360, 30), "title"),
        ((360, 700), "info"),
        ((360, (78 + y0) / 2), "letterbox"),
        ((360, (y1 + 642) / 2), "letterbox"),
        ((360, 360), "image"),
        ((-1, 360), "outside"),
        ((360, 720), "outside"),
    ):
        assert lay.where(q) == where
        assert (lay.to_source(q) is None) == (where != "image")
    lay = compute_layout(360, 640, **SQ)  # portrait: letterbox left and right
    assert lay.shown[0] > 4
    assert lay.to_source((2, 360)) is None and lay.to_source((360, 360)) is not None
    assert lay.where((2 * 2, 360 * 2), (1440, 1440)) == "letterbox"


def test_a_tap_maps_through_the_crop():
    # the centre of a 2x pan's frame is the crop's centre
    lay = compute_layout(640, 360, crop=(160, 90, 480, 270), **SQ)
    cx, cy = (lay.area[0] + lay.area[2]) / 2, (lay.area[1] + lay.area[3]) / 2
    assert lay.to_source((cx, cy)) == pytest.approx((320, 180), abs=1.0)
    # RammpUI reports a 1000 px tall view of the same frame
    k = 1000 / 720
    assert lay.to_source((cx * k, cy * k), (1000, 1000)) == pytest.approx((320, 180), abs=1.0)


def test_the_mapping_is_the_drawn_pixels():
    """A source pixel's colour shows up where to_frame puts it, and a tap there maps back onto
    that pixel: the image is drawn with the layout's own mapping."""
    rng = np.random.default_rng(3)
    img = np.kron(rng.integers(0, 256, (36, 64, 3)), np.ones((10, 10, 1))).astype(np.uint8)
    for crop in (None, (160, 90, 480, 270), (37, 21, 301, 170)):
        ov = Overlay(crop=crop)
        out = render(img, ov, bgr=False, **SQ)
        lay = layout_for(img.shape, ov, **SQ)
        rx0, ry0, rx1, ry1 = lay.region
        for _ in range(50):
            # the centre of a 10 x 10 block, so interpolation cannot blur it
            bx = rng.integers(rx0 // 10 + 1, (rx1 - 1) // 10)
            by = rng.integers(ry0 // 10 + 1, (ry1 - 1) // 10)
            p = (bx * 10 + 5.0, by * 10 + 5.0)
            fx, fy = lay.to_frame(p)
            assert np.abs(out[int(fy), int(fx)].astype(int) - img[int(p[1]), int(p[0])]).max() <= 2
            sx, sy = lay.to_source((int(fx) + 0.5, int(fy) + 0.5))
            assert (int(sx) // 10, int(sy) // 10) == (bx, by)


def test_resample_matches_the_image_and_keeps_masks_binary():
    img = np.random.default_rng(0).integers(0, 256, (360, 640, 3), dtype=np.uint8)
    ov = Overlay(crop=(100, 50, 500, 300))
    lay = layout_for(img.shape, ov, **SQ)
    out = render(img, ov, bgr=False, **SQ)
    x0, y0, x1, y1 = lay.shown
    assert np.array_equal(out[y0:y1, x0:x1][100:400, 100:400], lay.resample(img)[100:400, 100:400])
    mask = np.zeros((360, 640), bool)
    mask[100:200, 200:300] = True
    m = lay.resample(mask)
    assert m.dtype == bool and m.shape == (y1 - y0, x1 - x0) and m.any()
    labels = np.zeros((360, 640), np.uint8)
    labels[100:200, 200:300] = 7
    assert set(np.unique(lay.resample(labels, cv2.INTER_NEAREST))) == {0, 7}


def test_layout_is_picklable_and_hashable():
    import pickle

    lay = compute_layout(640, 360, crop=(1, 2, 300, 200), **SQ)
    assert pickle.loads(pickle.dumps(lay)) == lay
    assert hash(lay) == hash(compute_layout(640, 360, crop=(1, 2, 300, 200), **SQ))
