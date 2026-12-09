"""exposure: the lift of a dim interior (Levels, levels_of, LevelsFollow, Lift)."""

import pickle

import numpy as np
import pytest

from ramms_ui_tools import Box, Overlay, layout_for, render, style
from ramms_ui_tools.exposure import (
    MAX_GAIN,
    TARGET,
    Levels,
    LevelsFollow,
    Lift,
    levels_of,
    lut_distance,
)
from ramms_ui_tools.process import ProcessRenderer
from ramms_ui_tools.taps import Shape

W, H = 640, 480
CAVITY = (160, 120, 480, 360)  # the dim part of the test scene


def scene(seed=3):
    """A bright room round a dim cavity with a few darker and lighter things in it."""
    rng = np.random.default_rng(seed)
    img = np.clip(rng.normal(170, 25, (H, W, 3)), 0, 255).astype(np.uint8)
    x0, y0, x1, y1 = CAVITY
    img[y0:y1, x0:x1] = np.clip(rng.normal(30, 8, (y1 - y0, x1 - x0, 3)), 0, 255).astype(np.uint8)
    img[200:260, 220:300] = 55  # an item, a little lighter
    return img


def cavity_shape():
    x0, y0, x1, y1 = CAVITY
    poly = np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], np.float32)
    return Shape((poly,), tuple(float(v) for v in CAVITY), "inside of microwave")


def luma(a):
    return a[..., :3].astype(np.float32).mean(axis=-1)


# ---------------------------------------------------------------- Levels


def test_identity_levels_change_nothing():
    lv = Levels()
    assert lv.identity
    assert np.array_equal(lv.lut(), np.arange(256, dtype=np.uint8))
    img = scene()
    out = lv.apply(img)
    assert np.array_equal(out, img) and out is not img


def test_lut_is_monotonic_and_clips():
    lut = Levels(20, 120, 0.6).lut()
    assert lut.dtype == np.uint8 and lut.shape == (256,)
    assert np.all(np.diff(lut.astype(int)) >= 0)
    assert lut[0] == 0 and lut[20] == 0 and lut[120] == 255 and lut[255] == 255


def test_mix_and_distance():
    a, b = Levels(), Levels(40, 140, 0.5)
    assert a.mix(b, 0.0) == a and a.mix(b, 1.0) == b
    half = a.mix(b, 0.5)
    assert half.black == pytest.approx(20) and half.gamma == pytest.approx(0.75)
    assert lut_distance(a, a) == 0
    assert lut_distance(a, b) > 50
    assert lut_distance(a, half) < lut_distance(a, b)


# ---------------------------------------------------------------- levels_of


def test_a_bright_full_range_image_is_left_alone():
    ramp = np.tile(np.arange(256, dtype=np.uint8), (64, 1))
    lv = levels_of(np.dstack([ramp] * 3))
    assert lv.gamma == 1.0
    assert lv.black <= 4 and lv.white >= 251


def test_a_dim_region_is_stretched_and_lifted_to_the_target():
    img = scene()
    lv = levels_of(img, CAVITY)
    assert lv.gamma < 1.0
    out = lv.apply(img)
    x0, y0, x1, y1 = CAVITY
    before, after = luma(img[y0:y1, x0:x1]), luma(out[y0:y1, x0:x1])
    assert np.median(after) / 255 == pytest.approx(TARGET, abs=0.08)
    assert np.median(after) > 2.5 * np.median(before)


def test_the_stretch_is_capped_so_noise_is_not_amplified():
    flat = np.full((100, 100, 3), 30, np.uint8)
    flat[::7, ::5] = 33  # almost no range
    lv = levels_of(flat)
    assert lv.white - lv.black >= 255 / MAX_GAIN - 1e-6
    assert 0 <= lv.black <= lv.white <= 255
    assert lv.gamma <= 1.0  # never darker


def test_a_region_as_a_box_a_mask_or_a_shape_measures_the_same():
    img = scene()
    mask = np.zeros((H, W), bool)
    x0, y0, x1, y1 = CAVITY
    mask[y0:y1, x0:x1] = True
    by_box, by_mask, by_shape = (
        levels_of(img, CAVITY),
        levels_of(img, mask),
        levels_of(img, cavity_shape()),
    )
    assert by_box == by_mask
    assert lut_distance(by_box, by_shape) <= 0.5  # the polygon's edge pixels only


def test_measuring_on_the_cavity_lifts_it_more_than_measuring_the_whole_image():
    img = scene()
    whole, cav = levels_of(img), levels_of(img, cavity_shape())
    x0, y0, x1, y1 = CAVITY
    inside = (slice(y0, y1), slice(x0, x1))
    assert np.median(luma(cav.apply(img)[inside])) > np.median(luma(whole.apply(img)[inside])) + 30


def test_bgr_and_grey_inputs():
    img = scene()
    assert levels_of(img[..., ::-1], CAVITY, bgr=True) == levels_of(img, CAVITY)
    grey = luma(img).astype(np.uint8)
    assert lut_distance(levels_of(grey, CAVITY), levels_of(img, CAVITY)) <= 3


def test_bad_regions_are_refused():
    with pytest.raises(ValueError):
        levels_of(scene(), np.zeros((10, 10), bool))
    with pytest.raises(ValueError):
        levels_of(scene(), (1, 2, 3))
    assert levels_of(scene(), (0, 0, 2, 2)) == Levels()  # too few pixels: left alone


# ---------------------------------------------------------------- LevelsFollow


def test_follow_ignores_small_changes_so_a_still_scene_draws_the_same_frame():
    f = LevelsFollow(tau=0.1)
    first = f.at(Levels(20, 110, 0.55), 0.0)
    for k in range(1, 20):  # steam: the measurement wobbles by a grey level or two
        wobble = Levels(20 + (k % 3) * 0.5, 110 - (k % 2), 0.55 + 0.003 * (k % 2))
        assert f.at(wobble, k * 0.04) is first


def test_follow_eases_to_a_real_change_then_snaps_to_it():
    f = LevelsFollow(tau=0.1)
    f.at(Levels(), 0.0)
    goal = Levels(30, 120, 0.5)
    mid = f.at(goal, 0.05)
    assert 0 < lut_distance(mid, goal) < lut_distance(Levels(), goal)
    end = f.at(goal, 1.0)
    assert end is goal
    assert f.at(Levels(), 1.1, key="moved") == Levels()  # a new key jumps


# ---------------------------------------------------------------- the layer


def _frames(layer, height=720, bgr=False, boxes=()):
    img = scene()
    if bgr:
        img = img[..., ::-1].copy()
    plain = Overlay(title="Looking inside", hints=("< > item",), boxes=boxes)
    lifted = Overlay(title="Looking inside", hints=("< > item",), boxes=boxes, layers=(layer,))
    kw = dict(bgr=bgr, aspect=1.0, height=height)
    return (
        img,
        render(img, plain, **kw),
        render(img, lifted, **kw),
        layout_for(img.shape, lifted, aspect=1.0, height=height),
    )


@pytest.mark.parametrize("height", [480, 720])
@pytest.mark.parametrize("bgr", [False, True])
@pytest.mark.parametrize("region", [None, "cavity"])
def test_lift_pickles_renders_and_never_touches_the_bands(height, bgr, region):
    img0 = scene()
    shape = cavity_shape() if region else None
    layer = Lift(levels_of(img0, CAVITY), shape)
    assert pickle.loads(pickle.dumps(layer)).levels == layer.levels
    img, plain, lifted, L = _frames(layer, height, bgr)
    assert np.array_equal(img, scene()[..., ::-1] if bgr else scene())  # the source is untouched
    x0, y0, x1, y1 = L.shown
    assert np.array_equal(plain[:y0], lifted[:y0])  # the title band and the letterbox above
    assert np.array_equal(plain[y1:], lifted[y1:])  # the info band and below
    inside = L.box_to_frame(CAVITY)
    cy, cx = int((inside[1] + inside[3]) / 2), int((inside[0] + inside[2]) / 2)
    assert (
        luma(lifted[cy - 5 : cy + 5, cx - 5 : cx + 5]).mean()
        > luma(plain[cy - 5 : cy + 5, cx - 5 : cx + 5]).mean() + 30
    )
    if region:  # the bright room round the cavity is shaded toward the backdrop
        assert (
            luma(lifted[y0 + 3 : y0 + 13, x0 + 3 : x0 + 13]).mean()
            < luma(plain[y0 + 3 : y0 + 13, x0 + 3 : x0 + 13]).mean() - 20
        )


def test_the_boxes_keep_their_colours_over_a_lift():
    box = (Box((220, 200, 300, 260), "bowl", True),)
    _, plain, lifted, L = _frames(Lift(Levels(20, 110, 0.5), cavity_shape()), boxes=box)
    yellow = np.all(lifted == np.array(style.ROLE_SELECTED, np.uint8), axis=-1)
    assert yellow.sum() > 200  # drawn after the lift, in its exact colour
    assert yellow.sum() == np.all(plain == np.array(style.ROLE_SELECTED, np.uint8), axis=-1).sum()


def test_an_identity_lift_without_a_region_draws_nothing():
    _, plain, lifted, _ = _frames(Lift(Levels()))
    assert np.array_equal(plain, lifted)


def test_a_lift_draws_the_same_in_a_worker_process():
    img = scene()
    ov = Overlay(title="x", layers=(Lift(levels_of(img, CAVITY), cavity_shape()),))
    here = render(img, ov, bgr=False, aspect=1.0, height=360)
    with ProcessRenderer(fallback=False) as worker:
        there = worker.render(img, ov, bgr=False, aspect=1.0, height=360)
    assert np.array_equal(here, there)
