"""render(): the RammpUI frame (sizes, bands, boxes, hints, countdown, scan line) and layers."""

import pickle
import time
from dataclasses import dataclass

import numpy as np
import pytest

from ramms_ui_tools import (
    Z_BANDS,
    Box,
    Countdown,
    Layer,
    Overlay,
    canvas,
    frame_size,
    layout_for,
    render,
    style,
)
from ramms_ui_tools.canvas import Canvas

YELLOW, BLUE, BAND, GOLD = style.ACCENT_YELLOW, style.ITEM_BLUE, style.BAND, style.SCAN_GOLD
MAGENTA = (255, 0, 255)  # a source colour nothing draws
H, W = 360, 640  # the source: 16:9 like a wrist camera
SQ = {"aspect": 1.0, "height": 720}  # RammpUI's square panel
HINTS = ("< > item", "^ v row", "hold at an end to exit")


def src(colour=(0, 0, 0), h=H, w=W):
    img = np.empty((h, w, 3), np.uint8)
    img[:] = colour
    return img


def count(img, rgb, tol=0):
    return int(np.sum(np.all(np.abs(img.astype(int) - np.array(rgb)) <= tol, axis=-1)))


def bands(out):
    """(title band rows, info band rows): from the top / bottom while no row shows the source or
    the letterbox."""

    def run(rows):
        n = 0
        for y in rows:
            if count(out[y : y + 1], MAGENTA, 2) or count(out[y : y + 1], style.LETTERBOX):
                break
            n += 1
        return n

    return run(range(out.shape[0])), run(range(out.shape[0] - 1, -1, -1))


# ---------------------------------------------------------------- sizes and input


@pytest.mark.parametrize(
    "shape,kw,want",
    [
        ((360, 640, 3), SQ, (720, 720, 3)),
        ((480, 640, 3), SQ, (720, 720, 3)),
        ((720, 1280, 3), {"aspect": 0.75, "height": 800}, (800, 600, 3)),
        ((360, 640, 3), {}, (360, 640, 3)),
        ((360, 640), SQ, (720, 720, 3)),  # grey
        ((360, 640, 1), SQ, (720, 720, 3)),
        ((360, 640, 4), SQ, (720, 720, 3)),  # alpha dropped
    ],
)
def test_frame_sizes(shape, kw, want):
    out = render(np.zeros(shape, np.uint8), Overlay(title="T"), bgr=True, **kw)
    assert out.shape == want and out.dtype == np.uint8
    assert frame_size(shape[0], shape[1], kw.get("aspect"), kw.get("height")) == want[:2]


def test_input_is_never_modified():
    img = np.random.default_rng(1).integers(0, 256, (H, W, 3), dtype=np.uint8)
    before = img.copy()
    ov = Overlay(
        title="Title",
        boxes=(Box((100, 100, 200, 250), "cup", True), Box((-50, 300, 900, 400), "wide")),
        hints=HINTS,
        message="A message",
        scanning=0.5,
        crop=(100, 50, 500, 300),
        layers=(Stripe(),),
    )
    render(img, ov, bgr=False, **SQ)
    render(img, ov, bgr=True, **SQ)
    assert np.array_equal(img, before)


def test_out_buffer_is_drawn_into_and_checked():
    out = np.zeros((720, 720, 3), np.uint8)
    got = render(src(MAGENTA), Overlay(title="T"), bgr=False, out=out, **SQ)
    assert got is out and count(out, MAGENTA) > 0
    with pytest.raises(ValueError):
        render(src(), Overlay(), bgr=False, out=np.zeros((10, 10, 3), np.uint8), **SQ)


# ---------------------------------------------------------------- bands and the image area


@pytest.mark.parametrize("crop", [None, (0, 0, 320, 180), (300, 100, 640, 360)])
def test_the_bands_are_never_over_the_image(crop):
    out = render(src(MAGENTA), Overlay(title="Title", hints=HINTS, crop=crop), bgr=False, **SQ)
    top, bottom = bands(out)
    assert top == 78 and bottom == 78
    assert count(out[top : 720 - bottom], MAGENTA) > 0
    assert count(out[:top], BAND) > 0 and count(out[720 - bottom :], BAND) > 0


def test_band_heights_are_settable_and_can_be_dropped():
    out = render(src(MAGENTA), Overlay(title_band=0, info_band=120), bgr=False, **SQ)
    top, bottom = bands(out)
    assert top == 0 and bottom == 120


def test_a_pan_crop_fills_the_square_area():
    # a 2x zoom of a 16:9 image is widened to the area's shape: no letterbox left or right
    out = render(src(MAGENTA), Overlay(hints=HINTS, crop=(160, 90, 480, 270)), bgr=False, **SQ)
    top, bottom = bands(out)
    mid = out[top + 5 : 720 - bottom - 5]
    assert count(mid[:, :3], MAGENTA) == mid.shape[0] * 3
    assert count(mid[:, -3:], MAGENTA) == mid.shape[0] * 3


def test_the_whole_image_is_letterboxed():
    out = render(src(MAGENTA), Overlay(), bgr=False, **SQ)
    lay = layout_for((H, W), Overlay(), **SQ)
    x0, y0, x1, y1 = lay.shown
    assert (x0, x1) == (0, 720) and y0 > 78 and y1 < 642  # 16:9 in a 720 x 564 area
    assert count(out[78:y0], style.LETTERBOX) == 720 * (y0 - 78)
    assert count(out[y0:y1], MAGENTA) == 720 * (y1 - y0)


# ---------------------------------------------------------------- boxes


def test_selected_item_is_yellow_others_blue_in_the_channel_order():
    ov = Overlay(boxes=(Box((100, 100, 200, 250), "cup"), Box((300, 100, 400, 250), "can", True)))
    rgb = render(src(), ov, bgr=False, **SQ)
    bgr = render(src(), ov, bgr=True, **SQ)
    assert count(rgb, YELLOW) > 200 and count(rgb, BLUE) > 200
    assert np.array_equal(bgr, rgb[..., ::-1])


def test_a_box_fully_outside_is_skipped():
    for xyxy in ((-300, -300, -10, -10), (W + 5, 10, W + 200, 100)):
        out = render(src(), Overlay(boxes=(Box(xyxy, "can", True),)), bgr=False, **SQ)
        assert count(out, YELLOW) == 0


def test_the_crop_maps_boxes_through_it():
    # a box at the crop's centre lands at the image area's centre
    ov = Overlay(
        boxes=(Box((300, 160, 340, 200), "", True),), hints=HINTS, crop=(160, 90, 480, 270)
    )
    out = render(src(), ov, bgr=False, **SQ)
    ys, xs = np.nonzero(np.all(out == np.array(YELLOW, np.uint8), axis=-1))
    assert abs(xs.mean() - 360) < 6 and abs(ys.mean() - 360) < 6


def test_a_label_pill_stays_in_the_image_area():
    ov = Overlay(boxes=(Box((0, 0, 100, 120), "food container", True),), hints=HINTS, title="T")
    out = render(src(MAGENTA), ov, bgr=False, **SQ)
    top, bottom = bands(out)
    assert count(out[top : 720 - bottom], YELLOW) > 0
    assert count(out[:top], YELLOW) == 0 and count(out[720 - bottom :], YELLOW) == 0


# ---------------------------------------------------------------- the info band


def test_every_hint_is_drawn_whole(monkeypatch):
    spans = []
    real = Canvas.blit

    def blit(self, alpha, x, y, rgb, split=None, rgb2=None):
        spans.append((x, x + alpha.shape[1], self.w))
        return real(self, alpha, x, y, rgb, split, rgb2)

    monkeypatch.setattr(Canvas, "blit", blit)
    for size in (SQ, {"aspect": 1.0, "height": 360}, {"aspect": 0.75, "height": 480}):
        spans.clear()
        render(src(), Overlay(hints=HINTS), bgr=False, **size)
        assert len(spans) >= 6 and all(0 <= a and b <= w for a, b, w in spans)


def test_the_countdown_fills_the_info_band():
    def lit(f):
        out = render(src(), Overlay(hints=HINTS, countdown=Countdown(f)), bgr=False, **SQ)
        return count(out[650:], YELLOW)

    a, b, c = lit(0.0), lit(0.4), lit(0.9)
    assert a == 0 < b < c


def test_countdown_text_is_the_callers():
    a = render(src(), Overlay(countdown=Countdown(0.3, "Hold < to go back")), bgr=False, **SQ)
    b = render(src(), Overlay(countdown=Countdown(0.3, "Hold v to stop")), bgr=False, **SQ)
    assert not np.array_equal(a[642:], b[642:])


def test_message_goes_in_the_band_without_hints_and_on_the_image_with_them():
    msg = "Let go of the joystick to drive. " * 4
    out = render(src(MAGENTA), Overlay(message=msg), bgr=False, **SQ)
    assert count(out[650:], (255, 255, 255), 10) > 50  # shrunk to fit, in the band
    out = render(src(MAGENTA), Overlay(message="Can't reach it", hints=HINTS), bgr=False, **SQ)
    assert count(out[78:200], BAND) > 200  # the slate pill at the image's top


# ---------------------------------------------------------------- scanning


def test_scan_line_glows_golden_down_the_image():
    for phase in (0.2, 0.6):
        out = render(src(), Overlay(scanning=phase), bgr=False, **SQ)
        col = out[:, 5].astype(int)
        core = [y for y in range(720) if tuple(col[y]) == GOLD]
        assert core
        y = core[len(core) // 2]
        assert col[y - 12].sum() > col[y + 12].sum() > 0  # the trail above outlasts the bloom
    early = [
        y
        for y in range(720)
        if tuple(render(src(), Overlay(scanning=0.2), bgr=False, **SQ)[y, 5]) == GOLD
    ]
    assert early[0] < core[0]  # it moves down with the phase


def test_scan_text_is_the_title_while_scanning_only():
    with_text = render(src(), Overlay(scanning=0.3, scan_text="Looking"), bgr=False, **SQ)
    assert count(with_text[:78], (255, 255, 255), 10) > 50
    blank = render(src(), Overlay(scanning=0.3), bgr=False, **SQ)
    assert count(blank[:78], (255, 255, 255), 10) == 0
    idle = render(src(), Overlay(scan_text="Looking"), bgr=False, **SQ)
    assert count(idle[:78], (255, 255, 255), 10) == 0


# ---------------------------------------------------------------- text cache, speed


def test_text_is_rendered_once_per_string():
    style.text_alpha.cache_clear()
    render(src(), Overlay(hints=HINTS, title="Row 1 of 2"), bgr=False, **SQ)
    misses = style.text_alpha.cache_info().misses
    render(src(), Overlay(hints=HINTS, title="Row 1 of 2"), bgr=False, **SQ)
    assert style.text_alpha.cache_info().misses == misses


def test_the_bundled_font_is_used():
    assert style.font_name() == "Lexend-SemiBold.ttf"


def test_render_720p_is_fast():
    img = np.random.default_rng(0).integers(0, 256, (720, 1280, 3)).astype(np.uint8)
    ov = Overlay(
        boxes=tuple(Box((60 + 200 * i, 200, 220 + 200 * i, 420), "cup", i == 2) for i in range(6)),
        title="Row 2 of 2",
        hints=HINTS,
        message="Can't reach the cup",
        countdown=Countdown(0.4),
        crop=(100, 60, 1180, 668),
    )
    render(img, ov, bgr=True, **SQ)  # warm up (text cached)
    n = 10
    t0 = time.perf_counter()
    for _ in range(n):
        render(img, ov, bgr=True, **SQ)
    assert (time.perf_counter() - t0) / n < 0.020


# ---------------------------------------------------------------- layers


@dataclass(frozen=True)
class Stripe:
    """A test layer: a full-width stripe at frame row y, z as given."""

    y: int = 300
    rgb: tuple = (0, 255, 0)
    z: float = 25.0

    def draw(self, canvas: Canvas, layout) -> None:
        canvas.fill(0, self.y, canvas.w, self.y + 4, self.rgb)


@dataclass(frozen=True)
class Calls:
    """Records the layout it was given (via a class attribute: tests only)."""

    seen = []

    def draw(self, canvas, layout):
        Calls.seen.append(layout)


def test_a_layer_draws_and_satisfies_the_protocol():
    out = render(src(MAGENTA), Overlay(layers=(Stripe(),)), bgr=False, **SQ)
    assert count(out[300:304], (0, 255, 0)) == 720 * 4
    assert isinstance(Stripe(), Layer)


def test_a_layer_gets_the_frames_layout():
    Calls.seen.clear()
    ov = Overlay(crop=(100, 50, 500, 300), layers=(Calls(),))
    render(src(), ov, bgr=False, **SQ)
    assert Calls.seen == [layout_for((H, W), ov, **SQ)]


def test_layers_go_in_z_order_and_the_bands_clip_a_default_layer():
    in_band = Stripe(y=20)  # default z: under the bands
    out = render(src(MAGENTA), Overlay(layers=(in_band,)), bgr=False, **SQ)
    assert count(out[20:24], (0, 255, 0)) == 0
    over = Stripe(y=20, z=Z_BANDS + 1)
    out = render(src(MAGENTA), Overlay(layers=(over,)), bgr=False, **SQ)
    assert count(out[20:24], (0, 255, 0)) == 720 * 4
    # equal z: tuple order, the later on top
    a, b = Stripe(rgb=(0, 255, 0)), Stripe(rgb=(0, 0, 255))
    out = render(src(), Overlay(layers=(a, b)), bgr=False, **SQ)
    assert count(out[300:304], (0, 0, 255)) == 720 * 4
    # under the boxes
    under = Stripe(y=200, z=15.0)
    ov = Overlay(boxes=(Box((0, 0, 640, 360), "", True),), crop=None, layers=(under,))
    lay = layout_for((H, W), ov, **SQ)
    out = render(src(), ov, bgr=False, **SQ)
    assert tuple(out[200, lay.shown[0] + 2]) == YELLOW  # the box outline over the stripe


def test_overlays_with_layers_pickle():
    ov = Overlay(
        title="T",
        boxes=(Box((1, 2, 3, 4), "a", True),),
        hints=HINTS,
        countdown=Countdown(0.5, "Hold > to exit"),
        scanning=0.25,
        crop=(1, 2, 300, 200),
        layers=(Stripe(), Stripe(y=10, z=35.0)),
    )
    back = pickle.loads(pickle.dumps(ov))
    assert back == ov
    assert np.array_equal(render(src(), back, bgr=False, **SQ), render(src(), ov, bgr=False, **SQ))


def test_canvas_helpers_draw_inside_the_frame():
    img = np.zeros((100, 120, 3), np.uint8)
    c = Canvas(img, bgr=True)
    c.shade(-10, -10, 50, 50, (255, 0, 0), 0.5)
    assert tuple(img[10, 10]) == (0, 0, 127) or tuple(img[10, 10]) == (0, 0, 128)
    m = np.zeros((20, 20), bool)
    m[5:10, 5:10] = True
    c.tint(m, 110, 90, (0, 255, 0), 1.0)  # partly off the frame
    assert tuple(img[95, 115]) == (0, 255, 0)
    w, h = c.text("Hi", 0, 60, 20)
    assert w > 0 and h > 0
    x0, y0, x1, y1 = c.pill("ok", 60, 0, 16)
    assert x1 > x0 and y1 > y0
    assert "<" in canvas.ARROWS
