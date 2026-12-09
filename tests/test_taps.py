"""taps: picking a mask under a tap, the two-corner box, box -> mask scoring, the depth cut, the
mapping of a tap through a cropped / letterboxed frame, and the layers (pickle, render)."""

import pickle
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from ramms_ui_tools import Overlay, compute_layout, make_renderer, render
from ramms_ui_tools.canvas import Canvas
from ramms_ui_tools.ros import tap_of
from ramms_ui_tools.style import ACCENT_YELLOW
from ramms_ui_tools.taps import (
    BoxPicker,
    CornerBox,
    Finger,
    Mask,
    MaskLayer,
    MaskPicker,
    TapRipple,
    TwoCorners,
    best_in_box,
    box_matches,
    depth_cut,
    frame_point,
    masks_from_labels,
    pick_mask,
    plane_array,
    shape_of,
    source_radius,
)

ROOT = Path(__file__).resolve().parents[1]
W, H = 640, 360


def rect(x0, y0, x1, y1, w=W, h=H):
    m = np.zeros((h, w), bool)
    m[y0:y1, x0:x1] = True
    return m


def disc(cx, cy, r, w=W, h=H):
    m = np.zeros((h, w), np.uint8)
    cv2.circle(m, (cx, cy), r, 1, -1)
    return m.astype(bool)


@pytest.fixture
def masks():
    return [
        Mask(rect(50, 50, 300, 300), "shelf"),  # big, behind
        Mask(rect(100, 100, 160, 200), "can"),  # in front of the shelf
        Mask(disc(450, 150, 40), "apple"),
    ]


# ------------------------------------------------------------------ masks


def test_mask_fills_its_box_and_area():
    m = Mask(rect(10, 20, 30, 50))
    assert m.box == (10.0, 20.0, 30.0, 50.0)
    assert m.area == 20 * 30
    assert Mask(rect(10, 20, 30, 50), box=(9, 19, 31, 51)).box == (9.0, 19.0, 31.0, 51.0)


def test_masks_from_a_label_image():
    li = np.zeros((H, W), np.uint16)
    li[10:20, 10:30] = 1
    li[100:150, 200:260] = 2
    objs = [
        SimpleNamespace(
            instance_id="can_1", perception_class="can", score=0.9, box=[10, 10, 30, 20], mask_id=1
        ),
        {
            "instance_id": "cup_1",
            "perception_class": "cup",
            "score": 0.8,
            "box": [200, 100, 260, 150],
            "mask_id": 2,
        },
        # lost its pixels to an overlap: its box stands in
        {
            "instance_id": "jar_1",
            "perception_class": "jar",
            "score": 0.5,
            "box": [400, 40, 420, 80],
            "mask_id": 3,
        },
        {
            "instance_id": "x_1",
            "perception_class": "x",
            "score": 0.5,
            "box": [0, 0, 0, 0],
            "mask_id": 0,
        },
    ]
    ms = masks_from_labels(li, objs)
    assert [m.label for m in ms] == ["can", "cup", "jar"]
    assert ms[0].area == 200 and not ms[0].from_box
    assert ms[2].from_box and ms[2].area == 20 * 40
    assert ms[1].instance_id == "cup_1" and ms[1].score == pytest.approx(0.8)
    assert len(masks_from_labels(li, objs, box_fallback=False)) == 2


def test_masks_from_a_half_size_label_image_are_scaled_with_their_boxes():
    li = np.zeros((H // 2, W // 2), np.uint16)
    li[5:10, 5:15] = 1
    obj = {"perception_class": "can", "box": [5, 5, 15, 10], "mask_id": 1}
    (m,) = masks_from_labels(li, [obj], shape=(H, W))
    assert m.mask.shape == (H, W)
    assert m.box == (10.0, 10.0, 30.0, 20.0)
    assert m.area == 10 * 20


def test_plane_array_reads_mono16_with_padding_and_byte_order():
    a = np.arange(12, dtype=np.uint16).reshape(3, 4) * 300
    pad = np.zeros((3, 6), np.uint16)
    pad[:, :4] = a
    for big in (False, True):
        data = pad.astype(">u2" if big else "<u2").tobytes()
        msg = SimpleNamespace(
            encoding="mono16", is_bigendian=int(big), height=3, width=4, step=12, data=data
        )
        np.testing.assert_array_equal(plane_array(msg), a)
    f = np.full((2, 2), 0.75, np.float32)
    msg = SimpleNamespace(
        encoding="32FC1", is_bigendian=0, height=2, width=2, step=8, data=f.tobytes()
    )
    np.testing.assert_array_equal(plane_array(msg), f)
    with pytest.raises(ValueError):
        plane_array(SimpleNamespace(encoding="rgb8", is_bigendian=0))


# ------------------------------------------------------------------ picking


def test_the_smallest_mask_containing_the_tap_wins(masks):
    assert pick_mask(masks, (130, 150)) == pick_mask(masks, (130.9, 150.2))
    p = pick_mask(masks, (130, 150))
    assert (p.index, p.how) == (1, "inside")  # the can, not the shelf behind it
    assert pick_mask(masks, (70, 70)).index == 0  # the shelf


def test_a_tap_beside_a_mask_picks_the_nearest_within_the_radius(masks):
    p = pick_mask(masks, (500, 150), radius=15)  # 10 px right of the apple's edge
    assert (p.index, p.how) == (2, "near")
    assert 9 <= p.distance <= 11
    assert pick_mask(masks, (500, 150), radius=5).index is None
    p = pick_mask(masks, (600, 340), radius=20)
    assert (p.index, p.how) == (None, "none")


def test_pick_off_the_image_is_nothing(masks):
    assert pick_mask(masks, (-5, 10), radius=3).index is None
    assert pick_mask(masks, (W + 10, H + 10), radius=3).index is None


def test_source_radius_scales_with_the_zoom():
    whole = compute_layout(W, H, aspect=1.0, height=720)
    zoomed = compute_layout(W, H, crop=(160, 90, 480, 270), aspect=1.0, height=720)
    assert source_radius(whole, 32) == pytest.approx(32 / whole.scale[0])
    assert source_radius(zoomed, 32) < source_radius(whole, 32)


@pytest.mark.parametrize(
    "crop",
    [None, (160, 90, 480, 270), (400, 200, 640, 360)],  # letterboxed; a 2x pan; a corner crop
)
@pytest.mark.parametrize("shown_at", [720, 1080, 500])  # RammpUI's image_size
def test_a_tap_maps_through_the_layout_to_the_mask_under_it(masks, crop, shown_at):
    lay = compute_layout(W, H, crop=crop, aspect=1.0, height=720)
    k = shown_at / 720.0
    for i, m in enumerate(masks):
        ys, xs = np.nonzero(m.mask)
        j = len(xs) // 2
        src = (xs[j] + 0.5, ys[j] + 0.5)
        fx, fy = lay.to_frame(src)
        if not lay.in_image((fx, fy)):
            continue  # cropped away
        event = {
            "type": "image_tapped",
            "stream_id": "engine/overlay",
            "tap_point": [fx * k, fy * k],
            "image_size": [shown_at, shown_at],
        }
        p = lay.to_source(*tap_of(event))
        assert p[0] == pytest.approx(src[0], abs=1e-6) and p[1] == pytest.approx(src[1], abs=1e-6)
        got = pick_mask(masks, p).index
        assert got == i or (i == 0 and got == 1)  # the shelf's middle pixel may be behind the can
        assert frame_point(lay, event["tap_point"], event["image_size"]) == pytest.approx((fx, fy))
    # a tap on the title band or the letterbox maps to nothing
    assert lay.to_source((360 * k, 5 * k), (shown_at, shown_at)) is None
    if crop is None:
        assert lay.to_source((360 * k, 100 * k), (shown_at, shown_at)) is None  # letterbox


# ------------------------------------------------------------------ two corners


def test_two_corners_makes_a_box_in_either_order_and_a_third_tap_restarts():
    c = TwoCorners(min_size=8)
    assert c.state == "empty"
    assert c.tap((200, 50)) == "first" and c.first == (200.0, 50.0) and c.box is None
    assert c.tap((100, 150)) == "box"
    assert c.box == (100.0, 50.0, 200.0, 150.0)
    assert c.tap((10, 10)) == "first"
    assert c.box is None and c.first == (10.0, 10.0)
    c.clear()
    assert c.state == "empty"


def test_a_second_tap_too_close_moves_the_first_corner():
    c = TwoCorners(min_size=8)
    c.tap((100, 100))
    assert c.tap((104, 180)) == "first"  # 4 px apart in x: too thin
    assert c.first == (104.0, 180.0)
    assert c.tap((160, 120)) == "box"
    assert c.box == (104.0, 120.0, 160.0, 180.0)


# ------------------------------------------------------------------ box -> mask


def test_the_best_mask_in_a_loose_box_is_the_object(masks):
    b = best_in_box(masks, (90, 90, 175, 215))  # the can, ~10 px loose each side
    assert b is not None and b.index == 1
    assert b.inside == pytest.approx(1.0)
    ranked = box_matches(masks, (90, 90, 175, 215))
    assert ranked[0].index == 1 and ranked[-1].score <= ranked[0].score
    shelf = next(r for r in ranked if r.index == 0)
    assert shelf.inside < 0.6  # the box cuts through the shelf


def test_a_box_too_big_or_on_nothing_finds_no_mask(masks):
    assert best_in_box(masks, (500, 250, 600, 340)) is None  # nothing there
    assert best_in_box(masks, (0, 0, W, H)) is None or best_in_box(masks, (0, 0, W, H)).index == 0
    assert best_in_box(masks, (95, 95, 600, 340)) is None  # the can, in a huge box


# ------------------------------------------------------------------ depth cut


def depth_scene():
    d = np.full((H, W), 900, np.uint16)  # a wall, mm
    d[disc(300, 200, 40)] = 600  # an apple
    d[disc(360, 160, 10)] = 605  # something else at the same depth, inside the box, apart
    d[195:205, 295:305] = 0  # a hole in the depth
    return d


def test_depth_cut_takes_the_object_at_the_box_centre():
    d = depth_scene()
    cut = depth_cut(d, (250, 150, 375, 250))
    assert cut is not None and cut.shape == (H, W)
    apple = disc(300, 200, 40)
    inter = np.count_nonzero(cut & apple)
    assert inter / apple.sum() > 0.97  # the hole closed
    assert not cut[160, 360]  # the other thing is not connected
    assert not cut[:, :250].any() and not cut[:, 376:].any()  # nothing outside the box


def test_depth_cut_metres_resampled_and_empty():
    d = depth_scene().astype(np.float32) / 1000.0
    small = cv2.resize(d, (W // 2, H // 2), interpolation=cv2.INTER_NEAREST)
    cut = depth_cut(small, (250, 150, 375, 250), shape=(H, W))
    assert cut is not None and cut.shape == (H, W)
    assert cut[200, 280] and not cut[155, 255]
    assert depth_cut(np.zeros((H, W), np.uint16), (250, 150, 375, 250)) is None
    nan = np.full((H, W), np.nan, np.float32)
    assert depth_cut(nan, (250, 150, 375, 250)) is None
    assert depth_cut(d, (10, 10, 11, 11)) is None


# ------------------------------------------------------------------ the pickers


def test_mask_picker_flow(masks):
    p = MaskPicker(masks)
    assert p.message() == "Tap an object" and p.choice is None
    assert p.tap((130, 150), now=1.0).index == 1
    assert p.choice.label == "can" and p.message().startswith("can:")
    assert p.tap((620, 20), now=2.0, radius=5).index is None
    assert p.choice.label == "can"  # a miss keeps the pick
    assert p.message() == "Nothing there: tap an object"
    p.off_image((10, 10), now=3.0)
    assert p.message() == "Tap on the picture"
    layers = p.layers(3.1)
    assert isinstance(layers[0], MaskLayer) and layers[0].picked == 1
    assert isinstance(layers[1], TapRipple) and layers[1].in_frame and not layers[1].hit
    assert len(p.layers(10.0)) == 1  # the ripple is over
    p.clear()
    assert p.choice is None and p.message() == "Tap an object"


def test_box_picker_resolves_to_sam3_then_to_depth(masks):
    p = BoxPicker(masks[1:2], depth_scene(), shape=(H, W))  # SAM 3 found only the can
    assert p.tap((90, 90), 1.0) == "first"
    assert p.message() == "Tap the opposite corner"
    assert p.tap((175, 215), 2.0) == "box"
    assert p.how == "sam3" and p.result.label == "can"
    assert p.tap((250, 150), 3.0) == "first" and p.result is None
    assert p.tap((375, 250), 4.0) == "box"
    assert p.how == "depth" and p.result.area > 4000
    kinds = [type(x) for x in p.layers(4.1)]
    assert kinds == [CornerBox, MaskLayer, TapRipple]
    p.tap((500, 300), 5.0)
    p.tap((600, 350), 6.0)  # the wall: one flat depth is still "something"
    assert p.how in ("depth", "none")
    nothing = BoxPicker([], None)
    nothing.tap((10, 10), 0.0)
    nothing.tap((50, 50), 0.1)
    assert nothing.how == "none" and nothing.message().startswith("Nothing found")


# ------------------------------------------------------------------ layers


def overlay_with_layers(masks):
    shapes = tuple(shape_of(m.mask, m.label) for m in masks)
    return Overlay(
        title="Tap to pick",
        crop=(40, 20, 600, 340),
        layers=(
            CornerBox(first=(400, 100)),
            CornerBox(box=(80, 80, 200, 220)),
            MaskLayer(shapes, picked=1),
            TapRipple((130.0, 150.0), 0.3),
            TapRipple((10.0, 10.0), 0.6, hit=False, in_frame=True),
            Finger((130.0, 150.0), pressed=True),
            Finger((300.0, 100.0), alpha=0.5),
        ),
    )


def test_shapes_are_small_and_cover_the_mask(masks):
    s = shape_of(masks[2].mask, "apple")
    assert len(pickle.dumps(s)) < 3000  # vs 230 kB for the mask
    m = np.zeros((H, W), np.uint8)
    cv2.fillPoly(m, [np.round(c - 0.5).astype(np.int32) for c in s.contours], 1)
    iou = np.count_nonzero(m.astype(bool) & masks[2].mask) / np.count_nonzero(
        m.astype(bool) | masks[2].mask
    )
    assert iou > 0.95
    holed = rect(10, 10, 100, 100) & ~rect(40, 40, 70, 70)
    assert len(shape_of(holed).contours) == 2


def test_layers_pickle_and_render_the_same(masks):
    img = np.full((H, W, 3), 60, np.uint8)
    ov = overlay_with_layers(masks)
    again = pickle.loads(pickle.dumps(ov))
    a = render(img, ov, bgr=False, aspect=1.0, height=720)
    b = render(img, again, bgr=False, aspect=1.0, height=720)
    np.testing.assert_array_equal(a, b)
    plain = render(
        img, Overlay(title="Tap to pick", crop=ov.crop), bgr=False, aspect=1.0, height=720
    )
    assert (a != plain).any()
    bgr = render(img, ov, bgr=True, aspect=1.0, height=720)
    np.testing.assert_array_equal(bgr[..., ::-1], a)  # a grey source: channel order only


def test_the_picked_mask_is_tinted_yellow(masks):
    img = np.full((H, W, 3), 60, np.uint8)
    shapes = tuple(shape_of(m.mask, m.label) for m in masks)
    ov = Overlay(layers=(MaskLayer(shapes, picked=2),))
    f = render(img, ov, bgr=False, aspect=1.0, height=720)
    lay = compute_layout(W, H, aspect=1.0, height=720)
    x, y = (int(v) for v in lay.to_frame((450, 150)))  # the apple's centre
    px = f[y, x].astype(int)
    assert px[0] > px[2] + 30  # yellow-ish: red over blue
    expected = 60 * 0.65 + np.array(ACCENT_YELLOW) * 0.35
    np.testing.assert_allclose(px, expected, atol=2)
    x, y = (int(v) for v in lay.to_frame((600, 330)))  # off every mask
    assert tuple(f[y, x]) == (60, 60, 60)


def _overlaps(a, b) -> bool:
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


@dataclass(frozen=True)
class _Card:  # a keep_out object, as guides.StickDial is
    r: tuple

    def rect(self, canvas, layout):
        return self.r


@pytest.mark.parametrize("picked", range(9))
def test_the_picked_label_keeps_off_its_neighbours(picked):
    # a crowded bowl: 3 x 3 pieces 30 px wide, 12 px apart; any one picked
    pieces = [
        rect(260 + 42 * i, 120 + 42 * j, 290 + 42 * i, 150 + 42 * j)
        for j in range(3)
        for i in range(3)
    ]
    shapes = tuple(shape_of(m, "piece of food") for m in pieces)
    lay = compute_layout(W, H, aspect=1.0, height=720)
    canvas = Canvas(np.zeros((720, 720, 3), np.uint8), False)
    card = _Card((520, 500, 700, 620))
    layer = MaskLayer(shapes, picked=picked, keep_out=(card,))
    pill = layer.label_rect(canvas, lay)
    assert pill is not None
    for k, sh in enumerate(shapes):
        box = lay.box_to_frame(sh.box)
        assert not _overlaps(pill, box), (picked, k)  # its own outline and every neighbour's
    assert not _overlaps(pill, card.r)
    sx0, sy0, sx1, sy1 = lay.shown
    assert sx0 <= pill[0] and pill[2] <= sx1 and sy0 <= pill[1] and pill[3] <= sy1


def test_the_guide_keeps_a_mask_label_off_the_dial(masks):
    from ramms_ui_tools.guides import SHARED, Phase, StickDial, guide_for

    shapes = tuple(shape_of(m.mask, m.label) for m in masks)
    g = guide_for(SHARED, Phase.select({"left": "item", "right": "item"}), (0.0, 0.0), 0.0)
    ov = g.apply(Overlay(layers=(MaskLayer(shapes, picked=2),)))
    layer = next(x for x in ov.layers if isinstance(x, MaskLayer))
    assert any(isinstance(k, StickDial) for k in layer.keep_out)


def test_layers_render_the_same_in_a_worker_process(masks):
    img = np.full((H, W, 3), 60, np.uint8)
    ov = overlay_with_layers(masks)
    with make_renderer(process=True) as r:
        got = r.render(img, ov, bgr=False, aspect=1.0, height=720)
    np.testing.assert_array_equal(got, render(img, ov, bgr=False, aspect=1.0, height=720))


def test_layers_off_the_shown_image_draw_nothing(masks):
    img = np.full((H, W, 3), 60, np.uint8)
    shapes = (shape_of(masks[2].mask, "apple"),)
    crop = (0, 0, 200, 120)  # the apple is cropped away
    ov = Overlay(crop=crop, layers=(MaskLayer(shapes, picked=0),))
    a = render(img, ov, bgr=False, aspect=1.0, height=720)
    b = render(img, Overlay(crop=crop), bgr=False, aspect=1.0, height=720)
    np.testing.assert_array_equal(a, b)


# ------------------------------------------------------------------ the previews


@pytest.mark.parametrize(
    "script, names",
    [
        ("01_tap_pick_mask", ("tap_pick.gif", "tap_pick.png")),
        ("02_tap_two_corners", ("two_corners.gif", "two_corners.png")),
    ],
)
def test_example_previews_render(tmp_path, script, names):
    path = ROOT / "examples" / script / "preview.py"
    subprocess.run([sys.executable, str(path), "--out", str(tmp_path)], check=True, timeout=120)
    for n in names:
        assert 10_000 < (tmp_path / n).stat().st_size < 300_000


# ------------------------------------------------------------------ SAM 3 on the frame shown


class FakeFuture:
    def __init__(self, resp):
        self.resp, self.cbs = resp, []

    def add_done_callback(self, cb):
        self.cbs.append(cb)

    def finish(self):
        for cb in self.cbs:
            cb(self)

    def result(self):
        return self.resp


class FakeDetect:
    """A Detect client: answers on the second publish of the frame; the first answer is "no
    image" when `miss_first`."""

    def __init__(self, pub, miss_first=False, up=True):
        self.pub, self.miss, self.up = pub, miss_first, up
        self.requests = []
        self.srv_type = SimpleNamespace(Request=lambda **kw: SimpleNamespace(**kw))

    def wait_for_service(self, timeout_sec):
        return self.up

    def call_async(self, req):
        self.requests.append(req)
        ok = not (self.miss and len(self.requests) == 1)
        resp = SimpleNamespace(
            success=ok, message="" if ok else "no image on /x", detections="dets"
        )
        fut = FakeFuture(resp)
        self.pub.on_publish = lambda: len(self.pub.sent) >= 2 and fut.finish()
        return fut


class FakePub:
    topic_name = "/tap_demo/tap_image"

    def __init__(self):
        self.sent, self.on_publish = [], lambda: None

    def publish(self, msg):
        self.sent.append(msg)
        self.on_publish()


def test_detect_on_frame_publishes_the_frame_until_sam3_answers():
    from ramms_ui_tools.taps import detect_on_frame

    pub = FakePub()
    client = FakeDetect(pub, miss_first=True)
    dets, why = detect_on_frame(client, pub, "frame", ["can"], score_threshold=0.4, hz=200)
    assert (dets, why) == ("dets", "")
    assert len(client.requests) == 2  # "no image" asked again
    assert client.requests[0].image_topic == "/tap_demo/tap_image"
    assert client.requests[0].prompts == ["can"] and client.requests[0].score_threshold == 0.4
    assert set(pub.sent) == {"frame"}
    down = FakeDetect(FakePub(), up=False)
    assert detect_on_frame(down, FakePub(), "f", ["can"])[0] is None
    stuck = FakeDetect(pub)
    pub.sent.clear()
    dets, why = detect_on_frame(stuck, FakePub(), "f", ["can"], cancelled=lambda: True)
    assert dets is None and "cancelled" in why
