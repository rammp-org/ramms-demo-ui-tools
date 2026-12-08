"""boxes: label placement (no overlaps, inside the image area), styles, the edge arrow, 3D boxes
projected (a hand-computed case, behind the camera), smoothing, live-or-still, layers pickling."""

import importlib
import pickle

import numpy as np
import pytest

from ramms_ui_tools import Overlay, layout_for, render, style
from ramms_ui_tools.boxes import (
    CUBOID_EDGES,
    Box3D,
    Boxes,
    BoxFollow,
    Item,
    LiveOrStill,
    box3d_corners,
    cuboid_edges,
    draw_items,
    leader_line,
    overlaps,
    place_labels,
    project_box3d,
    reproject,
    scale_K,
)
from ramms_ui_tools.canvas import Canvas
from ramms_ui_tools.preview import stand_in

render_mod = importlib.import_module(
    "ramms_ui_tools.render"
)  # the package's `render` is the function
H, W = 360, 640
SQ = {"aspect": 1.0, "height": 720}
LABELS = ("cup", "can", "food container", "bowl", "yoghurt", "milk", "orange juice", "egg box")
YELLOW, BLUE = style.ACCENT_YELLOW, style.ITEM_BLUE
K = np.array([[500.0, 0, 320], [0, 500.0, 240], [0, 0, 1]])


def src(colour=(0, 0, 0)):
    img = np.empty((H, W, 3), np.uint8)
    img[:] = colour
    return img


def count(img, rgb, tol=0):
    return int(np.sum(np.all(np.abs(img.astype(int) - np.array(rgb)) <= tol, axis=-1)))


def scene(seed, n, crop=None):
    """n random boxes in a 640 x 360 source (some past its edges), one selected."""
    rng = np.random.default_rng(seed)
    items = []
    for i in range(n):
        w, h = rng.uniform(25, 160), rng.uniform(25, 140)
        x, y = rng.uniform(-40, W - w + 40), rng.uniform(-30, H - h + 30)
        items.append(
            Item((x, y, x + w, y + h), str(rng.choice(LABELS)), i == 0, score=rng.uniform(0.3, 1))
        )
    rng.shuffle(items)
    return tuple(items)


def draw(items, crop=None, height=720, **kw):
    ov = Overlay(title="Pick an item", hints=("< > item",), crop=crop)
    lay = layout_for((H, W), ov, aspect=1.0, height=height)
    c = Canvas(np.zeros((lay.height, lay.width, 3), np.uint8), bgr=False)
    return draw_items(c, lay, items, **kw), lay, c


def inside(r, bounds):
    return r[0] >= bounds[0] and r[1] >= bounds[1] and r[2] <= bounds[2] and r[3] <= bounds[3]


# ---------------------------------------------------------------- placement


@pytest.mark.parametrize("seed", range(25))
@pytest.mark.parametrize("n", [6, 14, 30])
def test_dense_scenes_have_no_label_overlaps_and_stay_in_the_image_area(seed, n):
    crop = None if seed % 3 else (120, 60, 520, 300)
    for kw in ({}, {"outline": "corners", "scores": True}):
        pills, lay, c = draw(scene(seed, n), crop=crop, **kw)
        assert overlaps(pills, gap=c.px(4) - 1e-6) == []
        assert all(inside(p, lay.area) for p in pills if p is not None)
        assert all(p[1] >= lay.title_h for p in pills if p is not None)  # never under the title


@pytest.mark.parametrize("seed", range(25))
def test_the_selected_label_is_always_placed_when_its_box_is_shown(seed):
    items = scene(seed, 30)
    pills, lay, _ = draw(items)
    for item, pill in zip(items, pills, strict=True):
        if item.selected:
            x0, y0, x1, y1 = lay.box_to_frame(item.xyxy)
            if x1 > lay.shown[0] and x0 < lay.shown[2] and y1 > lay.shown[1] and y0 < lay.shown[3]:
                assert pill is not None


def test_sparse_labels_sit_just_above_their_boxes():
    items = (Item((100, 150, 200, 250), "cup"), Item((400, 150, 500, 250), "can", True))
    pills, lay, c = draw(items)
    for it, p in zip(items, pills, strict=True):
        x0, y0, _, _ = lay.box_to_frame(it.xyxy)
        assert p[3] <= y0 and y0 - p[3] < c.px(12)  # above, close
        assert abs(p[0] - x0) < c.px(8)  # left-aligned


def test_the_canvas_example_scene_no_longer_overlaps():
    # examples/00_canvas: "food container" ran into the selected "can" (render's built-in boxes)
    _, boxes = stand_in(W, H)
    items = tuple(Item(b, label, label == "can") for b, label in boxes)
    pills, lay, c = draw(items, outline="rect", dim=False, offscreen=False)
    assert all(p is not None for p in pills)
    assert overlaps(pills, gap=c.px(4) - 1e-6) == []


def test_place_labels_respects_bounds_order_and_shrinks_then_gives_up():
    bounds = (0, 0, 200, 100)
    anchors = [(80, 40, 120, 60)] * 6
    sizes = [[(150, 30), (100, 20)]] * 6
    got = place_labels(anchors, sizes, bounds, order=[5, 0, 1, 2, 3, 4])
    assert got[5] is not None and got[5][1] == 0  # first pick: full size
    rects = [g[0] if g else None for g in got]
    assert overlaps(rects) == []
    assert all(inside(r, bounds) for r in rects if r)
    assert any(g is None for g in got)  # no room for all six
    assert any(g is not None and g[1] == 1 for g in got)  # some shrunk


def test_placement_is_fast_enough_for_24_hz():
    import time

    items = scene(3, 30)
    draw(items)  # text cached
    t = time.perf_counter()
    for _ in range(5):
        draw(items, scores=True)
    assert (time.perf_counter() - t) / 5 < 0.040


# ---------------------------------------------------------------- styles


def test_selected_is_yellow_others_blue_and_dimmed_others_fade():
    items = (Item((100, 100, 200, 250), "cup"), Item((300, 100, 400, 250), "can", True))
    lit = render(src(), Overlay(layers=(Boxes(items, dim=False),)), bgr=False, **SQ)
    dim = render(src(), Overlay(layers=(Boxes(items, dim=True),)), bgr=False, **SQ)
    assert count(lit, YELLOW) > 200 and count(lit, BLUE) > 200
    assert count(dim, YELLOW) > 200 and count(dim, BLUE) == 0  # blended toward the image
    faded = tuple(int(v * 0.45) for v in BLUE)
    assert count(dim, faded, 2) > 100
    # nothing selected: nothing dims
    none = tuple(Item(i.xyxy, i.label) for i in items)
    assert count(render(src(), Overlay(layers=(Boxes(none),)), bgr=False, **SQ), BLUE) > 400


def test_corner_brackets_draw_less_than_rectangles():
    items = (Item((100, 100, 300, 300), "", True),)
    rect = render(src(), Overlay(layers=(Boxes(items),)), bgr=False, **SQ)
    corners = render(src(), Overlay(layers=(Boxes(items, outline="corners"),)), bgr=False, **SQ)
    assert 0 < count(corners, YELLOW) < 0.6 * count(rect, YELLOW)


def test_the_score_is_drawn_only_when_asked():
    items = (Item((100, 150, 200, 250), "cup", True, score=0.87),)
    a, lay, _ = draw(items)
    b, _, _ = draw(items, scores=True)
    assert b[0][2] - b[0][0] > a[0][2] - a[0][0]  # "cup 87%" is wider than "cup"


def test_a_mask_outline_follows_the_mask():
    mask = np.zeros((H, W), bool)
    yy, xx = np.mgrid[:H, :W]
    mask[(xx - 320) ** 2 + (yy - 180) ** 2 < 60**2] = True  # a disc inside a bigger box
    items = (Item((200, 60, 440, 300), "", True, mask=mask),)
    out = render(src(), Overlay(layers=(Boxes(items),)), bgr=False, **SQ)
    lay = layout_for((H, W), Overlay(), **SQ)
    cx, cy = lay.to_frame((320, 180))
    r = 60 * lay.scale[0]
    ys, xs = np.nonzero(np.all(out == np.array(YELLOW, np.uint8), axis=-1))
    d = np.hypot(xs - cx, ys - cy)
    assert np.sum(np.abs(d - r) < 3) > 300  # the circle is drawn


def test_a_selected_item_off_the_shown_image_gets_an_edge_arrow_toward_it():
    crop = (0, 0, 320, 180)  # the top-left quarter
    for xyxy, side in (((500, 60, 560, 120), "right"), ((40, 300, 100, 350), "down")):
        ov = Overlay(crop=crop, layers=(Boxes((Item(xyxy, "can", True),)),))
        out = render(src(), ov, bgr=False, **SQ)
        lay = layout_for((H, W), ov, **SQ)
        ys, xs = np.nonzero(np.all(out == np.array(YELLOW, np.uint8), axis=-1))
        assert len(xs) > 100
        if side == "right":
            assert xs.mean() > lay.shown[2] - 120
        else:
            assert ys.mean() > lay.shown[3] - 120
        off = render(
            src(), Overlay(crop=crop, layers=(Boxes((Item(xyxy, "can"),)),)), bgr=False, **SQ
        )
        assert count(off, BLUE) == 0  # an unselected item off the image: nothing


# ---------------------------------------------------------------- the core step uses it


def test_render_builtin_boxes_place_labels_without_overlap(monkeypatch):
    got = []
    real = render_mod.draw_items

    def spy(*a, **kw):
        got.append(real(*a, **kw))
        return got[-1]

    monkeypatch.setattr(render_mod, "draw_items", spy)
    img, boxes = stand_in(W, H)
    from ramms_ui_tools import Box

    ov = Overlay(boxes=tuple(Box(b, label, label == "can") for b, label in boxes))
    render(img, ov, bgr=False, **SQ)
    assert len(got) == 1 and all(p is not None for p in got[0])
    assert overlaps(got[0]) == []
    assert render_mod.Z_BOXES == Boxes().z


# ---------------------------------------------------------------- 3D


def test_projection_matches_a_hand_computed_case():
    # a 20 cm cube 2 m straight ahead: corners at z 1.9 (nearest), x, y = +-0.1
    b = project_box3d((0, 0, 2), (0.2, 0.2, 0.2), None, np.eye(4), K)
    d = 500 * 0.1 / 1.9  # 26.3158 px
    assert b == pytest.approx((320 - d, 240 - d, 320 + d, 240 + d))
    # the camera 1 m further back: T_cam_S adds 1 m along z
    T = np.eye(4)
    T[2, 3] = 1.0
    d = 500 * 0.1 / 2.9
    b = project_box3d((0, 0, 2), (0.2, 0.2, 0.2), None, T, K)
    assert b == pytest.approx((320 - d, 240 - d, 320 + d, 240 + d))
    # rotated 90 deg about z: a 0.4 x 0.1 box becomes 0.1 wide, 0.4 tall
    Rz = ((0, -1, 0), (1, 0, 0), (0, 0, 1))
    b = project_box3d((0, 0, 2), (0.4, 0.1, 0.0), Rz, np.eye(4), K)
    assert b == pytest.approx((320 - 12.5, 240 - 50, 320 + 12.5, 240 + 50))


def test_a_box_wholly_behind_the_camera_is_none_and_partly_behind_keeps_its_side():
    assert project_box3d((0, 0, -2), (0.2, 0.2, 0.2), None, np.eye(4), K) is None
    # half behind, off to the right: the old project_box gave None; clipped at the near plane
    # it stays on the right of the image, past its edge
    b = project_box3d((1, 0, 0), (0.4, 0.4, 1.0), None, np.eye(4), K, min_z=0.02)
    assert b is not None
    assert b[0] == pytest.approx(320 + 500 * 0.8 / 0.5)
    assert b[2] > 10_000  # toward the near plane it runs off to the side
    # straddling the camera: covers the image both ways
    b = project_box3d((0, 0, 0), (1, 1, 1), None, np.eye(4), K)
    assert b[0] < 0 < 640 < b[2] and b[1] < 0 < 480 < b[3]


def test_cuboid_edges_and_corners():
    assert len(CUBOID_EDGES) == 12 and len(set(CUBOID_EDGES)) == 12
    c = box3d_corners((1, 2, 3), (2, 4, 6))
    assert c.min(axis=0) == pytest.approx((0, 0, 0)) and c.max(axis=0) == pytest.approx((2, 4, 6))
    e = cuboid_edges((0, 0, 2), (0.2, 0.2, 0.2), None, np.eye(4), K)
    assert len(e) == 12
    pts = np.array(e).reshape(-1, 2)
    b = project_box3d((0, 0, 2), (0.2, 0.2, 0.2), None, np.eye(4), K)
    assert pts.min(axis=0) == pytest.approx(b[:2]) and pts.max(axis=0) == pytest.approx(b[2:])
    assert len(cuboid_edges((0, 0, 0.05), (0.2, 0.2, 0.2), None, np.eye(4), K)) < 12 + 1


def test_reproject_and_scale_K():
    objs = (Box3D("a", (0, 0, 2), (0.2, 0.2, 0.2)), Box3D("b", (0, 0, -2), (0.2, 0.2, 0.2)))
    got = reproject(objs, np.eye(4), K)
    assert got["b"] is None and got["a"][0] == pytest.approx(320 - 500 * 0.1 / 1.9)
    K2 = scale_K(K, (320, 240), (640, 480))
    assert K2[0, 0] == 250 and K2[1, 2] == 120 and K2[2, 2] == 1


# ---------------------------------------------------------------- over time


def test_box_follow_holds_inside_its_deadband_follows_and_jumps():
    f = BoxFollow(tau=0.05, deadband=2.0, jump=0.5)
    assert f.at({"a": (0, 0, 100, 100)}, 0.0)["a"] == (0, 0, 100, 100)
    assert f.at({"a": (1, 1, 101, 101)}, 0.04)["a"] == (0, 0, 100, 100)  # noise: held
    for i in range(1, 20):
        out = f.at({"a": (10, 0, 110, 100)}, 0.04 * (1 + i))
    assert out["a"][0] == pytest.approx(10, abs=0.1)  # followed
    assert f.at({"a": (300, 0, 400, 100)}, 1.0)["a"] == (300, 0, 400, 100)  # jumped
    assert f.at({"b": (0, 0, 5, 5), "a": None}, 1.1) == {"b": (0, 0, 5, 5)}  # a forgotten
    assert f.at({"a": (0, 0, 100, 100)}, 1.2)["a"] == (0, 0, 100, 100)  # back: a new start


def test_live_or_still_falls_back_and_resumes_after_fresh_frames():
    v = LiveOrStill(max_age_s=1.0, resume_frames=2)
    assert v.choose(now=10.0, stamp=9.8, has_pose=True)
    assert not v.choose(now=10.1, stamp=9.0, has_pose=True) and "old" in v.why
    assert not v.choose(now=10.2, stamp=10.15, has_pose=True)  # one fresh frame: not yet
    assert not v.choose(now=10.25, stamp=10.15, has_pose=True)  # the same frame again
    assert v.choose(now=10.3, stamp=10.25, has_pose=True)  # the second: live
    assert not v.choose(now=10.4, stamp=10.35, has_pose=False) and "pose" in v.why
    assert not v.choose(now=10.5, stamp=10.45, has_pose=True, whole=True)
    assert not v.choose(now=10.6, stamp=10.55, has_pose=True, whole=False) and "left" in v.why


# ---------------------------------------------------------------- layers pickle and render


def test_boxes_layers_pickle_and_render_the_same():
    mask = np.zeros((H, W), bool)
    mask[100:200, 120:220] = True
    wire = cuboid_edges((0, 0, 2), (0.2, 0.2, 0.2), None, np.eye(4), K)
    items = scene(1, 10) + (Item((120, 100, 220, 200), "cup", True, 0.9, mask, wire, "cup_1"),)
    ov = Overlay(title="T", layers=(Boxes(items, outline="auto", scores=True),))
    back = pickle.loads(pickle.dumps(ov))
    assert back == ov  # the mask is not compared (arrays), the rest is
    a = render(src((40, 40, 40)), ov, bgr=True, **SQ)
    b = render(src((40, 40, 40)), back, bgr=True, **SQ)
    assert np.array_equal(a, b) and count(a, YELLOW[::-1]) > 100


def test_boxes_render_in_a_worker_process_the_same():
    from ramms_ui_tools import ProcessRenderer

    img, _ = stand_in(W, H)
    ov = Overlay(title="T", layers=(Boxes(scene(2, 12), outline="corners"),))
    with ProcessRenderer() as r:
        assert np.array_equal(r.render(img, ov, bgr=False, **SQ), render(img, ov, bgr=False, **SQ))


def test_frame_picker_uses_the_pose_at_the_frames_own_stamp_and_falls_back_to_the_still():
    from ramms_ui_tools.boxes import FramePicker

    poses = {1.00: "T100", 1.04: "T104"}  # TF has reached 1.04, not the newest frame (1.08)

    def pose_at(stamp):
        return None if stamp not in poses else np.full((4, 4), stamp)

    p = FramePicker(pose_at, keep=4, max_age_s=1.0, resume_frames=2)
    assert p.pick(1.1) is None  # nothing yet
    for s in (1.00, 1.04, 1.08):
        p.add(s, f"frame {s}")
    got = p.pick(1.1)
    assert got.live and got.image == "frame 1.04" and got.T_cam_S[0, 0] == 1.04
    p.set_still("photo", np.eye(4), 0.5)
    got = p.pick(3.0)  # every frame too old: the still, with its own pose
    assert not got.live and got.image == "photo" and np.array_equal(got.T_cam_S, np.eye(4))
    assert "old" in got.why
    poses[3.0] = poses[3.04] = "T"
    p.add(3.0, "frame 3.0")
    assert not p.pick(3.02).live  # one fresh frame: still the photo
    p.add(3.04, "frame 3.04")
    assert p.pick(3.05).image == "frame 3.04"  # two: live again


def test_a_leader_only_for_a_label_away_from_its_box():
    pill = (0, 0, 50, 20)
    assert leader_line(pill, (0, 24, 50, 80), 10) is None  # just above its box: adjacent
    assert leader_line(pill, (0, 100, 50, 150), 10) == ((25, 20), (25, 100))
    assert leader_line(pill, (200, 0, 260, 20), 10) == ((50, 10), (200, 10))  # beside, far
    # a pill below and right of its box: the line meets the box's bottom edge off its corner
    (p, q) = leader_line((90, 200, 190, 220), (0, 100, 100, 150), 10)
    assert q == (75, 150) and p == (90, 200)
