"""world: the model from set_obstacles' dicts (rpy_deg as the engine writes it), fronts and their
gap, projection with the near-plane cut, the layers (pickle, render at 480 and 720, text size, one
yellow thing, the warn pill, the top view's corner), FollowCamera, and example 12's preview."""

import importlib.util
import math
import pickle
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from ramms_ui_tools import Overlay, render, style
from ramms_ui_tools.boxes import cuboid_edges, project_box3d
from ramms_ui_tools.canvas import Canvas
from ramms_ui_tools.place import look_at
from ramms_ui_tools.render import layout_for
from ramms_ui_tools.world import (
    FIXED,
    ITEM,
    SELECTED,
    Cuboid,
    FollowCamera,
    Front,
    GapPill,
    MeasuredFront,
    ModelWire,
    Scene,
    Target,
    TopView,
    cuboids_from_obstacles,
    front_gap,
    metres,
    rpy_matrix,
    segments,
)

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / "examples" / "12_robot_model"
SQ = dict(aspect=1.0, height=720)
K = np.array([[399.0, 0.0, 320.0], [0.0, 399.0, 200.0], [0.0, 0.0, 1.0]])


def _example():
    spec = importlib.util.spec_from_file_location("example12", EXAMPLE / "preview.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


EX = _example()
T_CAM = EX.camera()
IMG = EX.render_scene(T_CAM)
FIT = EX.model(0.0, slip=(0.008, 0.004))
OFF = EX.model(EX.BIAS_M)


def count(img, rgb, tol=6):
    return int((np.abs(img.astype(int) - np.array(rgb)).max(axis=2) <= tol).sum())


def plain():
    return np.full((400, 640, 3), 120, np.uint8)


# ---------------------------------------------------------------- the model from the engine's dicts


def test_rpy_matrix_inverts_the_engines_rpy_deg():
    rng = np.random.default_rng(3)
    for _ in range(50):
        r, p, y = rng.uniform(-170, 170), rng.uniform(-85, 85), rng.uniform(-170, 170)
        R = rpy_matrix((r, p, y))
        assert np.allclose(R @ R.T, np.eye(3)) and np.isclose(np.linalg.det(R), 1.0)
        assert np.allclose(EX.rpy_deg(R), (r, p, y), atol=1e-3)
    assert np.allclose(rpy_matrix((0, 0, 90)) @ (1, 0, 0), (0, 1, 0))


def test_cuboids_from_obstacles_takes_every_form():
    boxes = EX.fridge_boxes(EX.FRONT, EX.CFG)
    cs = cuboids_from_obstacles(boxes, prefix="fridge_peering_")
    assert [c.key for c in cs][:2] == ["left_wall", "right_wall"] and cs[-1].key == "door"
    assert all(c.kind == FIXED for c in cs)
    assert cs[0].R is None  # a level front square to S: no rotation sent
    assert cs[-1].R is not None  # the door, turned 95 deg
    one = cuboids_from_obstacles(boxes[-1])
    assert one[0].key == "fridge_peering_door" and one[0].R == cs[-1].R
    layer = cuboids_from_obstacles(EX.PERSON, kind=ITEM)
    assert [c.key for c in layer] == ["hips", "lap", "legs", "torso"]
    assert layer[1].center == (0.0127, -0.35075, 0.2774) and layer[1].kind == ITEM
    with pytest.raises(ValueError):
        Cuboid("x", (0, 0, 0), (1, 1, 1), kind="chosen")


def test_the_door_cuboid_is_the_engines_door():
    """The slab's corners from position, rpy_deg and dims: the hinge edge sits at the pin and its
    free edge swings toward the robot (-x), as obstacles.door_boxes builds it."""
    door = cuboids_from_obstacles(EX.door_boxes(EX.FRONT, EX.CFG))[0]
    C = door.corners()
    pin = np.array([EX.FRONT["origin"][0] - 0.0445 + 0.019, EX.FRIDGE_W / 2])
    assert np.min(np.linalg.norm(C[:, :2] - pin, axis=1)) < 0.03  # its hinge edge at the pin
    assert C[:, 0].min() < pin[0] - 0.4  # its free edge out toward the robot, a door's width
    assert C[:, 2].max() - C[:, 2].min() == pytest.approx(EX.FRIDGE_H, abs=1e-4)


# ---------------------------------------------------------------- fronts and the gap


def test_front_of_the_engines_dict():
    f = Front.of(EX.FRONT)
    assert np.allclose(f.normal, (1, 0, 0)) and np.allclose(f.right, (0, -1, 0))
    assert np.allclose(f.up, (0, 0, 1))
    tl, tr, br, bl = f.corners()
    assert tl[1] > tr[1] and tl[2] > bl[2]  # left is +y, up is +z
    assert np.linalg.norm(tr - tl) == pytest.approx(EX.FRIDGE_W)
    g = Front.of({"origin": (1, 0, 0), "normal": (1, 0, 0), "width": 0.4, "height": 0.8})
    assert np.allclose(g.right, f.right)  # no R: from the normal and S's up
    assert Front.of(f) is f


def test_the_gap_says_which_way():
    m = EX.MEASURED
    assert front_gap(m.moved((-0.31, 0, 0)), m).toward_robot == pytest.approx(0.31)
    g = front_gap(m.moved((0.02, 0.1, -0.05)), m)
    assert (g.toward_robot, g.left, g.up) == pytest.approx((-0.02, 0.1, -0.05))
    assert g.distance == pytest.approx(math.sqrt(0.02**2 + 0.1**2 + 0.05**2))
    assert OFF.gap().distance == pytest.approx(0.31)
    assert FIT.gap().distance == pytest.approx(math.hypot(0.008, 0.004))
    assert Scene(OFF.cuboids, OFF.model_front, None).gap() is None


# ---------------------------------------------------------------- projection


def test_a_segment_through_the_camera_plane_is_cut_not_dropped():
    T = np.eye(4)  # S = the optical frame
    ((u0, v0, u1, v1),) = segments([(0.1, 0.0, -1.0)], [(0.1, 0.0, 1.0)], T, K, min_z=0.05)
    # the end behind becomes the segment's point at z = 0.05 (x = 0.1), not dropped
    assert (u0, v0) == pytest.approx((320 + 399 * 0.1 / 0.05, 200))
    assert (u1, v1) == pytest.approx((320 + 399 * 0.1, 200))
    assert segments([(0, 0, -1.0)], [(0, 0, -0.5)], T, K) == ()  # wholly behind
    a, b = [(0.1, 0.2, 1.0)], [(0.3, -0.1, 2.0)]
    ((p0, q0, p1, q1),) = segments(a, b, T, K)
    assert (p0, q0, p1, q1) == pytest.approx((359.9, 279.8, 379.85, 180.05))


def test_a_cuboid_round_the_camera_keeps_its_visible_edges():
    T = np.eye(4)
    edges = cuboid_edges((0, 0, 0.5), (0.4, 0.4, 1.4), None, T, K, min_z=0.02)
    assert 4 <= len(edges) <= 12  # 4 wholly in front, the 4 long ones cut, none behind the cut
    big = render(
        plain(),
        Overlay(
            layers=(
                ModelWire(
                    (Cuboid("c", (0, 0, 0.5), (0.4, 0.4, 1.4)),),
                    tuple(map(tuple, T)),
                    tuple(map(tuple, K)),
                ),
            )
        ),
        bgr=False,
        **SQ,
    )
    assert count(big, style.TEXT_SECONDARY) > 200
    behind = Cuboid("b", (0, 0, -2.0), (0.4, 0.4, 0.4))
    out = render(
        plain(),
        Overlay(layers=(ModelWire((behind,), tuple(map(tuple, T)), tuple(map(tuple, K))),)),
        bgr=False,
        **SQ,
    )
    assert np.array_equal(out, render(plain(), Overlay(), bgr=False, **SQ))


def test_the_model_lies_on_the_drawn_scene():
    """The model projects through the camera that drew the image: the can's red pixels fill the
    box project_box3d gives its cuboid, to a pixel."""
    can = next(c for c in FIT.cuboids if c.key == "can")
    x0, y0, x1, y1 = project_box3d(can.center, can.size, can.R, T_CAM, K)
    r, g, b = (IMG[..., i].astype(int) for i in range(3))
    ys, xs = np.nonzero((r > 2 * g + 20) & (r > 2 * b + 20) & (r > 90))
    assert len(xs) > 300
    assert (xs.min(), ys.min(), xs.max() + 1, ys.max() + 1) == pytest.approx(
        (x0, y0, x1, y1), abs=1.5
    )


# ---------------------------------------------------------------- the layers

SCENES = {
    "fit": dict(scene=FIT, top_view=False),
    "off": dict(scene=OFF, top_view=False),
    "off_top": dict(scene=OFF, top_view=True),
    "warn": dict(scene=OFF, top_view=True, warn_above_m=0.05),
    "unchecked": dict(scene=Scene(OFF.cuboids, OFF.model_front, None), top_view=True),
}


def frame_overlay(name):
    kw = dict(SCENES[name])
    scene = kw.pop("scene")
    layers = scene.layers(T_CAM, K, (640, 400), **kw)
    return Overlay(title=EX.TITLE, hints=EX.HINTS, layers=layers)


@pytest.mark.parametrize("name", sorted(SCENES))
@pytest.mark.parametrize("height", [480, 720])
def test_layers_pickle_and_render(name, height):
    ov = frame_overlay(name)
    back = pickle.loads(pickle.dumps(ov))
    assert back == ov
    a = render(IMG, ov, bgr=False, aspect=1.0, height=height)
    b = render(IMG, back, bgr=False, aspect=1.0, height=height)
    assert a.shape == (height, height, 3) and np.array_equal(a, b)
    assert len(pickle.dumps(ov)) < 30_000  # cheap to send to the worker every frame


@pytest.mark.parametrize("name", sorted(SCENES))
def test_text_is_never_under_the_minimum(name, monkeypatch):
    import ramms_ui_tools.canvas as canvas_mod

    sizes = []
    real = canvas_mod.text_alpha

    def spy(text, px):
        sizes.append((px, text))
        return real(text, px)

    monkeypatch.setattr(canvas_mod, "text_alpha", spy)
    render(IMG, frame_overlay(name), bgr=False, **SQ)
    drawn = [(px, t) for px, t in sizes if t]
    assert drawn and min(drawn)[0] >= style.TEXT_MIN, min(drawn)


def test_the_top_view_is_off_by_default():
    assert not any(isinstance(x, TopView) for x in OFF.layers(T_CAM, K))
    assert any(isinstance(x, TopView) for x in OFF.layers(T_CAM, K, top_view=True))


def test_the_pill_says_a_distance_and_no_verdict_unless_asked():
    assert GapPill(0.31).text == "Model vs camera · 0.31 m"
    assert GapPill(0.31, warn_above_m=0.5).text == "Model vs camera · 0.31 m"
    assert GapPill(0.31, warn_above_m=0.05).text == "Model off · 0.31 m"
    assert GapPill(None, warn_above_m=0.05).text == "Model unchecked"
    assert metres(0.0089) == "0.01 m"
    neutral = render(plain(), Overlay(layers=(GapPill(0.31),)), bgr=False, **SQ)
    warned = render(plain(), Overlay(layers=(GapPill(0.31, 0.05),)), bgr=False, **SQ)
    assert count(neutral, style.DANGER) == 0 and count(warned, style.DANGER) > 2000
    for name in SCENES:  # never a pass colour: no tolerance is known
        assert count(render(IMG, frame_overlay(name), bgr=False, **SQ), style.SUCCESS, 3) == 0


def test_one_yellow_thing_the_selected_item():
    """Yellow only on the selected item's wire (and its square in the top view)."""
    ov = frame_overlay("off_top")
    out = render(IMG, ov, bgr=False, **SQ)
    lay = layout_for(IMG.shape, ov, **SQ)
    chosen = next(c for c in OFF.cuboids if c.kind == SELECTED)
    x0, y0, x1, y1 = lay.box_to_frame(project_box3d(chosen.center, chosen.size, None, T_CAM, K))
    top = next(x for x in ov.layers if isinstance(x, TopView))
    c = Canvas(out.copy(), False)
    cx0, cy0, cx1, cy1 = top.rect(c, lay)
    yellow = np.abs(out.astype(int) - style.ACCENT_YELLOW).max(axis=2) <= 10
    assert yellow[int(y0) - 4 : int(y1) + 5, int(x0) - 4 : int(x1) + 5].sum() > 100
    assert yellow[cy0:cy1, cx0:cx1].sum() > 20
    yellow[int(y0) - 6 : int(y1) + 7, int(x0) - 6 : int(x1) + 7] = False
    yellow[cy0:cy1, cx0:cx1] = False
    assert yellow.sum() == 0
    assert count(out[:78], style.ACCENT_YELLOW) == 0 and count(out[-78:], style.ACCENT_YELLOW) == 0


def test_the_measured_front_is_white_and_named():
    ov = frame_overlay("off")
    front = next(x for x in ov.layers if isinstance(x, MeasuredFront))
    lay = layout_for(IMG.shape, ov, **SQ)
    c = Canvas(np.zeros((720, 720, 3), np.uint8), False)
    r = front.label_rect(c, lay)
    assert r is not None
    for a in front.avoid:  # the label covers no item
        b = lay.box_to_frame(a)
        assert r[2] <= b[0] or r[0] >= b[2] or r[3] <= b[1] or r[1] >= b[3]
    alone = render(plain(), Overlay(layers=(front,)), bgr=False, **SQ)
    assert count(alone, style.WHITE, 2) > 1000


def test_the_top_view_keeps_off_the_selected_item():
    lay = layout_for((400, 640), Overlay(), **SQ)
    c = Canvas(np.zeros((720, 720, 3), np.uint8), False)
    base = OFF.layers(T_CAM, K, (640, 400), top_view=True)[-1]
    x, y = base.place(c, lay)
    assert (x, y) == (458, 300)  # its default: bottom right (720 - 12 - 250, 642 - 12 - 330)

    def with_selected_at(u, v):
        """The selected item moved so the camera sees it near pixel (u, v)."""
        ray = np.linalg.inv(K) @ (u, v, 1.0)
        T_S_cam = np.linalg.inv(T_CAM)
        p = T_S_cam[:3, :3] @ (ray * 0.9) + T_S_cam[:3, 3]
        cs = tuple(
            Cuboid(c.key, tuple(p), (0.2, 0.2, 0.2), kind=SELECTED) if c.kind == SELECTED else c
            for c in OFF.cuboids
        )
        return TopView(Scene(cs, OFF.model_front, OFF.measured_front), base.T_cam_S, base.K)

    x, y = with_selected_at(560, 330).place(c, lay)
    assert (x, y) != (458, 300)  # it left the bottom right
    for u, v in ((80, 330), (560, 330), (560, 80), (80, 80)):
        x, y = with_selected_at(u, v).place(c, lay)
        assert not (x < 360 and y < 200)  # never the top left: the pill is there


def test_the_top_view_draws_the_scene():
    ov = Overlay(layers=OFF.layers(T_CAM, K, (640, 400), top_view=True)[-1:])
    out = render(plain(), ov, bgr=False, **SQ)
    card = out[720 // 2 :, 720 // 2 :]
    assert count(card, style.LETTERBOX) > 5000  # the card
    assert count(card, style.ITEM_BLUE) > 30 and count(card, style.ACCENT_YELLOW) > 10
    assert count(card, style.WHITE) > 200  # the measured front, the arm, the ghost, its words
    empty = TopView(Scene())
    assert render(plain(), Overlay(layers=(empty,)), bgr=False, **SQ).shape == (720, 720, 3)


def test_target_plan_is_an_open_gripper():
    fingers, wrist = Target((1.0, 0.0, 0.1), (0.0, 1.0, 0.0)).plan()
    assert np.linalg.norm(fingers[0] - fingers[-1]) == pytest.approx(0.085)
    assert np.allclose(wrist[0], (1.0, -0.055)) and wrist[1][1] < wrist[0][1]


# ---------------------------------------------------------------- in the feed process


def test_follow_camera_adds_the_model_only_with_a_pose(monkeypatch):
    import ramms_ui_tools.world as world

    assert world.camera_pose(type("F", (), {"header": None, "tf": None})(), "arm_mount") is None
    base = Overlay(title="Top shelf")
    prog = FollowCamera(base, OFF, tuple(map(tuple, K)), (640, 400), top_view=True)
    assert prog.uses_frame and pickle.loads(pickle.dumps(prog)) == prog
    monkeypatch.setattr(world, "camera_pose", lambda frame, S: None)
    assert prog.at(0.0, object()) is base
    monkeypatch.setattr(world, "camera_pose", lambda frame, S: T_CAM)
    ov = prog.at(0.0, object())
    assert ov.title == "Top shelf" and any(isinstance(x, TopView) for x in ov.layers)
    assert [type(x).__name__ for x in ov.layers] == [
        "ModelWire",
        "MeasuredFront",
        "GapPill",
        "TopView",
    ]


def test_tf_matrix():
    import ramms_ui_tools.world as world

    q = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))  # 90 deg about z
    ns = type("N", (), {})
    t = ns()
    t.transform = ns()
    t.transform.translation = type("V", (), {"x": 1.0, "y": 2.0, "z": 3.0})()
    t.transform.rotation = type("Q", (), dict(zip("xyzw", q, strict=True)))()
    T = world.tf_matrix(t)
    assert np.allclose(T[:3, 3], (1, 2, 3)) and np.allclose(T[:3, :3] @ (1, 0, 0), (0, 1, 0))


def test_the_preview_camera_is_a_look_at():
    T = np.linalg.inv(look_at(EX.EYE, EX.LOOK))
    assert np.allclose(T, T_CAM)


# ---------------------------------------------------------------- the preview


def test_example_12_preview_renders(tmp_path):
    script = EXAMPLE / "preview.py"
    out = subprocess.run(
        [sys.executable, str(script), "--out", str(tmp_path)],
        check=True,
        timeout=180,
        capture_output=True,
        text=True,
    )
    assert "0.31 m" in out.stdout
    for name in ("robot_model.gif", "robot_model.png"):
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 300_000, (name, size)
