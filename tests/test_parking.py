"""parking: poses on the floor, the spot's goal, faces from perception, the floor-plane
projection, the words, the model's hysteresis (parked, the limit, backing up), a simulated driver
that parks by following the words, the layers (pickle, render at 480 and 720, text size, yellow),
and example 10's preview."""

import importlib.util
import math
import pickle
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from ramms_ui_tools import Overlay, render, style
from ramms_ui_tools.boxes import project_box3d
from ramms_ui_tools.guides import ENABLED, Phase, guide_for
from ramms_ui_tools.parking import (
    BACK,
    CHAIR,
    FAR,
    FORWARD,
    NEAR,
    NO_POSE,
    PARKED,
    SETTLING,
    TURN_LEFT,
    TURN_RIGHT,
    Face,
    FloorZone,
    MiniMap,
    ParkModel,
    Pose2D,
    Reason,
    Reasons,
    Spot,
    StatusPill,
    Step,
    Tolerance,
    _Sticky,
    camera_from_world,
    face_from_box,
    face_from_front,
    floor_zone,
    metres,
    offset,
    optical,
    project_floor,
    toward,
    turn_level,
    words,
    wrap,
)
from ramms_ui_tools.preview import stand_in

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / "examples" / "10_drive_to_spot"
SQ = dict(aspect=1.0, height=720)
FRIDGE = Face(3.2, 0.3, math.pi, 0.75, 0.7, "fridge")
FAR_R = Reason("Too far to reach", "Too far: the arm can't reach the top shelf.")
LEFT_R = Reason("Too far left", "Too far left.")
SPOT = Spot(0.45, -0.2, reasons=Reasons(far=FAR_R, left=LEFT_R))
K = np.array([[300.0, 0.0, 320.0], [0.0, 300.0, 200.0], [0.0, 0.0, 1.0]])


def level_camera(height=1.0, x=0.8):
    """A camera at (x, 0, height) in base_link looking straight ahead, level."""
    T = np.eye(4)
    T[:3, 3] = (x, 0.0, height)
    return optical(T)


# ---------------------------------------------------------------- poses


def test_wrap():
    assert wrap(3 * math.pi) == pytest.approx(math.pi)
    assert wrap(-math.pi / 2 - 2 * math.pi) == pytest.approx(-math.pi / 2)
    assert -math.pi < wrap(-math.pi) <= math.pi


def test_pose_compose_inverse_and_to():
    a, b = Pose2D(1.0, 2.0, 0.7), Pose2D(-0.3, 0.5, -2.0)
    i = a * a.inverse()
    assert (i.x, i.y, i.yaw) == pytest.approx((0, 0, 0), abs=1e-12)
    back = a * a.to(b)
    assert (back.x, back.y, back.yaw) == pytest.approx((b.x, b.y, b.yaw))
    assert a.points([[1.0, 0.0]])[0] == pytest.approx((1 + math.cos(0.7), 2 + math.sin(0.7)))
    m = Pose2D.from_matrix((a * b).matrix())
    ab = a * b
    assert (m.x, m.y, m.yaw) == pytest.approx((ab.x, ab.y, ab.yaw))


# ---------------------------------------------------------------- the spot and faces


def test_goal_puts_the_footrests_at_the_standoff_and_the_chair_to_the_side():
    g = SPOT.goal(FRIDGE)
    assert g.yaw == pytest.approx(0.0, abs=1e-12)  # facing the fridge (its door faces -x)
    front = g.points([[CHAIR.front, CHAIR.centre[1]]])[0]
    assert FRIDGE.x - front[0] == pytest.approx(0.45)  # the footrests 45 cm from the door
    centre = g.points([CHAIR.centre])[0]
    assert centre[1] == pytest.approx(FRIDGE.y - 0.2)  # 20 cm to the right of its middle


def test_goal_heading_turns_the_chair_left():
    g = Spot(0.4, heading_deg=10).goal(FRIDGE)
    assert math.degrees(g.yaw) == pytest.approx(10.0)
    front = g.points([[CHAIR.front, CHAIR.centre[1]]])[0]  # the front's middle keeps its place
    assert front == pytest.approx((FRIDGE.x - 0.4, FRIDGE.y))


def test_face_from_front_takes_a_normal_into_the_object():
    f = face_from_front((3.2, 0.3, 1.1), (1.0, 0.0, 0.02), 0.75, label="fridge")
    assert (f.x, f.y, f.width) == pytest.approx((3.2, 0.3, 0.75))
    assert wrap(f.yaw - math.pi) == pytest.approx(0.0)  # outward: toward the room (-x)
    out = face_from_front((0, 0, 0), (1.0, 0.0, 0.0), 1.0, into=False)
    assert out.yaw == pytest.approx(0.0)
    with pytest.raises(ValueError):
        face_from_front((0, 0, 0), (0, 0, 1.0), 1.0)


def test_face_from_box_picks_the_side_toward_the_chair():
    c, R = (3.55, 0.3, 0.9), np.eye(3)
    f = face_from_box(c, (0.7, 0.75, 1.8), R, toward=(0.0, 0.0), label="fridge")
    assert (f.x, f.y) == pytest.approx((3.2, 0.3))
    assert (f.width, f.depth) == pytest.approx((0.75, 0.7))
    assert wrap(f.yaw - math.pi) == pytest.approx(0.0)
    side = face_from_box(c, (0.7, 0.75, 1.8), R, toward=(3.5, 3.0))
    assert (side.y, side.width) == pytest.approx((0.675, 0.7))  # its +y side, 0.7 across


def test_offset_and_toward_signs():
    g = SPOT.goal(FRIDGE)
    short = offset(g * Pose2D(-0.3, 0, 0), g)
    assert short.ahead == pytest.approx(-0.3) and short.left == pytest.approx(0.0)
    o = offset(g * Pose2D(0.0, 0.1, 0.0), g)
    assert o.left == pytest.approx(0.1)
    turned = g * Pose2D(*CHAIR.centre) * Pose2D(0, 0, 0.2) * Pose2D(*CHAIR.centre).inverse()
    o = offset(turned, g)  # turned about the footprint's centre: only the heading is off
    assert (o.ahead, o.left, o.yaw) == pytest.approx((0, 0, 0.2), abs=1e-12)
    t = toward(g * Pose2D(-0.5, 0, 0), g)
    assert (t.x, t.y) == pytest.approx((0.5, 0.0), abs=1e-12)


# ---------------------------------------------------------------- the camera


def test_a_point_ahead_projects_on_the_principal_column():
    T = camera_from_world(Pose2D(), level_camera())
    uv = project_floor([[3.0, 0.0], [3.0, 0.1], [3.1, 0.0]], T, K)
    assert uv[0, 0] == pytest.approx(320.0)
    assert uv[0, 1] == pytest.approx(200.0 + 300.0 * 1.0 / 2.2)  # 1 m below, 2.2 m ahead
    assert uv[1, 0] < 320.0  # to the left is left on the image


def test_the_floor_agrees_with_project_box3d():
    T = camera_from_world(Pose2D(0.4, -0.2, 0.3), level_camera())
    p = (2.5, 0.4)
    uv = project_floor([p, p, p], T, K)[0]
    x0, y0, _, _ = project_box3d((*p, 0.0), (0.0, 0.0, 0.0), None, T, K)
    assert uv == pytest.approx((x0, y0))


def test_a_zone_under_the_camera_is_cut_and_one_behind_is_none():
    T = camera_from_world(Pose2D(), level_camera())
    half_under = project_floor([[0.5, -0.3], [2.0, -0.3], [2.0, 0.3], [0.5, 0.3]], T, K)
    assert half_under is not None and len(half_under) >= 4
    assert np.isfinite(half_under).all() and half_under[:, 1].max() > 1000  # past the bottom
    assert project_floor([[-1.0, -0.3], [0.0, -0.3], [0.0, 0.3], [-1.0, 0.3]], T, K) is None


def test_the_zone_comes_down_the_image_as_the_chair_drives_in():
    goal = SPOT.goal(FRIDGE)
    cam = level_camera(height=0.92, x=0.83)
    rows = []
    for back in (2.0, 1.5, 1.0):
        z = floor_zone(goal, camera_from_world(goal * Pose2D(-back, 0, 0), cam), K)
        rows.append(np.mean([v for _, v in z.front]))
    assert rows[0] < rows[1] < rows[2]
    assert z.label == "park here" and len(z.outline) >= 3 and z.avoid()


# ---------------------------------------------------------------- words


@pytest.mark.parametrize(
    "a,text",
    [(0.04, "0.05 m"), (0.17, "0.15 m"), (0.42, "0.4 m"), (1.3, "1.5 m"), (2.1, "2 m")],
)
def test_metres(a, text):
    assert metres(a) == text


def test_words():
    assert words(Step(FORWARD, 0.4)) == "^ 0.4 m forward"
    assert words(Step(BACK, 0.2)) == "v 0.2 m back"
    assert words(Step(TURN_LEFT, math.radians(6))) == "< turn a little left"
    assert words(Step(TURN_RIGHT, math.radians(30))) == "> turn right"
    assert words(Step(TURN_RIGHT, math.radians(80))) == "> quarter turn right"
    assert words(Step(TURN_LEFT, math.radians(170))) == "< turn round"


def test_turn_words_hold_near_an_edge():
    assert turn_level(13.0) == 1
    assert turn_level(11.0, last=1) == 1  # 1 deg under the edge: held
    assert turn_level(8.0, last=1) == 0


def test_a_distance_does_not_flicker_on_noise():
    s = _Sticky()
    shown = {s(0.35 + 0.02 * math.sin(k)) for k in range(50)}  # 2 cm at a rounding edge
    assert len(shown) == 1
    assert s(0.2) == pytest.approx(0.2)


# ---------------------------------------------------------------- the model


def model(**kw):
    return ParkModel(SPOT, FRIDGE, task="look inside the fridge", **kw)


def test_no_pose():
    p = model().update(None, 0.0)
    assert p.state == NO_POSE and p.goal is None
    ov = p.apply(Overlay(title="x"))
    assert ov.hints == () and ov.message.startswith("Waiting")


def test_parked_needs_settling_then_holds_until_clearly_off():
    m, g = model(), SPOT.goal(FRIDGE)
    assert m.update(g * Pose2D(-0.5, 0, 0), 0.0).state == NEAR
    assert m.update(g, 0.1).state == SETTLING
    assert m.update(g, 0.3).state == SETTLING
    p = m.update(g, 0.55)
    assert p.state == PARKED and p.sentence == "Parked. Press Start to look inside the fridge."
    assert m.update(g * Pose2D(-0.13, 0, 0), 0.7).state == PARKED  # 1.3 x: still parked
    assert m.update(g * Pose2D(-0.16, 0, 0), 0.8).state != PARKED  # past 1.5 x


def test_no_flicker_at_the_tolerance_edge():
    m, g = model(), SPOT.goal(FRIDGE)
    states = []
    for k in range(200):  # wobbling across the edge (10 cm) by odometry noise
        t = 0.05 * k
        pose = g * Pose2D(-0.1 + 0.02 * math.sin(3.1 * t), 0.01 * math.cos(2.3 * t), 0.0)
        states.append(m.update(pose, t).state)
    changes = sum(a != b for a, b in zip(states, states[1:], strict=False))
    assert states[-1] == PARKED and changes <= 2


def test_far_away_and_turned_the_words_turn_first_toward_the_spot():
    m, g = model(), SPOT.goal(FRIDGE)
    p = m.update(g * Pose2D(-2.0, 0.0, -0.9), 0.0)  # 2 m back, turned 50 deg right
    assert p.state == FAR
    assert [s.kind for s in p.steps] == [TURN_LEFT, FORWARD]
    assert p.hints[0].startswith("< ") and p.hints[1] == "^ 2 m forward"
    assert p.sentence == "Drive to the yellow spot in front of the fridge."


def test_lined_up_the_words_say_how_far():
    m, g = model(), SPOT.goal(FRIDGE)
    p = m.update(g * Pose2D(-0.4, 0.0, 0.0), 0.0)
    assert p.hints == ("^ 0.4 m forward",) and p.state == NEAR


def test_in_place_but_turned_turn_on_the_spot():
    m, g = model(), SPOT.goal(FRIDGE)
    ref = Pose2D(*CHAIR.centre)
    p = m.update(g * ref * Pose2D(0, 0, math.radians(20)) * ref.inverse(), 0.0)
    assert [s.kind for s in p.steps] == [TURN_RIGHT] and p.hints == ("> turn right",)


def test_too_far_sideways_to_fix_back_up_and_come_in_again():
    m, g = model(), SPOT.goal(FRIDGE)
    p = m.update(g * Pose2D(-0.2, -0.3, 0.0), 0.0)  # 30 cm right with 20 cm to go
    assert [s.kind for s in p.steps] == [BACK]
    assert "come in again further left" in p.sentence
    p = m.update(g * Pose2D(-0.5, -0.3, 0.0), 1.0)  # backing: not room yet (2 x 0.3 + 0.05)
    assert p.steps[0].kind == BACK
    p = m.update(g * Pose2D(-0.7, -0.3, 0.0), 2.0)  # room now: aim back in, to the left
    assert p.steps[0].kind == TURN_LEFT


def test_backing_up_squares_up_first():
    m, g = model(), SPOT.goal(FRIDGE)
    ref = Pose2D(*CHAIR.centre)
    turned = g * Pose2D(-0.2, -0.3, 0.0) * ref * Pose2D(0, 0, -0.3) * ref.inverse()
    p = m.update(turned, 0.0)  # turned right 17 deg: backing would swing it further right
    assert [s.kind for s in p.steps] == [TURN_LEFT, BACK]
    p = m.update(g * Pose2D(-0.2, -0.3, 0.1), 0.5)  # 6 deg: still squaring (under 4 deg)
    assert p.steps[0].kind == TURN_RIGHT
    p = m.update(g * Pose2D(-0.2, -0.3, 0.03), 1.0)
    assert [s.kind for s in p.steps] == [BACK]


def test_past_the_spot_back_up():
    m, g = model(), SPOT.goal(FRIDGE)
    p = m.update(g * Pose2D(0.3, 0.0, 0.0), 0.0)
    assert [s.kind for s in p.steps] == [BACK] and p.hints == ("v 0.3 m back",)


def test_the_limit_shows_once_stopped_short_and_goes_when_moving():
    m, g = model(), SPOT.goal(FRIDGE)
    short = g * Pose2D(-0.35, 0.0, 0.0)
    shown = [(t, m.update(short, t).limit) for t in np.arange(0.0, 2.0, 0.05)]
    first = next(t for t, lim in shown if lim is not None)
    assert 1.0 <= first <= 1.4 and shown[-1][1] == FAR_R
    p = m.update(short, 2.0)
    assert p.sentence.startswith("Too far: the arm can't reach the top shelf.")
    assert p.apply(Overlay()).message == "Too far to reach"
    moving = [m.update(g * Pose2D(-0.35 + 0.02 * k, 0, 0), 2.0 + 0.05 * k).limit for k in (1, 2)]
    assert moving[-1] is None


def test_far_away_no_limit():
    m, g = model(), SPOT.goal(FRIDGE)
    far = g * Pose2D(-2.0, 0.0, 0.0)
    assert all(m.update(far, t).limit is None for t in np.arange(0, 3, 0.1))


def test_the_sentence_changes_only_with_its_key():
    m, g = model(), SPOT.goal(FRIDGE)
    says = {m.update(g * Pose2D(-0.55 + 0.01 * k, 0, 0), 0.1 * k).say for k in range(30)}
    assert says == {(NEAR,)}  # the amounts change, the sentence doesn't


def test_the_map_zooms_in_with_hysteresis():
    m, g = model(), SPOT.goal(FRIDGE)
    spans = [m.update(g * Pose2D(-d, 0, 0), 0.1 * k).span for k, d in enumerate((3.0, 0.2, 0.0))]
    assert spans[0] > spans[1] >= spans[2]


# ---------------------------------------------------------------- a driver who follows the words


def _example():
    spec = importlib.util.spec_from_file_location("example10", EXAMPLE / "preview.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.parametrize(
    "start",
    [
        Pose2D(-0.45, 1.2, 0.15),  # the preview's: 2.3 m away, aimed past the fridge
        Pose2D(0.0, -1.0, 0.6),  # from the right, turned left
        Pose2D(-0.5, 0.1, 0.0),  # straight on
        Pose2D(1.3, 0.45, -0.3),  # close and 35 cm left: back up and come in again
        Pose2D(-1.0, 0.8, -1.2),  # facing away to the right
    ],
)
def test_a_driver_following_the_words_parks(start):
    ex = _example()
    m, drive = ParkModel(SPOT, FRIDGE), ex.Driver(pause_at=-1.0)
    pose, t, dt, says = start, 0.0, 0.05, set()
    for _ in range(int(40 / dt)):
        p = m.update(pose, t)
        says.add(p.say)
        if p.parked:
            break
        v, w = drive(p, t)
        pose, t = ex.step_pose(pose, v, w, dt), t + dt
    assert p.parked, (start, p.state, p.offset)
    assert SPOT.tolerance.ratio(p.offset) <= 1.0
    assert len(says) <= 6  # the panel isn't re-sent on every wobble


# ---------------------------------------------------------------- layers


def scene_parkings():
    """(name, Parking, FloorZone) in each state, the camera 0.92 m up on a chair."""
    cam = level_camera(height=0.92, x=0.83)
    g = SPOT.goal(FRIDGE)
    out = {}
    for name, pose, t in (
        ("far", g * Pose2D(-1.8, 0.3, -0.5), 0.0),
        ("near", g * Pose2D(-0.4, 0.05, 0.1), 0.0),
        ("parked", g, 1.0),
    ):
        m = model()
        if name == "parked":
            m.update(g, 0.0)
        p = m.update(pose, t)
        out[name] = (p, floor_zone(g, camera_from_world(pose, cam), K))
    m = model()
    short = g * Pose2D(-0.35, 0, 0)
    for t in np.arange(0, 2, 0.1):
        p = m.update(short, t)
    out["limit"] = (p, floor_zone(g, camera_from_world(short, cam), K))
    out["no_pose"] = (model().update(None, 0.0), None)
    return out


SCENES = scene_parkings()


def frame_overlay(name):
    p, z = SCENES[name]
    g = guide_for(ENABLED, Phase.driving(), None, 0.0, engine="Fridge view")
    return g.apply(p.apply(Overlay(title="Drive to the fridge"), z, button="Look inside"))


def test_states():
    assert {n: p.state for n, (p, _) in SCENES.items()} == {
        "far": FAR,
        "near": NEAR,
        "parked": PARKED,
        "limit": NEAR,
        "no_pose": NO_POSE,
    }
    assert SCENES["limit"][0].limit == FAR_R


@pytest.mark.parametrize("name", sorted(SCENES))
@pytest.mark.parametrize("height", [480, 720])
def test_layers_pickle_and_render(name, height):
    img, _ = stand_in(640, 400)
    ov = frame_overlay(name)
    back = pickle.loads(pickle.dumps(ov))
    assert back == ov
    a = render(img, ov, bgr=False, aspect=1.0, height=height)
    b = render(img, back, bgr=False, aspect=1.0, height=height)
    assert a.shape == (height, height, 3) and np.array_equal(a, b)


@pytest.mark.parametrize("name", sorted(SCENES))
def test_text_is_never_under_the_minimum(name, monkeypatch):
    import ramms_ui_tools.canvas as canvas_mod

    sizes = []
    real = canvas_mod.text_alpha

    def spy(text, px):
        sizes.append((px, text))
        return real(text, px)

    monkeypatch.setattr(canvas_mod, "text_alpha", spy)
    img, _ = stand_in(640, 400)
    render(img, frame_overlay(name), bgr=False, **SQ)
    drawn = [(px, t) for px, t in sizes if t]
    assert drawn and min(drawn)[0] >= style.TEXT_MIN, min(drawn)


def count(img, rgb, tol=6):
    return int((np.abs(img.astype(int) - np.array(rgb)).max(axis=2) <= tol).sum())


def test_the_parked_state_is_words_and_a_tick_not_a_colour():
    img = np.full((400, 640, 3), 120, np.uint8)
    out = render(img, frame_overlay("parked"), bgr=False, **SQ)
    top = out[78 + 20 : 78 + 160]  # the pill at the top of the image
    assert count(top, style.SUCCESS) > 50  # the tick
    assert count(out[:78], style.ACCENT_YELLOW) == 0  # nothing yellow in the bands
    assert count(out[-78:], style.ACCENT_YELLOW) == 0
    assert any(isinstance(x, StatusPill) for x in frame_overlay("parked").layers)
    assert not any(isinstance(x, StatusPill) for x in frame_overlay("near").layers)


def test_the_zone_is_yellow_on_the_floor():
    img = np.full((400, 640, 3), 120, np.uint8)
    p, z = SCENES["far"]
    assert z.outline
    out = render(img, Overlay(layers=(z,)), bgr=False, **SQ)
    assert count(out, style.ACCENT_YELLOW) > 500
    empty = render(img, Overlay(layers=(FloorZone(),)), bgr=False, **SQ)
    assert np.array_equal(empty, render(img, Overlay(), bgr=False, **SQ))


def test_the_map_keeps_off_the_zone():
    img = np.full((400, 640, 3), 120, np.uint8)
    p, _ = SCENES["near"]
    from ramms_ui_tools.render import layout_for

    lay = layout_for(img.shape, Overlay(), **SQ)
    from ramms_ui_tools.canvas import Canvas

    c = Canvas(np.zeros((720, 720, 3), np.uint8), False)
    right = (440.0, 250.0, 640.0, 400.0, 1.0)  # the zone in the bottom right of the camera
    spot = MiniMap(CHAIR, p.goal, p.face, avoid=(right,)).place(c, lay)
    assert spot[0] < 360  # it moved to the bottom left
    assert MiniMap(CHAIR, p.goal, p.face).place(c, lay)[0] > 360  # its default: bottom right


def test_tolerance_ratio():
    tol = Tolerance()
    g = SPOT.goal(FRIDGE)
    assert tol.ratio(offset(g, g)) == pytest.approx(0.0)
    assert tol.ratio(offset(g * Pose2D(-0.2, 0, 0), g)) == pytest.approx(2.0)


# ---------------------------------------------------------------- the preview


def test_example_10_preview_renders(tmp_path):
    script = EXAMPLE / "preview.py"
    out = subprocess.run(
        [sys.executable, str(script), "--out", str(tmp_path)],
        check=True,
        timeout=180,
        capture_output=True,
        text=True,
    )
    assert "Parked. Press Start" in out.stdout
    for name in ("drive.gif", "states.png", "drive_to_spot.png"):
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 300_000, (name, size)
