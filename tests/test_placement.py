"""placement (the data format, the region: erosion, slack, target, hysteresis, the empty case),
ParkModel(region=...), the floor box (its size and signs, the map and the floor agreeing), the
lineup layers, and example 13's preview and abra frames."""

import json
import math
import pickle
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from ramms_ui_tools import render
from ramms_ui_tools.lineup import (
    DESIGNS,
    MICROWAVE,
    LineUp,
    box_sentence,
    box_zone,
    floorbox_overlay,
    hand_off_now,
    hint,
    is_tight,
    lineup_overlay,
)
from ramms_ui_tools.parking import (
    BACK,
    FORWARD,
    PARKED,
    TURN_LEFT,
    TURN_RIGHT,
    Face,
    Footprint,
    MiniMap,
    ParkBox,
    ParkModel,
    Pose2D,
    Spot,
    camera_from_world,
    optical,
    project_floor,
)
from ramms_ui_tools.place import Camera, look_at
from ramms_ui_tools.placement import (
    GEN15,
    GEN15_FOOTPRINT,
    ROBOT,
    SIM,
    Axis,
    ChairMount,
    Margin,
    PlacementData,
    PlacementRegion,
    RegionSpot,
    Slack,
    TaskInfo,
    anchor_for,
    convert_grid_results,
    grown_box,
    placement_from_front,
    robot_rows,
)

ROOT = Path(__file__).resolve().parents[1]
EX = ROOT / "examples" / "13_placement_zone"
DATA = EX / "data"
GRIDS = Path.home() / "code-stuff/placement-grid-data/kitchen_placement_grid_2026-12-09"
FIVE = ("mw_open", "mw_close", "mw_grab", "mw_place", "mw_button")
FOUR = ("mw_open", "mw_grab", "mw_place", "mw_button")


@pytest.fixture(scope="module")
def fridge():
    return PlacementData.load(DATA / "fridge.json")


@pytest.fixture(scope="module")
def microwave():
    return PlacementData.load(DATA / "microwave.json")


def grid_data(ok, *, step=(0.03, 0.03, 6.0), start=(0.70, -0.20, 0.0), task="t") -> PlacementData:
    """Synthetic data: one task, sim samples, ok[i, j, k] at the grid's cells."""
    ok = np.asarray(ok, bool)
    axes = [Axis(start[k], step[k], ok.shape[k]) for k in range(3)]
    rows = [
        [axes[0].values[i], axes[1].values[j], axes[2].values[k], 1, int(ok[i, j, k])]
        for i, j, k in np.ndindex(ok.shape)
    ]
    return PlacementData("box", 0.502, *axes, {task: TaskInfo(task)}, {(task, SIM): np.array(rows)})


# ================================================================ the data and the converter


def test_the_committed_data_reproduces_report_md(fridge, microwave):
    r = PlacementRegion(fridge)
    assert r.cells == 368  # REPORT.md: fridge 368 shared placements
    per_yaw = {float(y): int(r.feasible[:, :, k].sum()) for k, y in enumerate(fridge.yaw.values)}
    assert per_yaw == {-18: 55, -12: 58, -6: 54, 0: 58, 6: 52, 12: 51, 18: 40}  # fridge.md
    assert r.robust == pytest.approx((0.84, -0.25, 0.0))  # "most robust: (0.84, -0.25), yaw 0"
    five = PlacementRegion(microwave, FIVE)
    assert five.empty and five.cells == 0  # no placement passes all five
    assert int(five.unknown.sum()) == 363  # not failed by any task, not run by some
    assert int(r.unknown.sum()) == 0
    four = five.partial()
    assert four.tasks == FOUR and four.cells == 8  # (0.80, -0.25/-0.20) at yaw -6, 0, 6, 12
    xy = {(round(x, 2), round(y, 2)) for x, y, _ in four.centres()}
    assert xy == {(0.80, -0.25), (0.80, -0.20)}
    assert sorted({round(w) for *_, w in four.centres()}) == [-6, 0, 6, 12]


def test_per_task_counts_match_combine(fridge, microwave):
    ok = {t: int((fridge.outcome(t) == 1).sum()) for t in fridge.tasks}
    assert ok == {"fridge_open": 840, "fridge_close": 645, "fridge_peer": 1165, "fridge_grab": 633}
    ok = {t: int((microwave.outcome(t) == 1).sum()) for t in microwave.tasks}
    assert ok == {"mw_open": 234, "mw_close": 0, "mw_grab": 643, "mw_place": 816, "mw_button": 597}
    assert fridge.tasks["fridge_close"].variant == {"hold": "1"}
    assert microwave.tasks["mw_button"].variant == {"button": "start_30s"}


def test_round_trip(fridge, tmp_path):
    path = fridge.save(tmp_path / "f.json")
    back = PlacementData.load(path)
    assert back.axes() == fridge.axes() and back.tasks == fridge.tasks
    for t in fridge.tasks:
        assert np.array_equal(back.outcome(t), fridge.outcome(t))
    assert json.loads(path.read_text())["format"] == "ramms-placement/1"
    assert path.stat().st_size < 200_000


@pytest.mark.skipif(not GRIDS.is_dir(), reason="the kitchen placement grids are not here")
@pytest.mark.parametrize("app", ["fridge", "microwave"])
def test_converting_the_grids_again_gives_the_committed_file(app):
    fresh = convert_grid_results(GRIDS / "results", app)
    committed = PlacementData.load(DATA / f"{app}.json")
    assert fresh.to_dict()["samples"] == committed.to_dict()["samples"]


def test_robot_runs_add_to_a_sim_grid(microwave):
    # the line-up's reference placement (start_placement.json, 2026-12-08): open and close OK
    handle, normal = (0.6833, -0.1779, 0.3215), (-0.9992, 0.0387, 0.0)
    x, y, yaw = placement_from_front(handle, normal)
    assert (x, y) == pytest.approx((0.6833, -0.1779)) and yaw == pytest.approx(-2.2, abs=0.05)
    recs = [{"task": "close", "ok": True, "handle_in_base": handle, "normal_in_base": normal}]
    rows = robot_rows(recs, "mw_close")
    assert rows.shape == (1, 5) and rows[0, 3:].tolist() == [1, 1]
    d = PlacementData.from_dict(microwave.to_dict())
    cell = tuple(ax.index(v) for ax, v in zip(d.axes(), (x, y, yaw), strict=True))
    assert d.outcome("mw_close")[cell] == 0  # sim: the close plans nowhere
    d.add_runs("mw_close", ROBOT, rows)
    assert d.outcome("mw_close")[cell] == 1  # the robot run decides its cell
    assert int((d.outcome("mw_close") == 1).sum()) == 1
    d.add_runs("mw_close", ROBOT, [[x, y, yaw, 3, 0]])  # 1 of 4: under robot_min_rate
    assert d.outcome("mw_close")[cell] == 0
    with pytest.raises(ValueError):
        d.add_runs("mw_close", "guess", rows)


# ================================================================ the region


def test_erosion_keeps_only_points_whose_margin_is_feasible():
    ok = np.ones((7, 7, 1), bool)
    ok[3, 3, 0] = False  # a hole in the middle; cells 3 cm, so the hole is x 0.775 .. 0.805
    r = PlacementRegion(grid_data(ok), margin=Margin(0.01, 0.01, 1.5))
    x, y = r.data.x.values, r.data.y.values
    assert not r.good((x[3], y[3], 0.0))  # the hole
    assert r.good((x[1], y[1], 0.0))  # two cells away
    assert r.good((x[2], y[3], 0.0))  # its neighbour's centre: 1.5 cm from its edge
    assert not r.good((x[2] + 0.01, y[3], 0.0))  # 1 cm toward it: its margin reaches the hole
    assert r.good((x[2] + 0.01, y[3], 0.0), Margin(0.0, 0.0, 0.0))  # still feasible itself
    assert not r.good((x[0] - 0.01, y[3], 0.0))  # within the margin of the grid's edge
    assert not r.good((x[1], y[1], 4.0))  # yaw past the grid (one 6 deg layer, +-3)
    far = np.array([[x[1], y[1], -40.0], [x[1], y[1], 40.0], [5.0, 5.0, 0.0]])
    assert not r.good(far).any()  # wholly outside the grid is never in


def test_slack_follows_the_data():
    # x: 3 cells deep (9 cm), y: 11 cells wide (33 cm), yaw: one 30 deg layer
    ok = np.ones((3, 11, 1), bool)
    data = grid_data(ok, step=(0.03, 0.03, 30.0), start=(0.80, -0.30, 0.0))
    chair = ChairMount(Pose2D(0.0, 0.0, 0.0), Footprint(-0.5, 0.5, -0.3, 0.3))  # turns at mount
    r = PlacementRegion(data, margin=Margin(0.01, 0.01, 1.0), chair=chair)
    s = r.slack((0.83, -0.15, 0.0))
    assert s.ahead[0] == pytest.approx(-0.035, abs=0.003)  # back 3.5 cm: x to 0.865 (- 1 cm)
    assert s.ahead[1] == pytest.approx(0.035, abs=0.003)
    assert s.left[1] - s.left[0] > 0.25  # the wide axis: wide
    assert s.tolerance().along < s.tolerance().across
    assert r.slack((0.70, -0.15, 0.0)) == type(s)(cap=s.cap)  # outside: none


def test_the_target_is_the_nearest_robust_point_and_here_once_inside(fridge):
    region = PlacementRegion(fridge)
    spot = RegionSpot(region)
    face = Face(0.0, 0.0, math.pi, 0.4)
    q = np.array([1.05, -0.24, -10.0])  # 20 cm too far, turned 10 deg: the angle is fine there
    fx = spot.fix(spot.goal_for(q, face), face)
    assert not fx.inside
    assert fx.target[2] == pytest.approx(-10.0, abs=1.5)  # no turn asked
    assert fx.target[1] == pytest.approx(-0.24, abs=0.02)
    assert fx.offset.ahead < -0.1 and abs(math.degrees(fx.offset.yaw)) < 1.5
    assert region.good(np.array(fx.target), region.margin.scaled(1.5))  # clearly in
    inside = np.array([0.80, -0.33, -7.0])  # in, not centred
    assert region.good(inside)
    fx = spot.fix(spot.goal_for(inside, face), face)
    assert fx.inside and np.allclose(fx.target, inside) and fx.offset.distance < 1e-9


def test_hysteresis_in_at_the_margin_out_past_it():
    ok = np.zeros((9, 9, 3), bool)
    ok[2:7, 2:7, :] = True  # x 0.76 .. 0.88 feasible, edges at 0.745 and 0.895
    r = PlacementRegion(grid_data(ok), margin=Margin(0.015, 0.015, 1.5), hysteresis=0.5)
    spot = RegionSpot(r)
    face = Face(0.0, 0.0, math.pi, 0.4)
    y = r.data.y.values[4]

    def at(x):
        return spot.fix(spot.goal_for((x, y, 0.0), face), face).inside

    assert not at(0.885)  # 1 cm from the edge: within the margin, not in
    assert at(0.85)  # in
    assert at(0.885)  # stays in: the leave margin is 0.75 cm
    assert not at(0.89)  # 0.5 cm from the edge: out
    assert not at(0.885)  # and in again only at the margin
    spot.reset()
    assert not at(0.885)


def test_no_zone_names_the_task_and_offers_the_rest(microwave):
    r = PlacementRegion(microwave, FIVE)
    e = r.explain()
    assert e.excluded_by == ("mw_close",) and e.nowhere == ("mw_close",)
    assert e.partial == FOUR and e.partial_cells == 8
    assert e.short() == "No spot to close the door"
    assert "close the door anywhere" in e.sentence("microwave")
    assert "line up for the rest" in e.sentence("microwave")
    with pytest.raises(ValueError, match="No spot to close the door"):
        RegionSpot(r)
    assert PlacementRegion(microwave, FOUR).explain() is None


def test_a_task_that_works_only_where_another_doesnt_is_named():
    a = np.zeros((4, 4, 1), bool)
    a[:2] = True
    data = grid_data(a, task="left_half")
    b = ~a
    data.add_runs("right_half", SIM, grid_data(b, task="x").samples[("x", SIM)])
    e = PlacementRegion(data).explain()
    assert e.nowhere == () and len(e.excluded_by) == 1 and e.partial_cells == 8


# ================================================================ ParkModel(region=...)


def model(data, tasks=None, q=None):
    region = PlacementRegion(data, tasks)
    spot = RegionSpot(region)
    face = Face(0.0, 0.0, math.pi, 0.4, 0.5, "fridge")
    m = ParkModel(
        None,
        face,
        region.chair.footprint,
        region=spot,
        settle_s=0.6,
        aim_deg=12.0,
        lead_min=0.15,
        lead_max=0.4,
        approach_m=0.3,
    )
    return m, spot.goal_for(q, face)


def settle(m, pose, n=8):
    p = None
    for k in range(n):
        p = m.update(pose, 0.25 * k)
    return p


def test_inside_but_not_centred_is_lined_up(fridge):
    m, pose = model(fridge, q=(0.80, -0.33, -7.0))
    p = settle(m, pose)
    assert p.state == PARKED and p.zone.inside and p.hints == ()


def test_an_insensitive_axis_is_not_asked_for(fridge):
    m, pose = model(fridge, q=(1.00, -0.24, -10.0))  # 10 deg off square: fine for the fridge
    p = settle(m, pose)
    assert [s.kind for s in p.steps] == [FORWARD]
    assert not any(k in h for h in p.hints for k in ("turn", "<", ">"))


def test_outside_a_move_is_always_said(microwave):
    m, pose = model(microwave, FOUR, q=(0.822, -0.225, 3.0))  # 1 cm past the 2 cm deep zone
    p = settle(m, pose)
    assert p.state != PARKED and p.steps
    assert p.steps[0].kind in (BACK, FORWARD, TURN_LEFT, TURN_RIGHT)


def test_parkmodel_without_a_region_is_unchanged():
    with pytest.raises(ValueError):
        ParkModel(None, Face(0, 0, math.pi, 0.4))
    m = ParkModel(Spot(0.4), Face(3.0, 0.0, math.pi, 0.6))
    p = m.update(Pose2D(0.0, 0.0, 0.0), 0.0)
    assert p.zone is None and p.steps


# ================================================================ the floor box

# example 10's fridge Face, its handle bar's front in odom, and a scene camera (gen_1_5's)
FRIDGE_FACE = Face(3.2, 0.3, math.pi, 0.75, 0.7, "fridge")
FRIDGE_HANDLE = (3.19, 0.60)
K_SCENE = np.array([[293.0, 0.0, 320.0], [0.0, 293.0, 200.0], [0.0, 0.0, 1.0]])


def _scene_cam():
    T = np.eye(4)
    T[:3, 3] = (0.0775 + 0.1976, 0.344 - 0.6402, 0.502 + 0.3757)
    c, s = math.cos(math.radians(19.0)), math.sin(math.radians(19.0))
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    return optical(T)


def box_spot(data, tasks=None):
    region = PlacementRegion(data, tasks)
    return RegionSpot(region, anchor_for(FRIDGE_FACE, FRIDGE_HANDLE), aim="box")


def test_gen15_footprint_is_round_the_drive_axle():
    fp = GEN15.footprint
    assert fp == GEN15_FOOTPRINT
    assert abs(fp.centre[0]) < 0.05 and fp.front - fp.back == pytest.approx(1.20)
    # the footrests stop short of the handle at the fridge's most robust cell (0.84 ahead)
    assert fp.front < GEN15.mount.x + 0.84 - 0.2


def test_grown_box_geometry():
    fp = Footprint(-0.6, 0.6, -0.34, 0.34)
    assert grown_box(fp, Slack()) == fp  # no slack: the chair's own outline
    b = grown_box(fp, Slack((-0.05, 0.08), (-0.17, 0.12), (0.0, 0.0)))
    assert (b.back, b.front, b.right, b.left) == pytest.approx((-0.65, 0.68, -0.51, 0.46))
    # turning alone: the corners swept round the centre (half sizes 0.6 x 0.34)
    t = math.radians(5.0)
    b = grown_box(fp, Slack((0.0, 0.0), (0.0, 0.0), (-5.0, 5.0)))
    assert b.front == pytest.approx(0.6 * math.cos(t) + 0.34 * math.sin(t))
    assert b.left == pytest.approx(0.34 * math.cos(t) + 0.6 * math.sin(t))
    assert b.back == pytest.approx(-b.front) and b.right == pytest.approx(-b.left)
    # the larger of the two per side
    b = grown_box(fp, Slack((-0.10, 0.0), (0.0, 0.0), (-5.0, 5.0)))
    assert b.back == pytest.approx(-0.70) and b.front > 0.6


def test_box_signs_follow_the_chairs_frame(fridge):
    """The data's slack sideways is (right, left) in the chair's frame: the fridge's is 17.7 cm
    right and 12 cm left; a chair moved right sees the handle further left (y up)."""
    spot = box_spot(fridge)
    box = spot.box(FRIDGE_FACE)
    fp, b = spot.footprint, box.footprint
    s = spot.box_slack
    assert b.right == pytest.approx(fp.right + s.left[0]) and s.left[0] < -0.15
    assert b.left == pytest.approx(fp.left + s.left[1]) and 0.10 < s.left[1] < 0.15
    assert b.back == pytest.approx(fp.back + s.ahead[0]) and b.front > fp.front
    robust = np.array(spot.region.robust)
    cases = {
        "right 15 cm": (Pose2D(0.0, -0.15, 0.0), True),
        "left 15 cm": (Pose2D(0.0, 0.15, 0.0), False),
        "back 5 cm": (Pose2D(-0.05, 0.0, 0.0), True),
        "forward 5 cm": (Pose2D(0.05, 0.0, 0.0), True),
        "back 10 cm": (Pose2D(-0.10, 0.0, 0.0), False),
    }
    for name, (rel, inside) in cases.items():
        pose = box.goal * rel
        spot.reset()
        fix = spot.fix(pose, FRIDGE_FACE)
        assert fix.inside == inside, name
        assert box.contains(pose, fp) == inside, name
    q = spot.placement(box.goal * Pose2D(0.0, -0.15, 0.0), FRIDGE_FACE)
    assert q[1] == pytest.approx(robust[1] + 0.15)  # moved right: the handle 15 cm further left
    q = spot.placement(box.goal * Pose2D(-0.05, 0.0, 0.0), FRIDGE_FACE)
    assert q[0] == pytest.approx(robust[0] + 0.05)  # backed up: the handle 5 cm further ahead


def test_fridge_box_roomier_than_the_microwaves(fridge, microwave):
    f = box_spot(fridge).box_footprint
    m = box_spot(microwave, FOUR).box_footprint
    for side in ("back", "right"):
        assert getattr(f, side) < getattr(m, side) - 0.02, side
    for side in ("front", "left"):
        assert getattr(f, side) > getattr(m, side) + 0.02, side
    assert not is_tight(box_spot(fridge)) and is_tight(box_spot(microwave, FOUR))


def test_card_and_floor_draw_the_same_box(fridge):
    spot = box_spot(fridge)
    m = ParkModel(None, FRIDGE_FACE, spot.footprint, region=spot)
    pose = Pose2D(1.0, 0.1, 0.2)
    p = m.update(pose, 0.0)
    box_W = spot.box(FRIDGE_FACE)
    # the chair-frame box in Parking is the W box seen from the chair
    assert np.allclose(p.box.corners(), pose.inverse().points(box_W.corners()))
    assert np.allclose(pose.points(p.box.corners()), box_W.corners())
    # the map draws Parking's box; the floor draws the W box through the camera
    maps = [lay for lay in p.layers() if isinstance(lay, MiniMap)]
    assert maps and maps[0].box == p.box
    T = camera_from_world(pose, _scene_cam())
    zone = box_zone(box_W, T, K_SCENE)
    want = project_floor(box_W.corners(), T, K_SCENE)
    assert zone.label == "park inside" and len(zone.outline) >= 3
    assert np.allclose(np.array(zone.outline), want, atol=0.01)
    # the box is fixed in W while the target follows the chair once inside
    p2 = m.update(box_W.goal * Pose2D(0.0, -0.09, 0.0), 0.25)
    assert np.allclose(
        (box_W.goal * Pose2D(0.0, -0.09, 0.0)).points(p2.box.corners()), box_W.corners()
    )


def test_box_steers_to_the_robust_cell(fridge):
    spot = box_spot(fridge)
    fix = spot.fix(Pose2D(0.0, 1.0, 0.3), FRIDGE_FACE)
    assert not fix.inside and fix.target == pytest.approx(spot.region.robust)


@pytest.mark.parametrize("tasks,parked", [(None, True), (FOUR, False)])
def test_nine_cm_and_four_degrees_off(fridge, microwave, tasks, parked):
    """9 cm right, turned 4 deg left: parked at the fridge, told to correct at the microwave."""
    data = fridge if tasks is None else microwave
    spot = box_spot(data, tasks)
    m = ParkModel(None, FRIDGE_FACE, spot.footprint, region=spot)
    pose = spot.box(FRIDGE_FACE).goal * Pose2D(0.0, -0.09, math.radians(4.0))
    p = settle(m, pose, 12)
    assert (p.state == PARKED) == parked
    assert p.hints == () if parked else p.hints


def test_box_still_needs_the_region(fridge):
    """3 cm back as well (inside the box): the turn swings the handle out of the zone."""
    spot = box_spot(fridge)
    box = spot.box(FRIDGE_FACE)
    pose = box.goal * Pose2D(-0.03, -0.09, math.radians(4.0))
    assert box.contains(pose, spot.footprint) and not spot.fix(pose, FRIDGE_FACE).inside


def test_park_box_contains():
    box = ParkBox(Pose2D(1.0, 2.0, math.pi / 2), Footprint(-0.7, 0.7, -0.45, 0.45))
    fp = Footprint(-0.6, 0.6, -0.34, 0.34)
    assert box.contains(box.goal, fp)
    assert box.contains(box.goal * Pose2D(0.09, 0.0, 0.0), fp)
    assert not box.contains(box.goal * Pose2D(0.11, 0.0, 0.0), fp)
    assert not box.contains(box.goal * Pose2D(0.0, 0.0, math.radians(20)), fp)


def test_hand_off_and_sentences(microwave):
    spot = box_spot(microwave, FOUR)
    m = ParkModel(None, FRIDGE_FACE, spot.footprint, region=spot)
    goal = spot.box(FRIDGE_FACE).goal
    far = m.update(goal * Pose2D(-1.5, 0.0, 0.0), 0.0)
    assert not hand_off_now(far)
    assert box_sentence(far, "microwave", "Open the door")[0].startswith("Drive the chair into")
    m.reset()
    near = m.update(goal * Pose2D(-0.2, 0.0, 0.0), 1.0)
    assert hand_off_now(near)


@pytest.mark.parametrize("height", [480, 720])
@pytest.mark.parametrize("rel", [Pose2D(-1.6, 0.2, 0.1), Pose2D(0.0, -0.09, 0.07), None])
def test_floorbox_overlay_pickles_and_renders(fridge, height, rel):
    spot = box_spot(fridge)
    m = ParkModel(None, FRIDGE_FACE, spot.footprint, region=spot)
    box_W = spot.box(FRIDGE_FACE)
    if rel is None:
        ov = floorbox_overlay(None, message="No spot to close the door", appliance="fridge")
    else:
        pose = box_W.goal * rel
        p = settle(m, pose, 12)
        zone = box_zone(box_W, camera_from_world(pose, _scene_cam()), K_SCENE)
        ov = floorbox_overlay(p, zone, appliance="fridge")
        if rel.x == 0.0:
            assert p.state == PARKED and ov.hints == ()
        else:
            assert ov.hints and any(isinstance(lay, MiniMap) for lay in ov.layers)
    back = pickle.loads(pickle.dumps(ov))
    img = np.full((400, 640, 3), 128, np.uint8)
    a = render(img, ov, bgr=False, aspect=1.0, height=height)
    b = render(img, back, bgr=False, aspect=1.0, height=height)
    assert a.shape == (height, height, 3) and np.array_equal(a, b)


# ================================================================ the layers


def view_for(data, tasks, q, design):
    region = PlacementRegion(data, tasks)
    cam = Camera(
        np.array([[398.0, 0, 320], [0, 398.0, 200], [0, 0, 1]]),
        look_at((0.1, -0.15, 0.62), (0.85, -0.05, 0.3)),
        (640, 400),
    )
    lu = LineUp(MICROWAVE, cam, region.chair, crop_on=region.robust)
    if region.empty:
        return lu.empty_view(region.explain(), q)
    m, pose = model(data, tasks, q)
    return lu.view(settle(m, pose))


@pytest.mark.parametrize("design", DESIGNS)
@pytest.mark.parametrize(
    "tasks,q",
    [(FOUR, (0.95, -0.20, 8.0)), (FOUR, (0.80, -0.22, 3.0)), (FIVE, (0.9, -0.2, 0.0))],
)
@pytest.mark.parametrize("height", [480, 720])
def test_layers_pickle_and_render(microwave, design, tasks, q, height):
    view = view_for(microwave, tasks, q, design)
    ov = lineup_overlay(view, design, title="Line up with the microwave")
    back = pickle.loads(pickle.dumps(ov))
    img = np.full((400, 640, 3), 128, np.uint8)
    a = render(img, ov, bgr=False, aspect=1.0, height=height)
    b = render(img, back, bgr=False, aspect=1.0, height=height)
    assert a.shape == (height, height, 3) and np.array_equal(a, b)
    if tasks == FIVE:
        assert ov.message == "No spot to close the door"
        assert not any(getattr(layer, "dashed", False) for layer in ov.layers)  # no target
    elif view.parking.state == PARKED:
        assert ov.hints == () and any(type(lay).__name__ == "PressBand" for lay in ov.layers)
    else:
        assert ov.hints


def test_hint_words():
    from ramms_ui_tools.parking import Offset, Step

    assert hint(Step(FORWARD, 0.10)) == "^ 10 cm forward"
    assert hint(Step(BACK, 0.05), Offset(0.02, 0, 0)) == "v a little back"
    assert hint(Step(TURN_LEFT, math.radians(5))) == "< turn a little left"


def test_unknown_design():
    with pytest.raises(ValueError):
        lineup_overlay(
            view_for(PlacementData.load(DATA / "microwave.json"), FOUR, (0.8, -0.22, 3.0), "zone"),
            "arrow",
        )


# ================================================================ example 13


def test_example_13_preview_renders(tmp_path):
    script = ROOT / "examples" / "13_placement_zone" / "preview.py"
    out = subprocess.run(
        [sys.executable, str(script), "--out", str(tmp_path)],
        check=True,
        timeout=300,
        capture_output=True,
        text=True,
    )
    assert "368 cells; robust [ 0.84 -0.25  0.  ]" in out.stdout
    assert "excluded by ('mw_close',)" in out.stdout
    assert "floor box 1.318 x 0.978 m" in out.stdout
    names = (
        "floorbox_fridge.gif",
        "floorbox_microwave.gif",
        "states_floorbox.png",
        "floorbox.png",
        "wrist_fridge.gif",
        "wrist_microwave.gif",
        "states_zone.png",
        "states_gauges.png",
        "zone.png",
        "gauges.png",
    )
    for name in names:
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 300_000, (name, size)
    assert "13_placement_zone" in str(script)


def test_example_13_abra_frames(tmp_path):
    script = ROOT / "examples" / "13_placement_zone" / "abra_frames.py"
    subprocess.run(
        [
            sys.executable,
            str(script),
            str(tmp_path),
            "--design",
            "gauges",
            "--appliance",
            "microwave",
        ],
        check=True,
        timeout=300,
    )
    d = tmp_path / "gauges_microwave"
    pngs = sorted(d.glob("*.png"))
    assert len(pngs) > 20 and pngs[0].name == "0000.png"
    import cv2

    assert cv2.imread(str(pngs[0])).shape == (720, 720, 3)
    panels = [json.loads(p.with_suffix(".panel.json").read_text()) for p in pngs]
    assert all(set(p) == {"message", "buttons"} for p in panels)
    assert panels[0]["buttons"] == ["Line up for the rest", "Stop"]
    assert panels[-1]["buttons"] == ["Open the door", "Stop"]


def test_example_13_floorbox_runs():
    """The fridge parks in its box on the scene camera; the microwave (tight) stops within
    HANDOFF_M, the arm moves, and the wrist camera's ghost finishes the line-up."""
    sys.path.insert(0, str(EX))
    try:
        import kitchen
    finally:
        sys.path.remove(str(EX))
    fr = kitchen.run(kitchen.PLACES["fridge"])
    assert fr[-1].state == PARKED and all(s.wrist is None for s in fr)
    assert "Drive the chair into the yellow box" in " ".join(s.panel[0] for s in fr)
    mw = kitchen.run(kitchen.PLACES["microwave"])
    order = []
    for s in mw:
        kind = (
            s.state if s.state in ("no_zone", "handoff", "arm") else ("wrist" if s.wrist else "box")
        )
        if not order or order[-1] != kind:
            order.append(kind)
    assert order == ["no_zone", "box", "handoff", "arm", "wrist"]
    assert mw[-1].state == PARKED and mw[-1].wrist is not None
