"""place: a tap to a point on the table (the ray through K and the camera's pose meets the table
plane; or aligned depth), the checks with their words, the stick's spots and nudges, the picker's
state, and the layers (pickle, render at 480 and 720, the same in a worker process)."""

import math
import pickle
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from ramms_ui_tools import Overlay, compute_layout, make_renderer, render
from ramms_ui_tools.boxes import Box3D, project_box3d
from ramms_ui_tools.gestures import DOWN, LEFT, RIGHT, UP
from ramms_ui_tools.guides import Phase
from ramms_ui_tools.place import (
    EDGE,
    MOVE_TEXT,
    NEAR_OBJECT,
    OFF_TABLE,
    ON_OBJECT,
    PLACED,
    PLACING,
    REFUSED,
    TOO_FAR,
    TOO_NEAR,
    Camera,
    Footprint,
    FreeArea,
    Ghost,
    Obstacle,
    PlaceMap,
    PlacePicker,
    Plane,
    SpotDots,
    look_at,
    ray_plane,
    reason_words,
)
from ramms_ui_tools.style import ACCENT_YELLOW, ITEM_BLUE

ROOT = Path(__file__).resolve().parents[1]
W, H, F = 640, 400, 420.0
TABLE_Z = -0.05
TABLE = ((0.40, -0.70), (1.30, -0.70), (1.30, 0.55), (0.40, 0.55))
ITEM = Footprint("food container", radius=0.087)
PLATE = Obstacle.circle("plate", (0.78, 0.22), 0.12, 0.02)
CUP = Obstacle.circle("cup", (0.66, -0.30), 0.045, 0.11)
R_KEEP = 0.087 + 0.03  # footprint + clearance


def cam(eye=(0.15, -0.55, 0.50), target=(0.85, -0.05, -0.05)) -> Camera:
    K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.0]])
    return Camera(K, look_at(eye, target), (W, H))


@pytest.fixture
def pmap():
    return PlaceMap.from_polygon(
        Plane(0.0, 0.0, TABLE_Z), ITEM, TABLE, obstacles=(PLATE, CUP), reach=(0.5, 1.05)
    )


def px(camera, xyz):
    (uv,), _ = camera.project(np.array([xyz], float))
    return float(uv[0]), float(uv[1])


def plane_depth(camera, plane):
    """The camera depth (m) of the plane at every pixel: aligned depth of a bare table."""
    v, u = np.mgrid[0:H, 0:W].astype(float)
    d = np.zeros((H, W), np.float32)
    K = camera.K
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1)
    dirs = np.einsum("hwk,jk->hwj", rays, camera.T_S_cam[:3, :3])
    o = camera.eye
    denom = dirs[..., 2] - plane.a * dirs[..., 0] - plane.b * dirs[..., 1]
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (plane.a * o[0] + plane.b * o[1] + plane.c - o[2]) / denom
    d[:] = np.where(s > 0, s, 0.0)
    return d


# ------------------------------------------------------------------ geometry


@pytest.mark.parametrize("plane", [Plane(0, 0, -0.05), Plane(0.03, -0.02, 0.1)])
def test_a_tap_lands_on_the_table_point_it_shows(plane):
    c = cam()
    rng = np.random.default_rng(1)
    for x, y in rng.uniform((0.5, -0.4), (1.2, 0.4), (20, 2)):
        p = np.array([x, y, float(plane.z(x, y))])
        uv = px(c, p)
        got = c.on_plane(uv, plane)
        np.testing.assert_allclose(got, p, atol=1e-9)


def test_ray_plane_misses_behind_and_parallel():
    plane = Plane(0, 0, 0.0)
    assert ray_plane((0, 0, 1), (1, 0, 0), plane) is None  # parallel
    assert ray_plane((0, 0, 1), (0, 0, 1), plane) is None  # the plane is behind
    p, s = ray_plane((0, 0, 1), (0, 0, -2), plane)
    np.testing.assert_allclose(p, (0, 0, 0))
    assert s == pytest.approx(0.5)
    c = cam()
    assert c.on_plane((W / 2, 0.0), Plane(0, 0, 5.0)) is None  # a table above the camera


def test_projection_agrees_with_boxes_project_box3d():
    c = cam()
    T_cam_S = np.linalg.inv(c.T_S_cam)
    centre = (0.9, 0.1, TABLE_Z)
    box = project_box3d(centre, (0.0, 0.0, 0.0), None, T_cam_S, c.K)
    u, v = px(c, centre)
    assert box[0] == pytest.approx(u) and box[1] == pytest.approx(v)


def test_aligned_depth_gives_the_same_point():
    c, plane = cam(), Plane(0, 0, TABLE_Z)
    d = plane_depth(c, plane)
    uv = px(c, (0.9, 0.1, TABLE_Z))
    np.testing.assert_allclose(c.depth_point(uv, d), c.on_plane(uv, plane), atol=2e-3)
    mm = np.round(d * 1000).astype(np.uint16)  # 16UC1 in mm, a smaller depth image
    half = mm[::2, ::2]
    np.testing.assert_allclose(c.depth_point(uv, half), c.on_plane(uv, plane), atol=1e-2)
    d[:] = 0.0
    assert c.depth_point(uv, d) is None


def test_plane_fit_and_height():
    pts = [(x, y, 0.1 * x - 0.2 * y + 0.3) for x in (0, 1, 2) for y in (0, 1)]
    p = Plane.fit(pts)
    assert (p.a, p.b, p.c) == pytest.approx((0.1, -0.2, 0.3))
    assert float(p.height((1.0, 1.0, 1.0))) == pytest.approx(1.0 - 0.2)
    with pytest.raises(ValueError):
        Plane.fit(pts[:2])


def test_table_axes_follow_the_screen():
    c, plane = cam(), Plane(0, 0, TABLE_Z)
    xy = (0.85, 0.0)
    right, away = c.table_axes(plane, xy)
    u0, v0 = px(c, (*xy, TABLE_Z))
    u1, v1 = px(c, (xy[0] + 0.03 * right[0], xy[1] + 0.03 * right[1], TABLE_Z))
    assert u1 > u0 + 5 and abs(v1 - v0) < 0.5  # right on the screen, level
    u2, v2 = px(c, (xy[0] + 0.03 * away[0], xy[1] + 0.03 * away[1], TABLE_Z))
    assert v2 < v0 - 3 and abs(u2 - u0) < 0.5  # up the screen
    assert abs(float(np.dot(right, right))) == pytest.approx(1.0)


def test_footprints():
    with pytest.raises(ValueError):
        Footprint("x")
    with pytest.raises(ValueError):
        Footprint("x", radius=0.1, size=(0.1, 0.2))
    rect = Footprint("tray", size=(0.3, 0.4), yaw=0.3)
    assert rect.bound_r == pytest.approx(0.25)
    o = rect.outline_xy((1.0, 2.0))
    assert np.hypot(o[:, 0] - 1.0, o[:, 1] - 2.0).max() == pytest.approx(0.25, abs=1e-9)
    o = ITEM.outline((0.5, 0.5), Plane(0, 0, 1.0))
    assert np.hypot(o[:, 0] - 0.5, o[:, 1] - 0.5) == pytest.approx(0.087)
    assert (o[:, 2] > 1.0).all()


def test_obstacle_from_box3d():
    plane = Plane(0, 0, TABLE_Z)
    box = Box3D("k1", (1.0, 0.0, TABLE_Z + 0.15), (0.1, 0.2, 0.3), label="cereal box")
    ob = Obstacle.from_box3d(box, plane)
    assert ob.label == "cereal box" and ob.height == pytest.approx(0.3)
    xy = np.array(ob.outline)
    assert xy[:, 0].min() == pytest.approx(0.95) and xy[:, 1].max() == pytest.approx(0.1)


# ------------------------------------------------------------------ the map and its words


def test_each_reason_has_its_own_words(pmap):
    plate = (0.78, 0.22)

    def at(x, y):
        return pmap.check((x, y))

    ok = at(0.85, -0.05)
    assert ok.ok and ok.words == "Fits here"
    v = at(*plate)
    assert (v.code, v.obstacle, v.words) == (ON_OBJECT, "plate", "On the plate")
    v = at(plate[0] - 0.12 - R_KEEP + 0.02, plate[1])  # the footprint 2 cm into the clearance
    assert (v.code, v.words) == (NEAR_OBJECT, "Too close to the plate")
    assert at(plate[0] - 0.12 - R_KEEP - 0.02, plate[1]).ok  # 2 cm clear of it
    assert at(1.2, 0.0).code == TOO_FAR and at(1.2, 0.0).words == "Out of reach"
    assert at(0.45, 0.0).code == TOO_NEAR and at(0.45, 0.0).words == "Too close to the chair"
    v = at(0.9, 0.55 - 0.087)  # the footprint reaches the table's far side
    assert (v.code, v.words) == (EDGE, "Too near the edge")
    assert at(0.9, 0.75).code == OFF_TABLE and at(0.9, 0.75).words == "Not on the table"
    assert at(5.0, 5.0).code == OFF_TABLE  # off the grid


def test_words_are_short_and_never_empty():
    for code in (OFF_TABLE, TOO_FAR, TOO_NEAR, ON_OBJECT, NEAR_OBJECT, EDGE, REFUSED):
        w = reason_words(code, "plate")
        assert w and len(w.split()) <= 5 and not w.endswith(".")
    assert reason_words(NEAR_OBJECT) == "Too close to something"


def test_a_tap_just_outside_snaps_in(pmap):
    edge = 0.78 - 0.12 - R_KEEP
    v = pmap.check((edge + 0.015, 0.22), snap=0.03)
    assert v.ok and v.snapped and math.hypot(v.x - edge - 0.015, v.y - 0.22) <= 0.03
    assert not pmap.check((edge + 0.06, 0.22), snap=0.03).ok


def test_a_tap_on_the_cup_is_on_the_cup_not_the_table_behind_it(pmap):
    c = cam()
    side = (0.66 - 0.045 * 0.7, -0.30 - 0.045 * 0.7, TABLE_Z + 0.09)  # on the cup's near side
    uv = px(c, side)
    behind = c.on_plane(uv, pmap.plane)
    assert math.hypot(behind[0] - 0.66, behind[1] + 0.30) > 0.05  # the ray meets the table past it
    v = pmap.tap(c, uv)
    assert (v.code, v.obstacle, v.words) == (ON_OBJECT, "cup", "On the cup")
    bare = PlaceMap.from_polygon(pmap.plane, ITEM, TABLE, reach=(0.5, 1.05))
    assert bare.tap(c, uv).code != ON_OBJECT  # without the cup's height it is the table


def test_a_tap_with_depth_sees_what_it_is_on(pmap):
    c = cam()
    d = plane_depth(c, pmap.plane)
    top = (0.66, -0.30, TABLE_Z + 0.11)
    u, v = px(c, top)
    d[int(v) - 3 : int(v) + 4, int(u) - 3 : int(u) + 4] = c.project(np.array([top]))[1][0]
    got = pmap.tap(c, (u, v), depth=d)
    assert (got.code, got.obstacle) == (ON_OBJECT, "cup")
    free = px(c, (0.85, -0.05, TABLE_Z))
    assert pmap.tap(c, free, depth=d).ok


def test_a_tap_above_the_horizon_is_off_the_table(pmap):
    v = pmap.tap(cam(), (W / 2, 1.0))
    assert not v.ok and v.code == OFF_TABLE


def test_from_grid_matches_from_polygon_and_names_blocked_cells(pmap):
    g = PlaceMap.from_grid(pmap.plane, ITEM, pmap.lo, pmap.cell, pmap.table, reach=(0.5, 1.05))
    bare = PlaceMap.from_polygon(pmap.plane, ITEM, TABLE, reach=(0.5, 1.05))
    np.testing.assert_array_equal(g.free, bare.free)
    blocked = np.zeros(pmap.shape, bool)
    i, j = pmap.index((0.9, 0.0))
    blocked[i - 2 : i + 3, j - 2 : j + 3] = True  # place_container's view.obstacles: depth
    g = PlaceMap.from_grid(pmap.plane, ITEM, pmap.lo, pmap.cell, pmap.table, blocked=blocked)
    assert g.check((0.9, 0.08)).words == "Too close to something"


def test_hidden_free_cells_are_not_shown():
    plane = Plane(0, 0, TABLE_Z)
    wall = Obstacle("cereal box", ((0.9, -0.6), (0.98, -0.6), (0.98, 0.5), (0.9, 0.5)), 0.4)
    m = PlaceMap.from_polygon(plane, ITEM, TABLE, obstacles=(wall,), reach=(0.3, 2.0))
    c = cam(eye=(0.3, 0.0, 0.1), target=(1.2, 0.0, TABLE_Z))  # low, the box in front
    seen = m.visible(c)
    assert m.free[m.index((1.15, 0.0))] and not seen[m.index((1.15, 0.0))]  # behind the box
    assert seen[m.index((0.7, 0.0))]


def test_candidates_are_free_spread_and_left_to_right(pmap):
    c = cam()
    spots = pmap.candidates(c, n=6, gap=0.12)
    assert 2 <= len(spots) <= 6
    assert all(pmap.check(s).ok for s in spots)
    for a in range(len(spots)):
        for b in range(a + 1, len(spots)):
            assert math.dist(spots[a], spots[b]) >= 0.12 - 1e-9
    us = [px(c, (*s, TABLE_Z))[0] for s in spots]
    assert us == sorted(us)


# ------------------------------------------------------------------ the picker


def test_the_picker_starts_on_the_roomiest_spot(pmap):
    pk = PlacePicker(pmap, cam())
    assert pk.choice is not None and pk.mode == "spots"
    assert pk.message() == f"Spot {pk.k + 1} of {len(pk.spots)}"
    assert "Place here" in pk.sentence()


def test_the_stick_steps_through_the_spots_and_the_ends_exit(pmap):
    pk = PlacePicker(pmap, cam())
    pk.k = 0
    pk.step(LEFT)
    assert pk.k == 0 and LEFT not in pk.steps() and RIGHT in pk.steps()
    for _ in range(len(pk.spots) + 2):
        pk.step(RIGHT)
    assert pk.k == len(pk.spots) - 1 and RIGHT not in pk.steps()
    assert pk.verdict.ok and pk.verdict.xy == pk.spots[-1]
    for k in (0, len(pk.spots) - 1):  # R4: the guide's phase always has a stick exit
        pk.k = k
        assert Phase.press("Place here", pk.steps()).exits


def test_a_tap_then_nudges_move_the_spot_on_the_screen(pmap):
    c = cam()
    pk = PlacePicker(pmap, c)
    v = pk.tap(px(c, (0.60, 0.05, TABLE_Z)), now=1.0)
    assert v.ok and pk.mode == "tap" and pk.steps() == {LEFT: "move", RIGHT: "move"}
    assert Phase.press("Place here", pk.steps()).exits == (UP, DOWN)
    u0 = px(c, (v.x, v.y, TABLE_Z))
    v2 = pk.step(RIGHT)
    assert math.hypot(v2.x - v.x, v2.y - v.y) == pytest.approx(0.03, abs=1e-6)
    u1 = px(c, (v2.x, v2.y, TABLE_Z))
    assert u1[0] > u0[0]
    v3 = pk.nudge(UP)
    assert px(c, (v3.x, v3.y, TABLE_Z))[1] < u1[1]
    pk.clear()
    assert pk.mode == "spots" and pk.choice is not None


def test_a_tap_where_it_does_not_fit_says_why(pmap):
    c = cam()
    pk = PlacePicker(pmap, c)
    v = pk.tap(px(c, (0.78, 0.22, TABLE_Z + 0.02)), now=0.0)
    assert not v.ok and v.words == "On the plate" and pk.choice is None
    assert pk.message() == "Tap the shaded area"
    assert pk.sentence().startswith("On the plate.")
    assert pk.nudge(RIGHT).code == ON_OBJECT  # nothing to nudge: tap again
    ghost = next(x for x in pk.layers(0.1) if isinstance(x, Ghost))
    assert ghost.outline is None and ghost.at is not None and ghost.words == "On the plate"


def test_the_band_asks_for_place_here_only_when_it_fits(pmap):
    c = cam()
    pk = PlacePicker(pmap, c)
    ph = pk.phase("Place here")
    assert ph.kind == "press" and ph.button == "Place here" and ph.exits
    pk.tap(px(c, (0.78, 0.22, TABLE_Z + 0.02)), now=0.0)  # on the plate
    ph = pk.phase("Place here")
    assert ph.kind == "select" and ph.text == MOVE_TEXT and ph.exits == (UP, DOWN)


def test_refuse_and_states(pmap):
    c = cam()
    pk = PlacePicker(pmap, c)
    pk.refuse("The arm can't reach it")
    assert pk.choice is None and pk.verdict.code == REFUSED
    assert pk.verdict.words == "The arm can't reach it"
    pk.clear()
    pk.set_state(PLACING)
    kinds = [type(x) for x in pk.layers(0.0)]
    assert FreeArea not in kinds and SpotDots not in kinds and Ghost in kinds
    assert pk.message() == "Placing" and "Stop" in pk.sentence()
    pk.set_state(PLACED)
    assert pk.message() == "On the table"


def test_no_free_space_is_said(pmap):
    full = PlaceMap.from_polygon(pmap.plane, ITEM, TABLE, reach=(0.2, 0.3))  # none in reach
    pk = PlacePicker(full, cam())
    assert not pk.spots and pk.choice is None
    assert pk.message() == "No free space" and "Look again" in pk.sentence()


# ------------------------------------------------------------------ layers


def scene_overlay(pmap, tap=None):
    c = cam()
    pk = PlacePicker(pmap, c)
    if tap is not None:
        pk.tap(px(c, tap), now=0.0)
    return Overlay(title="Choose a spot", message=pk.message(), layers=pk.layers(0.1)), c


@pytest.mark.parametrize("height", [480, 720])
def test_layers_pickle_and_render_the_same(pmap, height):
    img = np.full((H, W, 3), 120, np.uint8)
    for tap in (None, (0.78, 0.1, TABLE_Z)):
        ov, _ = scene_overlay(pmap, tap)
        again = pickle.loads(pickle.dumps(ov))
        a = render(img, ov, bgr=False, aspect=1.0, height=height)
        b = render(img, again, bgr=False, aspect=1.0, height=height)
        np.testing.assert_array_equal(a, b)
        assert (a != render(img, Overlay(), bgr=False, aspect=1.0, height=height)).any()


def test_layers_render_the_same_in_a_worker_process(pmap):
    img = np.full((H, W, 3), 120, np.uint8)
    ov, _ = scene_overlay(pmap, (0.78, 0.1, TABLE_Z))
    with make_renderer(process=True) as r:
        got = r.render(img, ov, bgr=False, aspect=1.0, height=720)
    np.testing.assert_array_equal(got, render(img, ov, bgr=False, aspect=1.0, height=720))


def _near(f, rgb, tol=40):
    return (np.abs(f.astype(int) - np.array(rgb)).sum(axis=2) < tol).sum()


def test_yellow_only_for_a_spot_that_fits(pmap):
    img = np.full((H, W, 3), 120, np.uint8)
    c = cam()
    lay = compute_layout(W, H, aspect=1.0, height=720)
    ok, _ = scene_overlay(pmap)
    f = render(img, ok, bgr=False, aspect=1.0, height=720)
    assert _near(f, ACCENT_YELLOW) > 500
    bad, _ = scene_overlay(pmap, (0.78, 0.1, TABLE_Z))  # too close to the plate
    f = render(img, bad, bgr=False, aspect=1.0, height=720)
    assert _near(f, ACCENT_YELLOW) == 0  # dashed white and words, never yellow
    # the free area is shaded blue where the item fits, not on the plate
    fx, fy = (int(v) for v in lay.to_frame(px(c, (0.85, -0.05, TABLE_Z))))
    px_free = f[fy, fx].astype(int)
    gx, gy = (int(v) for v in lay.to_frame(px(c, (0.78, 0.22, TABLE_Z))))
    blue = np.array(ITEM_BLUE)
    assert np.abs(px_free - blue).sum() < np.abs(f[gy, gx].astype(int) - blue).sum()


def test_a_ghost_off_the_image_draws_nothing():
    img = np.full((H, W, 3), 120, np.uint8)
    far = np.array([[5000, 5000], [5100, 5000], [5100, 5100]], np.float32)
    ov = Overlay(layers=(Ghost(far, False, "cup", "Out of reach"),))
    # the pill is kept on the image; the outline itself is off it
    a = render(img, ov, bgr=False, aspect=1.0, height=720)
    assert a.shape == (720, 720, 3)


# ------------------------------------------------------------------ the preview


def test_example_09_preview_renders(tmp_path):
    script = ROOT / "examples" / "09_table_place" / "preview.py"
    out = subprocess.run(
        [sys.executable, str(script), "--out", str(tmp_path)],
        check=True,
        timeout=180,
        capture_output=True,
        text=True,
    )
    for words in ("On the plate", "Too close to the cup", "Out of reach", "Fits here"):
        assert words in out.stdout
    for name in ("tap.gif", "stick.gif", "states.png", "table_place.png"):
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 300_000, (name, size)
