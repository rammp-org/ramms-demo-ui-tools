"""peer: choosing an item seen through an opening (Choice, edge tabs, cut marks, the words), and
example 06's preview."""

import pickle
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from ramms_ui_tools import Overlay, layout_for, render, style
from ramms_ui_tools.gestures import DOWN, LEFT, RIGHT, UP
from ramms_ui_tools.guides import SHARED, Phase, guide_for
from ramms_ui_tools.peer import (
    LOOK_AGAIN,
    TAP_MIN,
    WARNING,
    Choice,
    CutMarks,
    EdgeTabs,
    Found,
    cut_sides,
    edge_tabs,
    panel_for,
    title_for,
)

ROOT = Path(__file__).resolve().parents[1]
W, H = 640, 480
OPENING = (34.0, 29.0, 606.0, 450.0)  # the cavity as seen
# left to right on the turntable; the mug's right side is cut by the door frame
CONTAINER = Found((47.0, 257.0, 164.0, 350.0), "food container", key="c")
BOWL = Found((261.0, 253.0, 423.0, 358.0), "bowl", key="b")
MUG = Found((522.0, 242.0, 606.0, 349.0), "mug", key="m")
KW = dict(bgr=False, aspect=1.0, height=720)
LKW = dict(aspect=1.0, height=720)  # layout_for's


def choice(items=(MUG, CONTAINER, BOWL)):
    return Choice(items, (W, H), opening=OPENING)


def scene():
    return np.full((H, W, 3), 70, np.uint8)


def overlay_for(ch, crop="target"):
    crop = ch.crop_target() if crop == "target" else crop
    return Overlay(title=title_for(ch), crop=crop, layers=ch.layers(0.0))


def is_yellow(frame):
    return np.all(frame == np.array(style.ROLE_SELECTED, np.uint8), axis=-1)


# ---------------------------------------------------------------- cut sides


def test_cut_sides():
    assert cut_sides(MUG.box, OPENING) == (RIGHT,)
    assert cut_sides(BOWL.box, OPENING) == ()
    assert cut_sides((30, 20, 100, 460), OPENING) == (LEFT, UP, DOWN)
    assert cut_sides(MUG.box, OPENING, sides=(LEFT, UP)) == ()
    assert cut_sides((40, 100, 90, 200), OPENING, margin=4.0) == ()
    assert cut_sides((40, 100, 90, 200), OPENING, margin=6.0) == (LEFT,)


# ---------------------------------------------------------------- the choice


def test_items_go_left_to_right_and_the_first_is_nearest_the_middle():
    ch = choice()
    assert [f.label for f in ch.items] == ["food container", "bowl", "mug"]
    assert ch.selected is BOWL
    assert title_for(ch) == "Bowl · 2 of 3"


def test_flicks_step_and_stop_at_the_ends():
    ch = choice()
    assert ch.steps() == {LEFT: "item", RIGHT: "item"}
    assert ch.step(RIGHT) and ch.selected is MUG
    assert ch.steps() == {LEFT: "item"}
    assert not ch.step(RIGHT) and ch.selected is MUG
    assert not ch.step(UP) and ch.selected is MUG
    assert ch.step(LEFT) and ch.step(LEFT) and ch.selected is CONTAINER
    assert ch.steps() == {RIGHT: "item"}


@pytest.mark.parametrize("k", [0, 1, 2])
def test_every_choice_leaves_an_exit_by_the_stick(k):  # R4: Phase.press refuses one without
    ch = choice()
    ch.select(k)
    phase = Phase.press("Grab", ch.steps())
    assert UP in phase.exits and DOWN in phase.exits


def test_one_item_and_none():
    one = choice((BOWL,))
    assert one.selected is BOWL and one.steps() == {} and title_for(one) == "Bowl"
    assert set(Phase.press("Grab", one.steps()).exits) == {LEFT, RIGHT, UP, DOWN}
    none = choice(())
    assert none.selected is None and none.steps() == {} and not none.step(RIGHT)
    assert title_for(none) == "Nothing inside"
    crop = none.crop_target()  # the opening: here nearly all of the image, so all of it
    assert crop is None or (crop[0] <= OPENING[0] and OPENING[2] <= crop[2])
    with pytest.raises(IndexError):
        none.select(0)


def test_a_tap_picks_the_item_under_it_and_a_miss_keeps_the_choice():
    ch = choice()
    assert ch.tap((100, 300), 0.0).index == 0 and ch.selected is CONTAINER
    assert ch.tap((300, 100), 0.1).index is None and ch.selected is CONTAINER
    assert ch.tap((430, 300), 0.2, radius=10).how == "near" and ch.selected is BOWL


def test_a_tap_from_rammpui_on_the_image_on_a_band_and_on_a_tab():
    ch = choice()
    ch.select(2)  # the mug: the view pans right, the food container goes out of view
    L = layout_for((H, W, 3), overlay_for(ch), **LKW)
    tabs = edge_tabs(L, ch._boxes(), ch.k)
    assert [(t.index, t.side) for t in tabs] == [(0, LEFT)]
    x0, y0, x1, y1 = tabs[0].rect
    # RammpUI reports the tap in its own image size: half of ours here
    got = ch.tap_at(L, ((x0 + x1) / 4, (y0 + y1) / 4), (L.width / 2, L.height / 2), 1.0)
    assert got.how == "tab" and ch.selected is CONTAINER
    assert ch.tap_at(L, (10, 10), None, 1.1).how == "off"  # the title band
    bowl = L.box_to_frame(BOWL.box)
    got = ch.tap_at(L, ((bowl[0] + bowl[2]) / 2, (bowl[1] + bowl[3]) / 2), None, 1.2)
    assert got.how == "inside" and ch.selected is BOWL


def test_the_view_frames_the_selection_and_its_neighbours_and_room_past_a_cut():
    ch = choice()
    crop = ch.crop_target()
    assert crop is None or all(crop[0] <= f.box[0] and f.box[2] <= crop[2] for f in ch.items)
    ch.select(2)
    crop = ch.crop_target()
    assert crop[0] <= BOWL.box[0] and MUG.box[2] < crop[2]  # the door frame past the cut shows
    assert CONTAINER.box[2] < crop[0]  # out of view: it gets a tab
    ch.select(0)
    assert ch.crop_target()[2] < MUG.box[0]


# ---------------------------------------------------------------- tabs and cut marks


@pytest.mark.parametrize("height", [480, 720])
def test_tabs_stay_on_the_image_off_the_boxes_and_are_big_enough_to_tap(height):
    items = [((-300.0, 100.0 + 30 * k, -200.0, 140.0 + 30 * k), f"item {k}") for k in range(3)]
    items += [((700.0, 250.0, 760.0, 300.0), "mug"), ((200.0, 200.0, 400.0, 330.0), "bowl")]
    L = layout_for((H, W, 3), Overlay(), aspect=1.0, height=height)
    tabs = edge_tabs(L, items, selected=0)
    assert sorted(t.index for t in tabs) == [0, 1, 2, 3]  # the bowl is on the image
    sx0, sy0, sx1, sy1 = L.shown
    bowl = L.box_to_frame(items[4][0])
    least = TAP_MIN * L.s - 1
    for t in tabs:
        x0, y0, x1, y1 = t.rect
        assert sx0 <= x0 < x1 <= sx1 and sy0 <= y0 < y1 <= sy1
        assert not (x0 < bowl[2] and bowl[0] < x1 and y0 < bowl[3] and bowl[1] < y1)
        tx0, ty0, tx1, ty1 = t.target
        assert tx1 - tx0 >= least and ty1 - ty0 >= least
        assert t.px >= round(style.TEXT_MIN * L.s)
    left = sorted((t for t in tabs if t.side == LEFT), key=lambda t: t.rect[1])
    assert len(left) == 3 and all(
        a.rect[3] <= b.rect[1] for a, b in zip(left, left[1:], strict=False)
    )
    assert [t.selected for t in tabs if t.index == 0] == [True]
    assert [t.side for t in tabs if t.index == 3] == [RIGHT]
    assert edge_tabs(L, items, selected=0) == tabs  # deterministic: drawn = hit


LAYERS = [  # (layer, the crop it is drawn with)
    (EdgeTabs(((CONTAINER.box, "food container"), (MUG.box, "mug")), 0), (200, 150, 500, 375)),
    (CutMarks(MUG.box, (RIGHT,)), None),
    (CutMarks(BOWL.box, (LEFT, UP, DOWN)), None),
]


@pytest.mark.parametrize("layer,crop", LAYERS, ids=lambda la: type(la).__name__)
@pytest.mark.parametrize("height", [480, 720])
@pytest.mark.parametrize("bgr", [False, True])
def test_layers_pickle_and_render(layer, crop, height, bgr):
    assert pickle.loads(pickle.dumps(layer)) == layer
    img = scene()
    ov = Overlay(title="Mug · 3 of 3", crop=crop, layers=(layer,))
    out = render(img, ov, bgr=bgr, aspect=1.0, height=height)
    plain = render(
        img, Overlay(title="Mug · 3 of 3", crop=crop), bgr=bgr, aspect=1.0, height=height
    )
    assert out.shape == (height, height, 3)
    assert np.array_equal(img, scene())
    assert np.array_equal(out, render(img, ov, bgr=bgr, aspect=1.0, height=height))
    assert not np.array_equal(out, plain)


def test_the_cut_marks_are_past_the_cut_side_only():
    ch = choice()
    ch.select(2)
    ov = overlay_for(ch)
    L = layout_for((H, W, 3), ov, **LKW)
    with_marks = render(scene(), ov, **KW)
    without = render(scene(), Overlay(title=ov.title, crop=ov.crop, layers=ov.layers[:2]), **KW)
    new = is_yellow(with_marks) & ~is_yellow(without)
    ys, xs = np.nonzero(new)
    assert len(xs) > 50
    assert xs.min() >= L.box_to_frame(MUG.box)[2] - 2  # right of the mug's box


def test_yellow_only_for_the_selection():
    none = render(scene(), overlay_for(choice(())), **KW)
    assert not is_yellow(none).any()
    ch = choice()
    ch.select(2)
    out = render(scene(), overlay_for(ch), **KW)
    L = layout_for((H, W, 3), overlay_for(ch), **LKW)
    tab = edge_tabs(L, ch._boxes(), ch.k)[0]
    x0, y0, x1, y1 = tab.rect
    assert not is_yellow(out[y0:y1, x0:x1]).any()  # the food container's tab is blue
    ch.select(0)  # selected but not yet panned to: its tab is yellow
    out = render(scene(), overlay_for(ch, crop=L.region), **KW)
    assert is_yellow(out[y0 - 4 : y1 + 4, x0 : x1 + 30]).sum() > 100


def test_the_guide_keeps_the_dial_off_the_items():
    ch = choice()
    g = guide_for(SHARED, Phase.press("Grab", ch.steps()), (0.0, 0.0), 0.0, engine="Microwave")
    ov = g.apply(overlay_for(ch))
    dial = next(x for x in ov.layers if type(x).__name__ == "StickDial")
    from ramms_ui_tools.canvas import Canvas

    L = layout_for((H, W, 3), ov, **LKW)
    c = Canvas(np.zeros((720, 720, 3), np.uint8), False)
    x0, y0, x1, y1 = dial.rect(c, L)
    for f in ch.items:
        b = L.box_to_frame(f.box)
        assert not (x0 < b[2] and b[0] < x1 and y0 < b[3] and b[1] < y1), f.label


# ---------------------------------------------------------------- the words


def test_the_panel_says_it_may_be_hot_as_a_warning():
    ch = choice()
    say, style_ = panel_for(ch, hot=True)
    assert style_ == WARNING
    assert "may be hot" in say and "Grab" in say and "exit" in say
    say, style_ = panel_for(ch, hot=False)
    assert style_ is None and "hot" not in say


def test_the_panel_says_what_is_partly_hidden_and_how_to_see_it():
    ch = choice()
    ch.select(2)
    say, _ = panel_for(ch, hot=False)
    assert "mug is partly hidden" in say and LOOK_AGAIN in say
    one, _ = panel_for(choice((BOWL,)), hot=False)
    assert one.startswith("One item inside: the bowl.")
    none, style_ = panel_for(choice(()), hot=True)
    assert none == f"Nothing inside the microwave. Press {LOOK_AGAIN}, or Exit." and style_ is None


@pytest.mark.parametrize("hot", [False, True])
@pytest.mark.parametrize("k", [None, 0, 1, 2])
def test_the_panel_follows_the_style_guides_wording(hot, k):
    ch = choice(() if k is None else (MUG, CONTAINER, BOWL))
    if k is not None:
        ch.select(k)
    say, _ = panel_for(ch, hot)
    assert say.endswith(".") and "!" not in say and "please" not in say.lower()
    for word in ("detection", "mask", "bbox", "pose", "planner"):
        assert word not in say.lower()


# ---------------------------------------------------------------- example 06


def test_example_06_preview_renders(tmp_path):
    script = ROOT / "examples" / "06_microwave_peer" / "preview.py"
    out = subprocess.run(
        [sys.executable, str(script), "--out", str(tmp_path)],
        check=True,
        timeout=180,
        capture_output=True,
        text=True,
    )
    assert "tap food container (tab)" in out.stdout and "exit left" in out.stdout
    names = ("session.gif", "take_out.gif", "exit.gif", "states.png", "lift.png")
    for name in (*names, "microwave_peer.png"):
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 300_000, (name, size)
