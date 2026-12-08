"""guides: Phase rules (R4), the state model's mapping, GuideModel's events, the layers (pickle,
render at 480 and 720, the direction-aware countdown)."""

import pickle
from dataclasses import replace

import numpy as np
import pytest

from ramms_ui_tools import Box, Canvas, Overlay, layout_for, render, style
from ramms_ui_tools.boxes import Boxes, draw_items
from ramms_ui_tools.gestures import DIRECTIONS, DOWN, LEFT, RIGHT, UP, Event
from ramms_ui_tools.guides import (
    ARM,
    BLOCKED,
    CHAIR,
    DRIVE,
    ENABLED,
    ESTOP,
    HOLD_STILL,
    IDLE,
    LET_GO,
    NO_BASE,
    NOBODY,
    PRESS,
    SELECT,
    SHARED,
    FillBand,
    GuideModel,
    MessagePill,
    OwnerChip,
    Phase,
    StickDial,
    base_state,
    guide_for,
    owner_of,
)
from ramms_ui_tools.preview import stand_in

SEL = Phase.select({LEFT: "item", RIGHT: "item"})
PUSH = {LEFT: (-0.9, 0.0), RIGHT: (0.9, 0.0), UP: (0.0, 0.9), DOWN: (0.0, -0.9)}
C = (0.0, 0.0)
SQ = {"aspect": 1.0, "height": 720}


def count(img, rgb, tol=2):
    return int(np.sum(np.all(np.abs(img.astype(int) - np.array(rgb)) <= tol, axis=-1)))


# ---------------------------------------------------------------- Phase


def test_select_exits_default_to_every_direction_that_does_not_step():
    assert SEL.exits == (UP, DOWN)
    assert dict(SEL.steps) == {LEFT: "item", RIGHT: "item"}


@pytest.mark.parametrize(
    "make",
    [
        lambda: Phase.select({d: "x" for d in DIRECTIONS}),  # every way steps: no exit (R4)
        lambda: Phase.select({LEFT: "item"}, exits=()),
        lambda: Phase.press("Grab", exits=()),
        lambda: Phase.press(""),
        lambda: Phase.select({LEFT: "item"}, exits=(LEFT,)),  # both steps and exits
        lambda: Phase.select({"sideways": "item"}),
        lambda: Phase("dance"),
        lambda: Phase(LET_GO, exits=(LEFT,)),
    ],
)
def test_bad_phases_raise(make):
    with pytest.raises(ValueError):
        make()


def test_press_may_keep_stepping():
    p = Phase.press("Grab", {LEFT: "item"})
    assert p.step_label(LEFT) == "item" and p.exits == (RIGHT, UP, DOWN)
    assert Phase.press("Grab").exits == DIRECTIONS


def test_hold_still_may_drop_its_exits_on_the_way_out():
    assert Phase.hold_still().exits == DIRECTIONS
    assert Phase.hold_still("Going home", exits=()).exits == ()


# ---------------------------------------------------------------- who has the stick


@pytest.mark.parametrize(
    "n,name",
    [(0, "initializing"), (1, IDLE), (2, ENABLED), (5, SHARED), (6, ESTOP), (99, "unknown")],
)
def test_base_state_names(n, name):
    assert base_state(n) == name


@pytest.mark.parametrize(
    "base,owner,detail,alert",
    [
        (SHARED, ARM, "Fridge view", False),
        (NO_BASE, ARM, "Fridge view", False),
        (ENABLED, CHAIR, "", False),
        (IDLE, NOBODY, "base idle", False),
        (ESTOP, NOBODY, "e-stop", True),
        ("error", NOBODY, "base error", True),
        (None, NOBODY, "no base status", False),
        ("unknown", NOBODY, "no base status", False),
    ],
)
def test_owner_follows_the_base(base, owner, detail, alert):
    assert owner_of(base, "Fridge view") == (owner, detail, alert)
    g = guide_for(base, SEL, C, 0.0, engine="Fridge view")
    assert (g.owner, g.detail, g.alert) == (owner, detail, alert)


# ---------------------------------------------------------------- the mapping


@pytest.mark.parametrize(
    "phase,kind", [(SEL, SELECT), (Phase.hold_still(), HOLD_STILL), (Phase.press("Grab"), PRESS)]
)
def test_a_phase_that_takes_the_stick_shows_while_the_base_is_shared(phase, kind):
    g = guide_for(SHARED, phase, PUSH[RIGHT], 0.0)
    assert (g.kind, g.listening, g.active) == (kind, True, RIGHT)
    assert {d for d, _, _ in g.meanings} == set(DIRECTIONS)


@pytest.mark.parametrize(
    "base,text",
    [
        (ENABLED, "The joystick drives the chair"),
        (IDLE, "Stopped: base idle"),
        (ESTOP, "Stopped: e-stop"),
        (None, "Stopped: no base status"),
    ],
)
def test_the_stick_not_the_engines_is_blocked(base, text):
    g = guide_for(base, SEL, PUSH[LEFT], 0.0, countdown=(LEFT, 0.5))
    assert (g.kind, g.listening, g.text, g.meanings, g.countdown) == (
        BLOCKED,
        False,
        text,
        (),
        None,
    )
    assert not any(isinstance(layer, StickDial) for layer in g.layers())


def test_meanings_step_exit_none():
    phase = Phase.select({LEFT: "item", UP: "row"}, exits=(RIGHT,))
    g = guide_for(SHARED, phase, C, 0.0)
    assert set(g.meanings) == {
        (LEFT, "item", "step"),
        (UP, "row", "step"),
        (RIGHT, "exit", "exit"),
        (DOWN, "", "none"),
    }


@pytest.mark.parametrize("base,kind", [(SHARED, LET_GO), (IDLE, LET_GO), (ENABLED, DRIVE)])
def test_let_go_shows_until_driving_is_back(base, kind):
    g = guide_for(base, Phase.let_go(), C, 0.0, centred=0.4)
    assert g.kind == kind
    assert not g.listening


def test_drive_shows_the_chip_only():
    g = guide_for(ENABLED, Phase.driving(), (0.0, 0.7), 0.0)
    assert g.owner == CHAIR and g.band() is None
    assert [type(x) for x in g.layers()] == [OwnerChip]


def test_bad_sides_raise():
    with pytest.raises(ValueError):
        guide_for(SHARED, SEL, C, 0.0, panel_side="behind")
    with pytest.raises(ValueError):
        GuideModel(dial_corner=UP)


# ---------------------------------------------------------------- GuideModel


def run(model, base, phase, samples, t0=0.0, dt=1 / 30):
    out, guide = [], None
    for i, s in enumerate(samples):
        guide, ev = model.update(base, phase, s, t0 + i * dt)
        if ev is not None:
            out.append(ev)
    return out, guide


def test_model_steps_and_exits():
    m = GuideModel("Fridge view")
    evs, _ = run(m, SHARED, SEL, [C] * 3 + [PUSH[RIGHT]] * 3 + [C] * 3)
    assert evs == [Event("step", RIGHT)]
    evs, g = run(m, SHARED, SEL, [PUSH[UP]] * 30, t0=1.0)  # 1 s held up: counting down
    assert evs == [] and g.countdown[0] == UP and 0.6 < g.countdown[1] < 0.7
    assert isinstance(g.band(), FillBand) and g.band().toward == UP
    evs, _ = run(m, SHARED, SEL, [PUSH[UP]] * 20, t0=2.0)
    assert evs == [Event("exit", UP)]


def test_a_new_phase_disarms_a_held_stick():
    m = GuideModel()
    run(m, SHARED, Phase.hold_still(exits=()), [PUSH[RIGHT]] * 5)  # held through a move
    evs, _ = run(m, SHARED, SEL, [PUSH[RIGHT]] * 10, t0=1.0)  # arrives: must not fire
    assert evs == []
    evs, _ = run(m, SHARED, SEL, [C, PUSH[RIGHT]], t0=2.0)
    assert evs == [Event("step", RIGHT)]


def test_no_events_while_the_stick_is_not_the_engines():
    m = GuideModel()
    evs, g = run(m, ENABLED, SEL, [C, PUSH[RIGHT], C, PUSH[UP]] + [PUSH[UP]] * 60)
    assert evs == [] and g.kind == BLOCKED
    # the base goes SHARED with the stick still held: nothing until it is let go
    evs, _ = run(m, SHARED, SEL, [PUSH[UP]] * 60, t0=3.0)
    assert evs == []


def test_no_base_is_the_engines():
    evs, _ = run(GuideModel(), NO_BASE, SEL, [C, PUSH[LEFT]])
    assert evs == [Event("step", LEFT)]


def test_let_go_fires_centred_once_after_half_a_second():
    m = GuideModel()
    evs, g = run(m, SHARED, Phase.let_go(), [PUSH[LEFT]] * 30)  # still held
    assert evs == [] and g.centred == 0.0
    evs, g = run(m, SHARED, Phase.let_go(), [C] * 10, t0=1.0)  # 0.3 s centred
    assert evs == [] and 0.5 < g.centred < 0.7
    evs, g = run(m, IDLE, Phase.let_go(), [C] * 30, t0=1.333)  # the release to IDLE
    assert evs == [Event("centred")] and g.centred == 1.0 and g.owner == NOBODY


# ---------------------------------------------------------------- layers

ALL_GUIDES = {
    "select": guide_for(SHARED, SEL, PUSH[RIGHT], 0.0, engine="Fridge view"),
    "countdown": guide_for(SHARED, SEL, PUSH[UP], 0.0, countdown=(UP, 0.5)),
    "press": guide_for(SHARED, Phase.press("Grab"), C, 0.3, panel_side=LEFT),
    "hold": guide_for(SHARED, Phase.hold_still(), None, 0.0, dial_corner=LEFT),
    "let_go": guide_for(IDLE, Phase.let_go(), (0.01, 0.0), 0.0, centred=0.5),
    "drive": guide_for(ENABLED, Phase.driving("Driving"), C, 0.0),
    "estop": guide_for(ESTOP, SEL, C, 0.0),
}


@pytest.mark.parametrize("name", sorted(ALL_GUIDES))
@pytest.mark.parametrize("height", [480, 720])
def test_layers_pickle_and_render(name, height):
    img, _ = stand_in(640, 360)
    ov = ALL_GUIDES[name].apply(Overlay(title="A rather long title for the band", message="Hi"))
    back = pickle.loads(pickle.dumps(ov))
    assert back == ov
    a = render(img, ov, bgr=False, aspect=1.0, height=height)
    b = render(img, back, bgr=False, aspect=1.0, height=height)
    assert a.shape == (height, height, 3) and np.array_equal(a, b)


def test_apply_moves_title_and_message_and_drops_band_text():
    ov = Overlay(title="Top shelf", hints=("< > item",), message="Hi", countdown=None)
    out = ALL_GUIDES["press"].apply(ov)
    assert out.title == "" and out.hints == ()
    assert out.layers[0].title == "Top shelf"
    assert ALL_GUIDES["drive"].apply(Overlay(message="Hi", hints=())).message == ""
    pill = Overlay(message="Hi")
    assert any(isinstance(x, MessagePill) for x in ALL_GUIDES["select"].apply(pill).layers)
    plain = guide_for(ENABLED, Phase.driving(), C, 0.0).apply(Overlay(hints=("keep",)))
    assert plain.hints == ("keep",)  # no band layer: the overlay keeps its band


@pytest.mark.parametrize(
    "owner,alert,colour",
    [
        (ARM, False, style.ITEM_BLUE),
        (CHAIR, False, style.LETTERBOX),  # outlined
        (NOBODY, False, style.LETTERBOX),
        (NOBODY, True, style.DANGER),
    ],
)
def test_chip_colour_per_owner(owner, alert, colour):
    img = np.zeros((360, 640, 3), np.uint8)
    out = render(img, Overlay(layers=(OwnerChip(owner, "x", alert),)), bgr=False, **SQ)
    title = out[:78]
    assert count(title, colour) > 2000
    assert count(title, style.ACCENT_YELLOW) == 0  # yellow is the selection's
    assert count(title, style.ERROR) == 0  # white on ERROR is 3.5:1


@pytest.mark.parametrize("name", sorted(ALL_GUIDES))
def test_guide_text_is_never_under_the_minimum(name, monkeypatch):
    import ramms_ui_tools.canvas as canvas_mod

    sizes = []
    real = canvas_mod.text_alpha

    def spy(text, px):
        sizes.append((px, text))
        return real(text, px)

    monkeypatch.setattr(canvas_mod, "text_alpha", spy)
    img, _ = stand_in(640, 360)
    ov = ALL_GUIDES[name].apply(Overlay(title="Top shelf"))
    render(img, ov, bgr=False, **SQ)
    drawn = [(px, t) for px, t in sizes if t]
    assert drawn and min(drawn)[0] >= style.TEXT_MIN, min(drawn)


def test_dial_takes_the_corner_that_hides_fewest_boxes():
    img, boxes = stand_in(640, 360)
    ov = Overlay(title="Top shelf", boxes=())
    g = ALL_GUIDES["select"]

    def card_corner(overlay):
        out = g.apply(overlay)
        dial = next(x for x in out.layers if isinstance(x, StickDial))
        lay = layout_for(img.shape, out, **SQ)
        canvas = Canvas(np.zeros((720, 720, 3), np.uint8), False)
        x, y = dial.place(canvas, lay)
        return ("left" if x < 360 else "right", "top" if y < 360 else "bottom")

    assert card_corner(ov) == ("right", "bottom")  # nothing to avoid: the preferred corner
    right = (Box((440, 200, 630, 350), "jam"),)  # bottom right of the source
    assert card_corner(replace(ov, boxes=right)) == ("left", "bottom")
    both = right + (Box((10, 200, 200, 350), "egg box"),)
    assert card_corner(replace(ov, boxes=both))[1] == "top"
    assert card_corner(replace(ov, boxes=both, message="Hi"))[1] == "bottom"  # the pill's there


@pytest.mark.parametrize("toward", DIRECTIONS)
def test_countdown_fills_toward_the_push(toward):
    img = np.zeros((360, 640, 3), np.uint8)
    band = FillBand("Hold to exit", 0.3, toward)
    out = render(img, Overlay(layers=(band,)), bgr=False, **SQ)
    row = out[720 - 6]  # a band row under the text
    yellow = np.all(np.abs(row.astype(int) - style.ACCENT_YELLOW) <= 2, axis=-1)
    xs = np.flatnonzero(yellow)
    assert 0.27 * 720 < len(xs) < 0.33 * 720
    lo, hi = xs.min(), xs.max()
    if toward == RIGHT:
        assert lo == 0  # from the left edge, growing rightward
    elif toward == LEFT:
        assert hi == 719
    else:
        assert abs((lo + hi) / 2 - 360) < 3  # up / down: outward from the centre


def test_dial_shows_the_stick_and_the_exit_ring():
    img = np.zeros((360, 640, 3), np.uint8)
    meanings = (
        (LEFT, "item", "step"),
        (RIGHT, "exit", "exit"),
        (UP, "", "none"),
        (DOWN, "", "none"),
    )
    still = StickDial(meanings, (0.0, 0.0))
    pushed = StickDial(meanings, (0.9, 0.0), RIGHT, countdown=0.5)
    a = render(img, Overlay(layers=(still,)), bgr=False, **SQ)
    b = render(img, Overlay(layers=(pushed,)), bgr=False, **SQ)
    assert count(b, style.ACCENT_YELLOW) > count(a, style.ACCENT_YELLOW) + 400  # ring + pill
    assert count(a, style.ACCENT_YELLOW) == 0  # nothing held: no yellow
    assert count(b, style.ERROR) == 0
    stepped = render(
        img, Overlay(layers=(StickDial(meanings, (-0.9, 0.0), LEFT),)), bgr=False, **SQ
    )
    assert count(stepped, style.ACCENT_PRESSED) > 200  # the step pushed: RammpUI's pressed blue
    assert count(stepped, style.ACCENT_YELLOW) == 0
    left = render(img, Overlay(layers=(StickDial(meanings, C, corner=LEFT),)), bgr=False, **SQ)
    band = np.all(np.abs(left[300:640].astype(int) - style.BAND) <= 2, axis=-1)
    assert band[:, :360].sum() > 10 * band[:, 360:].sum()  # the card is bottom left


def test_box_labels_keep_clear_of_the_dial():
    img, boxes = stand_in(640, 360)
    bx = tuple(Box(b, label, i == 1) for i, (b, label) in enumerate(boxes))
    out = ALL_GUIDES["select"].apply(Overlay(title="Pick an item", boxes=bx))
    assert out.boxes == ()  # moved into a Boxes layer, drawn the same
    layer = next(x for x in out.layers if isinstance(x, Boxes))
    dial = next(x for x in out.layers if isinstance(x, StickDial))
    assert layer.keep_out == (dial,)
    lay = layout_for(img.shape, out, **SQ)
    canvas = Canvas(np.zeros((720, 720, 3), np.uint8), False)
    card = dial.rect(canvas, lay)
    pills = draw_items(canvas, lay, layer.items, dim=False, offscreen=False, keep_out=(card,))
    for p in filter(None, pills):
        assert p[2] <= card[0] or p[0] >= card[2] or p[3] <= card[1] or p[1] >= card[3]
    assert pickle.loads(pickle.dumps(out)) == out
