"""gestures: flick / re-arm / no auto-repeat, the hold-to-exit countdown, centred timing, params."""

import pytest

from ramms_ui_tools.gestures import (
    DIRECTIONS,
    DOWN,
    LEFT,
    RIGHT,
    UP,
    Centred,
    Event,
    FreshStick,
    GestureParams,
    StickInput,
    direction,
)

PUSH = {LEFT: (-0.9, 0.0), RIGHT: (0.9, 0.0), UP: (0.0, 0.9), DOWN: (0.0, -0.9)}
CENTRE = (0.0, 0.0)
ALL = DIRECTIONS
NONE = ()


def feed(stick, samples, t0=0.0, dt=1 / 30, can_step=ALL, can_exit=None):
    """Feed samples at 30 Hz; return [(t, event)] for the events."""
    out = []
    for i, s in enumerate(samples):
        t = t0 + i * dt
        ev = stick.update(s, t, can_step, can_exit)
        if ev is not None:
            out.append((t, ev))
    return out


# ---------------------------------------------------------------- params


def test_default_params_are_the_shelf_views():
    p = GestureParams()
    assert (p.fire, p.rearm, p.exit_hold_s, p.centred_max, p.centred_s) == (
        0.5,
        0.2,
        1.5,
        0.05,
        0.5,
    )
    assert p.problems() == []


@pytest.mark.parametrize(
    "kw,word",
    [
        ({"rearm": 0.0}, "rearm"),
        ({"rearm": 0.6}, "under fire"),
        ({"fire": 1.2}, "at most 1"),
        ({"exit_hold_s": 0.0}, "exit_hold_s"),
        ({"centred_max": -0.1}, "centred_max"),
        ({"centred_max": 0.3}, "under rearm"),
        ({"centred_s": 0.0}, "centred_s"),
        ({"fire": float("nan")}, "finite"),
    ],
)
def test_bad_params_raise(kw, word):
    with pytest.raises(ValueError, match=word):
        GestureParams(**kw)


def test_direction_dominant_axis_and_tie_to_y():
    assert direction(0.6, 0.1, 0.5) == RIGHT
    assert direction(-0.6, 0.5, 0.5) == LEFT
    assert direction(0.1, -0.7, 0.5) == DOWN
    assert direction(0.5, 0.5, 0.5) == UP  # a tie goes to y
    assert direction(0.4, 0.0, 0.5) is None
    assert direction(0.0, 0.0, 0.0) is None


# ---------------------------------------------------------------- flicks


def test_a_step_fires_on_the_push_when_crossing_fire():
    s = StickInput()
    assert s.update((0.45, 0.0), 0.0, ALL) is None  # under fire: nothing yet
    assert s.update((0.55, 0.0), 0.03, ALL) == Event("step", RIGHT)  # fires on the push


def test_no_auto_repeat_while_held():
    s = StickInput()
    events = feed(s, [PUSH[RIGHT]] * 90)  # 3 s held
    assert [e for _, e in events] == [Event("step", RIGHT)]


def test_rearm_needs_the_stick_under_rearm():
    s = StickInput()
    seq = [PUSH[UP], (0.0, 0.3), (0.0, 0.25), PUSH[UP]]  # back to 0.25: not re-armed
    assert [e for _, e in feed(s, seq)] == [Event("step", UP)]
    seq = [(0.0, 0.1), PUSH[UP]]  # under 0.2: re-armed, fires again
    assert [e for _, e in feed(s, seq)] == [Event("step", UP)]


def test_flicks_each_fire_once():
    s = StickInput()
    seq = []
    for d in (RIGHT, RIGHT, LEFT, DOWN):
        seq += [PUSH[d]] * 5 + [CENTRE] * 3
    assert [e.direction for _, e in feed(s, seq)] == [RIGHT, RIGHT, LEFT, DOWN]


def test_can_step_as_a_callable():
    s = StickInput()
    assert s.update(PUSH[LEFT], 0.0, lambda d: d == LEFT) == Event("step", LEFT)


def test_unknown_direction_in_a_collection_raises():
    with pytest.raises(ValueError, match="unknown"):
        StickInput().update(PUSH[LEFT], 0.0, ("sideways",))


# ---------------------------------------------------------------- the exit countdown


@pytest.mark.parametrize("d", DIRECTIONS)
def test_holding_toward_a_side_that_does_not_step_exits(d):
    s = StickInput()
    steps = [x for x in DIRECTIONS if x != d]
    assert s.update(PUSH[d], 0.0, steps) is None  # the countdown starts, no event
    assert s.countdown(0.75) == (d, 0.5)
    assert s.update(PUSH[d], 1.49, steps) is None
    assert s.update(PUSH[d], 1.5, steps) == Event("exit", d)
    assert s.countdown(1.6) is None
    assert s.update(PUSH[d], 2.5, steps) is None  # once: held on, no second exit


@pytest.mark.parametrize("d", DIRECTIONS)
def test_letting_go_cancels_the_countdown(d):
    s = StickInput()
    s.update(PUSH[d], 0.0, NONE)
    s.update(CENTRE, 1.0, NONE)
    assert s.countdown(1.0) is None
    assert s.update(PUSH[d], 1.1, NONE) is None  # a new push starts a new countdown ...
    assert s.update(PUSH[d], 2.0, NONE) is None  # ... 0.9 s in: not yet
    assert s.update(PUSH[d], 2.6, NONE) == Event("exit", d)


@pytest.mark.parametrize("d", DIRECTIONS)
def test_a_dropout_cancels_the_countdown_and_does_not_rearm(d):
    s = StickInput()
    s.update(PUSH[d], 0.0, NONE)
    s.update(None, 0.5, NONE)  # a stale / missing sample
    assert s.countdown(0.5) is None
    assert not s.armed
    assert s.update(PUSH[d], 0.6, NONE) is None  # still held: no new countdown
    assert s.update(PUSH[d], 3.0, NONE) is None


def test_another_direction_cancels_the_countdown():
    s = StickInput()
    s.update(PUSH[LEFT], 0.0, NONE)
    s.update(PUSH[UP], 0.5, NONE)
    assert s.countdown(0.5) is None


def test_the_countdown_survives_a_wobble_above_rearm():
    s = StickInput()
    s.update(PUSH[RIGHT], 0.0, NONE)
    assert s.update((0.3, 0.05), 0.7, NONE) is None  # eased off, still that way past rearm
    assert s.update((0.8, 0.0), 1.5, NONE) == Event("exit", RIGHT)


def test_a_direction_that_neither_steps_nor_exits_does_nothing():
    s = StickInput()
    assert s.update(PUSH[UP], 0.0, (LEFT,), (RIGHT,)) is None
    assert s.countdown(0.1) is None
    assert s.update(PUSH[UP], 2.0, (LEFT,), (RIGHT,)) is None


def test_disarm_ignores_a_held_stick_until_released():
    s = StickInput()
    s.disarm()
    assert s.update(PUSH[RIGHT], 0.0, ALL) is None
    s.update(CENTRE, 0.1, ALL)
    assert s.update(PUSH[RIGHT], 0.2, ALL) == Event("step", RIGHT)


# ---------------------------------------------------------------- centred (R5)


def test_centred_after_half_a_second_continuously():
    c = Centred()
    assert not c.update((0.0, 0.0), 0.0)
    assert c.fraction(0.25) == pytest.approx(0.5)
    assert not c.update((0.03, 0.03), 0.49)  # radius 0.042: still centred
    assert c.update((0.0, 0.0), 0.5)


@pytest.mark.parametrize("bump", [(0.04, 0.04), None])
def test_off_centre_or_a_dropout_restarts_the_timer(bump):
    c = Centred()
    c.update(CENTRE, 0.0)
    assert not c.update(bump, 0.4)  # radius 0.057 > 0.05, or no sample
    assert c.fraction(0.4) == 0.0
    assert not c.update(CENTRE, 0.5)
    assert not c.update(CENTRE, 0.9375)
    assert c.update(CENTRE, 1.0)


def test_fresh_stick_goes_stale():
    f = FreshStick(0.25)
    assert f.get(0.0) is None
    f.put(0.3, -0.2, 1.0)
    assert f.get(1.2) == (0.3, -0.2)
    assert f.get(1.3) is None
    with pytest.raises(ValueError):
        FreshStick(0)
