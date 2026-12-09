"""transfer: the approach cue, the face pill, the open-mouth test, the stick's stop, compose; and
examples 07 (feeding) and 08 (drinking) still render, small."""

import pickle
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from ramms_ui_tools import Canvas, Overlay, render, style
from ramms_ui_tools.gestures import DIRECTIONS, DOWN, LEFT, RIGHT, UP, GestureParams
from ramms_ui_tools.guides import ESTOP, SHARED, FillBand, GuideModel, MessageBand, Phase, guide_for
from ramms_ui_tools.preview import stand_in_face, write_gif
from ramms_ui_tools.taps import Mask, MaskLayer, shape_of
from ramms_ui_tools.transfer import (
    APPROACH,
    AT_MOUTH,
    CARRY,
    CUP,
    FACE_SEEN,
    FORK,
    LEAVING,
    LOOK_AT,
    MOUTH_OPEN,
    NO_FACE,
    STAGE_TEXT,
    STAGES,
    STOP,
    STOPPED,
    WAIT,
    Approach,
    FaceStatus,
    OpenMouth,
    closeness,
    compose,
    left_to_right,
    row_steps,
    stop_phase,
    track_position,
)

ROOT = Path(__file__).resolve().parents[1]
IMG = stand_in_face(320, 180, near=0.3, mouth=0.5, item="fork")

# ---------------------------------------------------------------- the track


def test_track_runs_from_the_bowl_to_the_mouth_and_back():
    carry = [track_position(CARRY, f) for f in np.linspace(0, 1, 11)]
    approach = [track_position(APPROACH, f) for f in np.linspace(0, 1, 11)]
    leaving = [track_position(LEAVING, f) for f in np.linspace(0, 1, 11)]
    assert carry[0] == 0.0 and carry[-1] == pytest.approx(LOOK_AT)
    assert approach[0] == pytest.approx(LOOK_AT) and approach[-1] == 1.0
    assert leaving[0] == 1.0 and leaving[-1] == 0.0
    assert carry == sorted(carry) and approach == sorted(approach)
    assert leaving == sorted(leaving, reverse=True)
    assert track_position(WAIT) == LOOK_AT and track_position(AT_MOUTH) == 1.0
    assert track_position(CARRY, 7.0) == pytest.approx(LOOK_AT)  # clamped
    with pytest.raises(ValueError):
        track_position(STOPPED)  # it keeps where it stopped


def test_closeness_from_the_distance_to_the_mouth():
    assert closeness(0.30, 0.30, 0.08) == 0.0
    assert closeness(0.08, 0.30, 0.08) == 1.0
    assert closeness(0.19, 0.30, 0.08) == pytest.approx(0.5)
    assert closeness(0.02, 0.30, 0.08) == 1.0 and closeness(0.5, 0.30, 0.08) == 0.0
    assert closeness(0.1, 0.08, 0.10) == 1.0  # no span: there


# ---------------------------------------------------------------- the open-mouth test


def test_open_mouth_follows_face_wait_open():
    m = OpenMouth()  # ratio 0.20 for 0.30 s, gaps of 0.30 s skipped
    assert m.update(None, 0.0) == NO_FACE
    assert m.update(0.02, 0.1) == FACE_SEEN and not m.go
    assert m.update(0.35, 0.2) == MOUTH_OPEN and not m.go
    assert m.update(0.35, 0.4) == MOUTH_OPEN and not m.go
    assert m.update(0.35, 0.5) == MOUTH_OPEN and m.go  # 0.3 s open


def test_a_closed_frame_restarts_the_hold_and_a_short_gap_does_not():
    m = OpenMouth()
    m.update(0.3, 0.0)
    m.update(0.02, 0.2)  # closed: the hold starts again
    m.update(0.3, 0.3)
    assert not m.go
    m.update(None, 0.45)  # no face for 0.15 s: skipped, still open
    assert m.state == MOUTH_OPEN
    m.update(0.3, 0.6)
    assert m.go
    m.reset()
    assert (m.state, m.go) == (NO_FACE, False)


def test_a_long_gap_loses_the_face():
    m = OpenMouth()
    m.update(0.3, 0.0)
    m.update(None, 0.2)
    assert m.state == MOUTH_OPEN
    m.update(None, 0.4)
    assert m.state == NO_FACE
    m.update(0.3, 0.5)
    m.update(0.3, 0.7)
    assert not m.go  # the hold started again at 0.5


# ---------------------------------------------------------------- the stick


def test_stop_phase_stops_every_way_and_steps_none():
    p = stop_phase()
    assert p.kind == "hold_still" and set(p.exits) == set(DIRECTIONS) and not p.steps
    g = guide_for(SHARED, p, (0.0, 0.0), 0.0)
    assert {label for _, label, role in g.meanings if role == "exit"} == {STOP}
    assert stop_phase() == stop_phase()  # one Phase for the whole transfer: no disarm


def test_a_held_stick_stops_after_half_a_second():
    model = GuideModel("Feeding", GestureParams(exit_hold_s=0.5))
    p = stop_phase()
    model.update(SHARED, p, (0.0, 0.0), 0.0)
    events = [model.update(SHARED, p, (-0.9, 0.0), 0.1 + 0.1 * i)[1] for i in range(7)]
    fired = [e for e in events if e is not None]
    assert len(fired) == 1 and fired[0].kind == "exit" and fired[0].direction == LEFT


def test_row_steps_never_trap_the_user():
    assert row_steps(0, 3) == {RIGHT: "piece"}
    assert row_steps(1, 3) == {LEFT: "piece", RIGHT: "piece"}
    assert row_steps(2, 3) == {LEFT: "piece"}
    assert row_steps(0, 1) == {}
    for k in range(3):
        p = Phase.press("Feed a bite", row_steps(k, 3))
        assert UP in p.exits and DOWN in p.exits


def test_left_to_right():
    boxes = [(300, 0, 340, 40), (10, 50, 50, 90), (150, 10, 190, 50)]
    assert left_to_right(boxes) == [1, 2, 0]


# ---------------------------------------------------------------- compose


def test_compose_puts_the_band_in_place_of_the_guides_prompt():
    g = guide_for(SHARED, stop_phase(), (0.0, 0.0), 0.0)
    band = Approach(APPROACH, 0.8)
    ov = compose(g, Overlay(title="Coming to you"), band)
    assert band in ov.layers
    assert not any(isinstance(x, (MessageBand, FillBand)) for x in ov.layers)


def test_compose_shows_the_hold_in_the_dials_word():
    g = guide_for(SHARED, stop_phase(), (-0.9, 0.0), 0.0, countdown=(LEFT, 0.4))
    ov = compose(g, Overlay(), Approach(APPROACH, 0.8))
    bands = [x for x in ov.layers if isinstance(x, FillBand)]
    assert [b.text for b in bands] == ["Hold < to stop"]
    assert not any(isinstance(x, Approach) for x in ov.layers)
    g = guide_for(SHARED, Phase.press("Feed a bite"), (0, -0.9), 0.0, countdown=(DOWN, 0.4))
    assert [x.text for x in compose(g).layers if isinstance(x, FillBand)] == ["Hold v to exit"]


def test_an_estop_keeps_the_guides_red_band():
    g = guide_for(ESTOP, stop_phase(), None, 0.0)
    ov = compose(g, Overlay(), Approach(APPROACH, 0.8))
    assert not any(isinstance(x, Approach) for x in ov.layers)
    assert any(isinstance(x, MessageBand) and x.icon == "alert" for x in ov.layers)


def test_mask_layer_items_keep_the_dial_off_the_masks():
    m = np.zeros((180, 320), bool)
    m[20:60, 30:80] = True
    layer = MaskLayer((shape_of(m, "piece of food"),), picked=0)
    (item,) = layer.items
    assert item.selected and item.xyxy == pytest.approx((30, 20, 80, 60))
    assert Mask(m).box == pytest.approx(item.xyxy)


# ---------------------------------------------------------------- the layers


LAYERS = [Approach(s, 0.7, item=FORK) for s in STAGES] + [
    Approach(AT_MOUTH, 1.0, "Back in 4 s", item=CUP),
    Approach(STOPPED, 0.8, "Stopped, cup level", item=CUP),
    FaceStatus(NO_FACE),
    FaceStatus(FACE_SEEN),
    FaceStatus(MOUTH_OPEN),
]


@pytest.mark.parametrize("layer", LAYERS, ids=repr)
@pytest.mark.parametrize("height", [480, 720])
def test_layers_pickle_and_render(layer, height):
    assert pickle.loads(pickle.dumps(layer)) == layer
    frame = render(
        IMG, Overlay(title="Coming to you", layers=(layer,)), bgr=False, aspect=1.0, height=height
    )
    assert frame.shape == (height, height, 3)


@pytest.mark.parametrize(
    "words",
    [*STAGE_TEXT.values(), "Coming over, level", "Stopped, cup level", "Back in 5 s"],
)
def test_the_bands_words_stay_at_28_px_or_more(words):
    c = Canvas(np.zeros((720, 720, 3), np.uint8), False)
    assert Approach(APPROACH, 0.5, words).text_px(c) >= style.TEXT_MIN


def test_the_approach_band_has_no_yellow():
    frame = render(
        IMG, Overlay(layers=(Approach(APPROACH, 0.9),)), bgr=False, aspect=1.0, height=720
    )
    band = frame[720 - 78 :].reshape(-1, 3).astype(int)
    near = np.abs(band - np.array(style.ROLE_SELECTED)).sum(axis=1) < 40
    assert not near.any()
    assert (np.abs(band - np.array(style.ROLE_PROGRESS)).sum(axis=1) < 6).sum() > 500


def test_unknown_stage_or_face_state_raises():
    with pytest.raises(ValueError):
        render(IMG, Overlay(layers=(Approach("flying"),)), bgr=False, aspect=1.0, height=360)
    with pytest.raises(ValueError):
        render(IMG, Overlay(layers=(FaceStatus("smiling"),)), bgr=False, aspect=1.0, height=360)


def test_write_gif_keeps_a_small_colour(tmp_path):
    from PIL import Image

    frame = np.full((120, 120, 3), 90, np.uint8)
    frame[:40] = (200, 60, 60)  # not a colour (a test image)
    frame[60:63, 60:63] = style.SUCCESS
    p = write_gif([frame, frame], tmp_path / "k.gif", keep=(style.SUCCESS,))
    pal = np.array(Image.open(p).convert("RGB")).reshape(-1, 3)
    assert (np.abs(pal - np.array(style.SUCCESS)).sum(axis=1) < 6).any()


# ---------------------------------------------------------------- the previews


@pytest.mark.parametrize(
    "example,names",
    [
        ("07_feeding", ("feeding.gif", "feeding.png")),
        ("08_drinking", ("drinking.gif", "stop.gif", "drinking.png")),
    ],
)
def test_example_previews_render_small(tmp_path, example, names):
    script = ROOT / "examples" / example / "preview.py"
    subprocess.run(
        [sys.executable, str(script), "--out", str(tmp_path)],
        check=True,
        timeout=180,
        capture_output=True,
    )
    for name in names:
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 300_000, (name, size)
