"""progress: the panel's progress dict and its scale, steps, the estimator, the timer, the layers,
and example 03's preview."""

import dataclasses
import math
import pickle
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from ramms_ui_tools import Overlay, render, style
from ramms_ui_tools.progress import (
    BAND,
    CAP,
    FRACTION,
    IMAGE,
    KNEE,
    PERCENT,
    TOP,
    Checklist,
    ProgressBar,
    Shimmer,
    StageTimer,
    Steps,
    WaitPill,
    check_fraction,
    eased,
    elapsed_label,
    estimate,
    panel_progress,
)

ROOT = Path(__file__).resolve().parents[1]
STEPS = Steps(("Planning", "Detecting", "Moving", "Scanning"), expected_s=(1.0, 2.0, 3.0, 4.0))


# ---------------------------------------------------------------- the panel's dict and its scale


def test_panel_progress_fraction_and_percent():
    assert panel_progress(0.25, scale=FRACTION, phase="detect", message="2 of 4") == {
        "phase": "detect",
        "pct": 0.25,
        "message": "2 of 4",
        "pausable": False,
    }
    assert panel_progress(0.25, scale=PERCENT)["pct"] == 25.0
    assert panel_progress(1, scale=PERCENT)["pct"] == 100.0
    assert panel_progress(np.float32(0.5), scale=FRACTION)["pct"] == 0.5


def test_panel_progress_needs_a_known_scale():
    with pytest.raises(TypeError):
        panel_progress(0.5)  # scale is required, keyword-only
    for bad in ("percentage", "0-1", None, 100):
        with pytest.raises(ValueError, match="scale"):
            panel_progress(0.5, scale=bad)


@pytest.mark.parametrize("bad", [1.5, 50, 100, -0.01, math.nan, math.inf])
def test_panel_progress_rejects_values_outside_a_fraction(bad):
    with pytest.raises(ValueError):
        panel_progress(bad, scale=PERCENT)


def test_a_percentage_is_named_as_one():
    with pytest.raises(ValueError, match="percentage"):
        check_fraction(42)


@pytest.mark.parametrize("bad", [True, "0.5", None, [0.5]])
def test_non_numbers_are_refused(bad):
    with pytest.raises(TypeError):
        check_fraction(bad)


def test_rounding_noise_is_clamped_and_pct_rounded():
    assert check_fraction(1.0 + 1e-12) == 1.0
    assert check_fraction(-1e-12) == 0.0
    # equal on screen -> equal payload, so a resend changes nothing
    assert panel_progress(0.33331, scale=FRACTION) == panel_progress(0.33334, scale=FRACTION)
    assert panel_progress(0.33331, scale=PERCENT)["pct"] == 33.3


# ---------------------------------------------------------------- steps


def test_steps_labels_and_fractions():
    assert STEPS.label(1) == "2 of 4: Detecting"
    assert STEPS.label(2, " · ") == "3 of 4 · Moving"
    assert STEPS.label(4) == "Done"
    assert STEPS.fraction(0) == 0.0
    assert STEPS.fraction(1) == pytest.approx(0.1)  # weighted by expected time
    assert STEPS.fraction(2, 0.5) == pytest.approx((3.0 + 1.5) / 10.0)
    assert STEPS.fraction(4) == 1.0
    equal = Steps(("a", "b", "c", "d"))
    assert equal.fraction(2) == 0.5
    p = STEPS.panel(1, scale=PERCENT)
    assert p == {
        "phase": "Detecting",
        "pct": 10.0,
        "message": "2 of 4: Detecting",
        "pausable": False,
    }


def test_steps_validation():
    with pytest.raises(ValueError):
        Steps(())
    with pytest.raises(ValueError):
        Steps(("a", "b"), expected_s=(1.0,))
    with pytest.raises(ValueError):
        Steps(("a",), expected_s=(0.0,))
    with pytest.raises(ValueError):
        Steps(("a",)).estimate(0, 1.0)
    with pytest.raises(ValueError):
        STEPS.fraction(1, 2.0)


# ---------------------------------------------------------------- the estimator


def test_eased_shape():
    assert eased(0, 2) == 0.0
    assert eased(1, 2) == pytest.approx(KNEE / 2)
    assert eased(2, 2) == pytest.approx(KNEE)
    assert eased(-5, 2) == 0.0
    assert eased(1e9, 2) < CAP < 1.0
    # continuous slope at the knee: the line's and the tail's slopes agree
    h = 1e-6
    left = (eased(2, 2) - eased(2 - h, 2)) / h
    right = (eased(2 + h, 2) - eased(2, 2)) / h
    assert left == pytest.approx(right, rel=1e-3)
    with pytest.raises(ValueError):
        eased(1, 0)
    with pytest.raises(ValueError):
        eased(1, 1, knee=0.96, cap=0.95)


def test_estimate_never_goes_backwards_and_never_reaches_one_early():
    rng = np.random.default_rng(0)
    for _ in range(50):
        expected = tuple(rng.uniform(0.2, 10.0, rng.integers(1, 6)))
        actual = rng.uniform(0.0, 4.0, len(expected)) * np.array(expected)  # early and late
        last = -1.0
        for stage, length in enumerate(actual):
            for e in np.linspace(0.0, length, 40):
                f = estimate(stage, e, expected)
                assert f >= last - 1e-12
                assert f < 1.0
                last = f
        assert estimate(len(expected), 0.0, expected) == 1.0


def test_estimate_strictly_increases_within_a_stage():
    fs = [estimate(1, e, (1.0, 2.0, 3.0)) for e in np.linspace(0, 50, 200)]
    assert all(b > a for a, b in zip(fs, fs[1:], strict=False))


def test_stage_timer():
    now = [100.0]
    t = StageTimer(STEPS, clock=lambda: now[0])
    assert t.fraction() == 0.0 and t.stage == 0
    now[0] += 0.5
    assert t.elapsed() == pytest.approx(0.5)
    seen = [t.fraction()]
    for _ in range(3):
        now[0] += 5.0  # every stage overruns
        seen.append(t.fraction())
        t.next()
        seen.append(t.fraction())
    assert all(b >= a for a, b in zip(seen, seen[1:], strict=False))
    assert max(seen) < 1.0
    t.begin(1)  # a retry: the bar holds instead of going back
    assert t.fraction() == seen[-1]
    t.finish()
    assert t.done and t.fraction() == 1.0
    assert t.total() == pytest.approx(15.5)
    with pytest.raises(ValueError):
        StageTimer(Steps(("a",)))


def test_elapsed_label():
    assert elapsed_label(0.4) == "0 s"
    assert elapsed_label(4.9) == "4 s"
    assert elapsed_label(59.99) == "59 s"
    assert elapsed_label(65) == "1 min 05 s"
    assert elapsed_label(-3) == "0 s"


# ---------------------------------------------------------------- the layers

LAYERS = [
    ProgressBar(0.0, "1 of 4 · Planning"),
    ProgressBar(0.004, "tiny"),
    ProgressBar(0.43, "3 of 4 · Detecting", "12 s"),
    ProgressBar(1.0, "Done", place=IMAGE),
    ProgressBar(1.7, ""),  # clamped
    Shimmer(0.0, "Detecting"),
    Shimmer(0.6, "Detecting", "4 s", place=IMAGE),
    Shimmer(3.25),  # phase wraps
    WaitPill("Waiting for SAM 3", 0.3),
    WaitPill("Waiting for SAM 3", 74.0, at=TOP),
    WaitPill("A very long wait description that will not fit the pill at all, really" * 2, 9.0),
    Checklist(STEPS.names, 0, 0.3),
    Checklist(STEPS.names, 2, 1.7, failed=True),
    Checklist(STEPS.names, 4),
    Checklist((), 0),
]


def scene(h=360, w=640, seed=1):
    return np.random.default_rng(seed).integers(0, 256, (h, w, 3), dtype=np.uint8)


@pytest.mark.parametrize("layer", LAYERS, ids=lambda la: f"{type(la).__name__}")
@pytest.mark.parametrize("height", [480, 720])
@pytest.mark.parametrize("bgr", [False, True])
def test_layers_pickle_render_and_leave_their_input_alone(layer, height, bgr):
    img = scene()
    before_img = img.copy()
    before_layer = pickle.dumps(layer)
    assert pickle.loads(before_layer) == layer
    ov = Overlay(title="Get the can", layers=(layer,))
    out = render(img, ov, bgr=bgr, aspect=1.0, height=height)
    assert out.shape == (height, height, 3)
    assert np.array_equal(img, before_img)
    assert pickle.dumps(layer) == before_layer
    assert pickle.loads(pickle.dumps(ov)) == ov
    # it drew something
    plain = render(img, Overlay(title="Get the can"), bgr=bgr, aspect=1.0, height=height)
    assert not np.array_equal(out, plain) or layer == Checklist((), 0)
    # the same overlay draws the same pixels (pure in its fields)
    assert np.array_equal(out, render(img, ov, bgr=bgr, aspect=1.0, height=height))


def count(img, rgb):
    return int(np.sum(np.all(img == np.array(rgb, np.uint8), axis=-1)))


def test_band_bar_fills_in_proportion_and_covers_the_band_text():
    img = scene()
    H = 720
    frames = [
        render(
            img,
            Overlay(message="old text", layers=(ProgressBar(f),)),
            bgr=False,
            height=H,
            aspect=1.0,
        )
        for f in (0.0, 0.25, 0.5, 1.0)
    ]
    band = [f[H - 78 :] for f in frames]
    filled = [count(b, style.ROLE_PROGRESS) for b in band]
    assert filled[0] == 0
    assert filled[1] < filled[2] < filled[3]
    assert filled[2] == pytest.approx(filled[3] / 2, rel=0.08)
    # the band was repainted, so the message's text under it is gone
    clean = render(img, Overlay(layers=(ProgressBar(0.0),)), bgr=False, height=H, aspect=1.0)
    assert np.array_equal(frames[0][H - 78 :], clean[H - 78 :])
    # the image area is untouched by a band bar
    plain = render(img, Overlay(message="old text"), bgr=False, height=H, aspect=1.0)
    assert np.array_equal(frames[2][78 : H - 78], plain[78 : H - 78])


def test_image_bar_sits_at_the_image_areas_foot_and_band_falls_back_without_a_band():
    img = scene()
    ov = Overlay(layers=(ProgressBar(1.0, place=IMAGE),))
    out = render(img, ov, bgr=False, height=720, aspect=1.0)
    rows = np.where(np.all(out == np.array(style.ROLE_PROGRESS, np.uint8), axis=-1).any(axis=1))[0]
    assert rows.min() >= 720 - 78 - 8 and rows.max() < 720 - 78
    no_band = Overlay(info_band=0, layers=(ProgressBar(1.0, place=BAND),))
    out = render(img, no_band, bgr=False, height=720, aspect=1.0)
    rows = np.where(np.all(out == np.array(style.ROLE_PROGRESS, np.uint8), axis=-1).any(axis=1))[0]
    assert rows.max() == 719
    with pytest.raises(ValueError):
        render(img, Overlay(layers=(ProgressBar(0.5, place="left"),)), bgr=False, height=720)


def test_shimmer_moves_with_its_phase():
    img = scene()
    cols = []
    for p in (0.2, 0.5, 0.8):
        out = render(img, Overlay(layers=(Shimmer(p),)), bgr=False, height=720, aspect=1.0)
        band = out[720 - 78 :].astype(int)
        blueness = band[..., 2] - band[..., 0]  # blue minus red: high on the fill
        cols.append(int(np.argmax(blueness.max(axis=0))))
    assert cols[0] < cols[1] < cols[2]


def test_progress_is_never_yellow():  # yellow is the user's selection (docs/STYLE_GUIDE.md)
    img = scene()
    layers = (
        ProgressBar(0.6, "2 of 4 · Detecting", "3 s"),
        ProgressBar(0.6, "Moving", place=IMAGE),
        WaitPill("Waiting for SAM 3", 4.0),
        Checklist(("Planning", "Detecting", "Moving"), 1, spin_s=0.3),
    )
    out = render(img, Overlay(layers=layers), bgr=False, height=720, aspect=1.0)
    assert count(out, style.ACCENT_YELLOW) == 0
    assert count(out, style.ROLE_PROGRESS) > 0


def test_layers_are_frozen():
    with pytest.raises(dataclasses.FrozenInstanceError):
        LAYERS[0].fraction = 0.5


# ---------------------------------------------------------------- example 03


def test_example_03_preview_renders(tmp_path):
    script = ROOT / "examples" / "03_loading_bars" / "preview.py"
    subprocess.run([sys.executable, str(script), "--out", str(tmp_path)], check=True, timeout=180)
    for name in ("action.gif", "bars.gif", "loading.png"):
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 300_000, (name, size)
