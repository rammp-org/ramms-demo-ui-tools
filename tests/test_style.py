"""The style tokens, roles, contrast and the font choice (docs/STYLE_GUIDE.md)."""

import ast
import inspect
import re
from pathlib import Path

import numpy as np
import pytest

from ramms_ui_tools import Box, Canvas, Overlay, render, style
from ramms_ui_tools.process import InProcessRenderer, ProcessRenderer


def test_the_feed_palette_is_unchanged():
    assert style.hex_of(style.BAND) == "#49546E"
    assert style.hex_of(style.LETTERBOX) == "#2E3445"
    assert style.hex_of(style.ITEM_BLUE) == "#4B6AB3"
    assert style.hex_of(style.ACCENT_YELLOW) == "#F4B231"
    assert style.hex_of(style.DARK_TEXT) == "#303748"
    assert style.hex_of(style.WHITE) == "#FFFFFF"
    assert style.hex_of(style.SCAN_GOLD) == "#FFC23D"


def test_rammpui_tokens_match_its_source():  # RammsSettingsTheme.h
    expected = {
        "ACCENT_HOVER": (96, 128, 204),
        "ACCENT_PRESSED": (62, 89, 152),
        "TEXT_SECONDARY": (183, 192, 214),
        "TEXT_MUTED": (140, 150, 176),
        "SUCCESS": (76, 194, 120),
        "WARNING": (232, 178, 64),
        "ERROR": (235, 87, 87),
        "OFF": (118, 128, 154),
        "DANGER": (200, 60, 60),
        "PANEL_NAVY": (0x2E, 0x39, 0x59),
    }
    for name, rgb in expected.items():
        assert style.token(name) == rgb, name


def test_aliases_and_old_names():
    assert style.ACTIVE is style.SUCCESS
    assert style.IDLE is style.WARNING
    for name in ("BAND", "LETTERBOX", "ITEM_BLUE", "ACCENT_YELLOW", "DARK_TEXT", "WHITE"):
        assert style.token(name)
    for name in ("SCAN_GOLD", "WARNING", "ERROR", "NOMINAL_H", "FONTS"):
        assert hasattr(style, name)


def test_roles():
    assert style.ROLE_SELECTED == style.ACCENT_YELLOW
    assert style.ROLE_EXIT == style.ACCENT_YELLOW
    assert style.ROLE_ITEM == style.ITEM_BLUE
    assert style.ROLE_SURFACE == style.BAND
    assert style.ROLE_BACKDROP == style.LETTERBOX
    assert style.ROLE_TEXT == style.WHITE
    assert style.ROLE_TEXT_ON_ACCENT == style.DARK_TEXT
    assert style.ROLE_PROGRESS == style.ACCENT_HOVER
    assert style.ROLE_PROGRESS_TRACK == style.LETTERBOX
    assert style.ROLE_SCAN == style.SCAN_GOLD
    # yellow means the user's action, never progress or a status
    assert style.ROLE_PROGRESS != style.ROLE_SELECTED


def test_contrast_formula():
    assert style.contrast((0, 0, 0), (255, 255, 255)) == pytest.approx(21.0)
    assert style.contrast(style.BAND, style.BAND) == pytest.approx(1.0)
    assert style.contrast(style.WHITE, style.DANGER) == pytest.approx(5.04, abs=0.01)


@pytest.mark.parametrize("fg,bg", style.TEXT_PAIRS)
def test_recommended_text_pairs_are_aa(fg, bg):
    assert style.contrast(style.token(fg), style.token(bg)) >= 4.5


@pytest.mark.parametrize("fg,bg", style.NOT_TEXT_PAIRS)
def test_flagged_pairs_really_are_under_aa(fg, bg):
    assert style.contrast(style.token(fg), style.token(bg)) < 4.5


def test_marks_that_carry_meaning_are_3_to_1():
    assert style.contrast(style.ROLE_SELECTED, style.ROLE_SURFACE) >= 3.0  # countdown fill
    assert style.contrast(style.ROLE_PROGRESS, style.ROLE_PROGRESS_TRACK) >= 3.0
    assert style.contrast(style.ITEM_BLUE, style.ROLE_PROGRESS_TRACK) < 3.0  # why not blue


def test_text_sizes_are_the_ones_drawn():
    assert inspect.signature(Canvas.hints).parameters["px"].default == style.TEXT_HINT
    assert inspect.signature(Canvas.countdown).parameters["px"].default == style.TEXT_COUNTDOWN
    assert Overlay().title_band == style.BAND_H == Overlay().info_band
    assert style.TEXT_MIN <= min(style.TEXT_LABEL, style.TEXT_HINT, style.TEXT_MESSAGE)


# ---------------------------------------------------------------- fonts


@pytest.fixture
def quicksand():
    before = style.font_choice()
    style.set_font("quicksand")
    yield
    style.set_font(before)


def test_lexend_is_the_default():
    assert style.DEFAULT_FONT == "lexend"
    assert style.FONTS[0].name == "Lexend-SemiBold.ttf"
    assert style.FONT_FILES["quicksand"].is_file()
    assert style.FONT_FILES["lexend"].is_file()
    assert (style.FONT_DIR / "OFL-Lexend.txt").is_file()


def test_set_font_switches_text(quicksand, monkeypatch):
    assert style.font_choice() == "quicksand"
    assert style.font_name() == "Quicksand-Bold.ttf"
    import os

    assert os.environ[style.FONT_ENV] == "quicksand"
    narrow = style.text_alpha("food container", 28).shape[1]
    style.set_font("lexend")
    assert style.font_name() == "Lexend-SemiBold.ttf"
    assert style.text_alpha("food container", 28).shape[1] != narrow


def test_set_font_rejects_unknown():
    with pytest.raises(ValueError):
        style.set_font("comic sans")


def test_a_worker_started_after_set_font_draws_in_it(quicksand):
    img = np.full((120, 160, 3), 90, np.uint8)
    ov = Overlay(title="Top shelf", boxes=(Box((40, 40, 90, 100), "can", True),), hints=("< >",))
    here = InProcessRenderer().render(img, ov, bgr=False, aspect=1.0, height=360)
    with ProcessRenderer(fallback=False) as worker:
        there = worker.render(img, ov, bgr=False, aspect=1.0, height=360)
    assert np.array_equal(here, there)
    style.set_font("lexend")
    assert not np.array_equal(render(img, ov, bgr=False, aspect=1.0, height=360), here)


# ---------------------------------------------------------------- no raw colours outside style.py

SRC = Path(style.__file__).resolve().parent
EXEMPT = ("# not a colour", "# stand-in scene")  # a trailing comment that says why


def _raw_colours(path):
    """(line, source) of every RGB-looking literal in `path`: a tuple or list of three ints in
    0..255, or a "#RRGGBB" string, unless its line ends with one of EXEMPT. Unpacking
    (`a, b, c = 4, 6, 3`) is not a colour."""
    text = path.read_text()
    lines = text.splitlines()
    tree = ast.parse(text)
    unpacked = {
        id(n.value)
        for n in ast.walk(tree)
        if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Tuple)
    }
    for node in ast.walk(tree):
        rgb = (
            isinstance(node, (ast.Tuple, ast.List))
            and id(node) not in unpacked
            and len(node.elts) == 3
            and all(
                isinstance(e, ast.Constant) and type(e.value) is int and 0 <= e.value <= 255
                for e in node.elts
            )
        )
        hexed = (
            isinstance(node, ast.Constant)
            and isinstance(node.value, str)
            and re.fullmatch(r"#[0-9A-Fa-f]{6}", node.value)
        )
        if (rgb or hexed) and not any(m in lines[node.lineno - 1] for m in EXEMPT):
            yield node.lineno, ast.get_source_segment(text, node)


def test_no_raw_colours_outside_style():
    found = [
        f"{p.name}:{line}: {src}"
        for p in sorted(SRC.glob("*.py"))
        if p.name != "style.py"
        for line, src in _raw_colours(p)
    ]
    assert not found, "use a style token or role:\n" + "\n".join(found)


def test_the_raw_colour_check_finds_one(tmp_path):
    p = tmp_path / "m.py"
    p.write_text(
        'A = (12, 34, 56)\nB = "#AABBCC"\nC = (1, 2, 4)  # not a colour\nD = (0.0, 0, 0)\n'
        "e, f, g = 4, 6, 3\n"
    )
    assert [line for line, _ in _raw_colours(p)] == [1, 2]
