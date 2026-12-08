"""RammpUI's look: colour tokens, the font, and text rendered once per (string, size).

Colours are RGB, sampled from the live RammpUI on 2026-12-08 (fridge shelf view). Use these names
rather than raw values so every example looks like part of the same UI. Drawing code converts to
BGR itself when the frame is BGR (`Canvas.c`).

Text is drawn with PIL in Quicksand Bold (bundled, SIL OFL 1.1: fonts/OFL.txt), falling back to
DejaVu Sans Bold, then PIL's bitmap font. Each (string, size) is rasterised once and cached as a
uint8 coverage mask, so a frame that repeats its texts costs no font work.
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import numpy as np

RGB = tuple[int, int, int]

# ---------------------------------------------------------------- colour tokens (RGB)

BAND: RGB = (0x49, 0x54, 0x6E)  # panel slate: the title and info bands, message pills
LETTERBOX: RGB = (0x2E, 0x34, 0x45)  # around the image where it does not fill its area
ITEM_BLUE: RGB = (0x4B, 0x6A, 0xB3)  # RammpUI's primary button: unselected boxes and pills
ACCENT_YELLOW: RGB = (0xF4, 0xB2, 0x31)  # the accent: the selected box, a countdown's fill
DARK_TEXT: RGB = (0x30, 0x37, 0x48)  # text on yellow
WHITE: RGB = (255, 255, 255)  # text on slate and blue
SCAN_GOLD: RGB = (0xFF, 0xC2, 0x3D)  # the scanning line's core (golden, glowing)

# RammpUI has "warning" and "error" panel and button styles (rammp-UI-bridge
# USER_INPUT_JSON_SCHEMA.md), but these two colours were NOT sampled from the live UI: they are
# provisional stand-ins. Sample them from a RammpUI screenshot before a demo relies on them.
WARNING: RGB = (0xE8, 0x8A, 0x2E)  # provisional
ERROR: RGB = (0xD9, 0x4A, 0x4A)  # provisional

NOMINAL_H = 720.0  # every size in this package is in px of a 720 px tall frame, then scaled

# ---------------------------------------------------------------- fonts and text

FONT_DIR = Path(__file__).resolve().parent / "fonts"
FONTS = (
    FONT_DIR / "Quicksand-Bold.ttf",
    Path("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"),
)


@lru_cache(maxsize=32)
def font(px: int):
    """The UI font at `px` pixels (a PIL font)."""
    from PIL import ImageFont

    for path in FONTS:
        if path.is_file():
            try:
                return ImageFont.truetype(str(path), px)
            except OSError:
                continue
    return ImageFont.load_default()


def font_name() -> str:
    """The font text is drawn in (for a log line)."""
    return next((p.name for p in FONTS if p.is_file()), "PIL's default bitmap font")


@lru_cache(maxsize=1024)
def text_alpha(text: str, px: int) -> np.ndarray:
    """The text's coverage (uint8, h x w, read-only): one line, as tall as the font's ascent +
    descent so texts of one size line up. Cached per (text, px)."""
    from PIL import Image, ImageDraw

    f = font(px)
    x0, _, x1, _ = f.getbbox(text)
    try:
        ascent, descent = f.getmetrics()
    except AttributeError:  # the bitmap fallback
        ascent, descent = px, 0
    img = Image.new("L", (max(1, x1 - x0), max(1, ascent + descent)), 0)
    ImageDraw.Draw(img).text((-x0, 0), text, font=f, fill=255)
    out = np.asarray(img, dtype=np.uint8)
    out.setflags(write=False)
    return out
