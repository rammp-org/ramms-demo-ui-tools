"""Renders docs/STYLE_GUIDE.md's images into docs/img/ with the package's own renderer and tokens,
so the guide shows what the code draws:

    palette.png     every colour token: swatch, hex, token, role, source, the text that goes on it
    components.png  the bands, hints, countdown, a progress bar, boxes, the scan line, the message
                    pill, the control guide's chip and stick dial, each drawn by render() on the
                    stand-in camera image
    do_dont.png     side-by-side frames: what to do and what not to
    fonts.png       one frame in Lexend SemiBold (the default, RammpUI's) and in Quicksand Bold

    uv run --python 3.10 --with-editable . python tools/render_style_guide.py [--out docs/img]

No ROS. The sheets' own background (BG) is page chrome, not a UI colour.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Z_BANDS, Box, Canvas, Countdown, Overlay, render, style
from ramms_ui_tools.gestures import DOWN, LEFT, RIGHT
from ramms_ui_tools.guides import SHARED, Phase, guide_for
from ramms_ui_tools.preview import stand_in

OUT = Path(__file__).resolve().parents[1] / "docs" / "img"
BG = (0x1A, 0x1D, 0x26)  # the sheets' page colour (chrome only)
INK, NOTE = style.WHITE, style.TEXT_SECONDARY
DO_INK, DONT_INK = style.SUCCESS, style.ERROR

IMG, ITEMS = stand_in(640, 360)
TOP = ITEMS[1:4]  # the top shelf's can, food container and cup (their pills do not collide)
HINTS = ("< > item", "^ v row", "hold at an end to exit")


# ---------------------------------------------------------------- layers used by the examples


@dataclass(frozen=True)
class Bar:
    """A determinate progress bar in the info band (docs/api.md's layer, in the guide's roles)."""

    fraction: float
    text: str = ""
    z: float = Z_BANDS + 1

    def draw(self, canvas, layout):
        y0 = layout.height - layout.info_h
        pad = canvas.px(24)
        x0, x1 = pad, canvas.w - pad
        if self.text:
            px = canvas.px(style.TEXT_HINT)
            canvas.text_line(self.text, pad, layout.info_h, px, style.ROLE_TEXT, y0)
            x0 = pad + canvas.text_size(self.text, px)[0] + canvas.px(20)
        yc, h = y0 + layout.info_h // 2, canvas.px(16)
        canvas.round_rect(x0, yc - h // 2, x1, yc + h // 2, h // 2, style.ROLE_PROGRESS_TRACK)
        xf = x0 + (x1 - x0) * min(max(self.fraction, 0.0), 1.0)
        if xf - x0 >= h:
            canvas.round_rect(x0, yc - h // 2, xf, yc + h // 2, h // 2, self.colour())

    def colour(self):
        return style.ROLE_PROGRESS


@dataclass(frozen=True)
class YellowBar(Bar):
    """Don't: a progress bar in the selection's yellow."""

    def colour(self):
        return style.ACCENT_YELLOW


@dataclass(frozen=True)
class Status:
    """A status dot at the right of the title band, with its word (or without: the don't)."""

    rgb: tuple
    word: str = ""
    z: float = Z_BANDS + 1

    def draw(self, canvas, layout):
        px = canvas.px(style.TEXT_LABEL)
        r = canvas.px(10)
        x1 = canvas.w - canvas.px(24)
        tw = canvas.text_size(self.word, px)[0] if self.word else 0
        cx, cy = x1 - tw - (canvas.px(12) if tw else 0) - r, layout.title_h // 2
        cv2.circle(canvas.img, (int(cx), int(cy)), r, canvas.c(self.rgb), -1, cv2.LINE_AA)
        if self.word:
            canvas.text_line(self.word, x1 - tw, layout.title_h, px, style.ROLE_TEXT)


@dataclass(frozen=True)
class Pill:
    """A label pill at a frame position (px at 720), any colours: for the don'ts."""

    text: str
    x: float
    y: float
    fill: tuple
    ink: tuple
    px: int = style.TEXT_LABEL
    z: float = Z_BANDS + 1

    def draw(self, canvas, layout):
        canvas.pill(
            self.text, canvas.px(self.x), canvas.px(self.y), canvas.px(self.px), self.fill, self.ink
        )


@dataclass(frozen=True)
class LabelAt:
    """A label pill above a source box, any colours: for the don'ts."""

    xyxy: tuple
    text: str
    fill: tuple
    ink: tuple
    px: int = style.TEXT_LABEL_SELECTED
    z: float = Z_BANDS + 1

    def draw(self, canvas, layout):
        x0, y0, _, _ = layout.box_to_frame(self.xyxy)
        px = canvas.px(self.px)
        h = canvas.text_size(self.text, px)[1] + 2 * canvas.px(5)
        canvas.pill(self.text, x0, y0 - h - canvas.px(7), px, self.fill, self.ink)


@dataclass(frozen=True)
class Title:
    """The title in another colour (the don't: a yellow title)."""

    text: str
    rgb: tuple
    z: float = Z_BANDS + 1

    def draw(self, canvas, layout):
        px = canvas.px(style.TEXT_TITLE)
        canvas.text_line(self.text, canvas.px(28), layout.title_h, px, self.rgb)


# ---------------------------------------------------------------- sheet helpers


def frame(overlay: Overlay, size: int) -> np.ndarray:
    """A square RammpUI frame of `size` px drawn by render() on the stand-in image."""
    return render(IMG, overlay, bgr=False, aspect=1.0, height=size)


def boxes(selected: int | None = 0, extra_selected: int | None = None) -> tuple[Box, ...]:
    return tuple(Box(b, label, i in (selected, extra_selected)) for i, (b, label) in enumerate(TOP))


def sheet(w: int, h: int) -> Canvas:
    img = np.empty((h, w, 3), np.uint8)
    img[:] = BG
    return Canvas(img, bgr=False)


def paste(c: Canvas, img: np.ndarray, x: int, y: int) -> None:
    h, w = img.shape[:2]
    c.img[y : y + h, x : x + w] = img


def write(c: Canvas, path: Path) -> Path:
    """A lossless PNG, compressed hard (the swatches keep their exact colours)."""
    from PIL import Image

    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(c.img).save(path, optimize=True, compress_level=9)
    return path


# ---------------------------------------------------------------- palette.png

GROUPS = (
    (
        "The feed's palette (fridge shelf view, sampled from the live RammpUI 2026-12-08)",
        ("BAND", "LETTERBOX", "ITEM_BLUE", "ACCENT_YELLOW", "DARK_TEXT", "WHITE", "SCAN_GOLD"),
    ),
    (
        "RammpUI's HUD (RammsSettingsTheme.h)",
        ("ACCENT_HOVER", "ACCENT_PRESSED", "TEXT_SECONDARY", "TEXT_MUTED", "PANEL_NAVY"),
    ),
    (
        "Status: a dot beside a word, never colour alone (RammsSettingsTheme.h)",
        ("SUCCESS", "WARNING", "ERROR", "OFF", "DANGER"),
    ),
)
SOURCE = {
    "ITEM_BLUE": "sampled; = RAMMS_Button",
    "WHITE": "sampled; = TextPrimary",
    "SCAN_GOLD": "the fridge feed's scan line",
    "SUCCESS": "StatusActive (alias ACTIVE)",
    "WARNING": "StatusIdle (alias IDLE)",
    "ERROR": "StatusError",
    "OFF": "StatusOff",
    "DANGER": "Danger",
    "ACCENT_HOVER": "AccentHover",
    "ACCENT_PRESSED": "AccentPressed",
    "TEXT_SECONDARY": "TextSecondary",
    "TEXT_MUTED": "TextMuted",
    "PANEL_NAVY": "CardTint, as sRGB",
}


def roles_of(name: str) -> list[str]:
    rgb = style.token(name)
    return [
        k[5:].lower()
        for k, v in vars(style).items()
        if k.startswith("ROLE_") and isinstance(v, tuple) and v == rgb
    ]


def ink_on(name: str):
    """The text colour the guide puts on token `name`, or None (no text on it)."""
    for fg, bg in style.TEXT_PAIRS:
        if bg == name:
            return fg
    return None


def palette(out: Path) -> Path:
    row, head, w = 64, 56, 1240
    n = sum(len(names) for _, names in GROUPS)
    c = sheet(w, 24 + len(GROUPS) * head + n * row + 16)
    y = 24
    for title, names in GROUPS:
        c.text(title, 28, y + 14, 24, NOTE)
        y += head
        for name in names:
            rgb = style.token(name)
            c.round_rect(28, y, 188, y + row - 12, 10, rgb)
            if rgb == BG or style.contrast(rgb, BG) < 1.3:
                c.round_rect(28, y, 188, y + row - 12, 10, NOTE, 1)
            fg = ink_on(name)
            if fg:
                ratio = style.contrast(style.token(fg), rgb)
                c.text(f"Aa {ratio:.1f}", 42, y + 10, 26, style.token(fg))
            c.text(name, 206, y + 2, 24, INK)
            c.text(style.hex_of(rgb), 206, y + 28, 20, NOTE)
            c.text(SOURCE.get(name, "sampled"), 470, y + 2, 22, NOTE)
            roles = roles_of(name)
            if roles:
                c.text("role: " + ", ".join(roles), 470, y + 28, 20, INK)
            y += row
    return write(c, out / "palette.png")


# ---------------------------------------------------------------- components.png


def components(out: Path) -> Path:
    full = 720
    strips = (
        ("Title band: 78 px, BAND, white 40 px title", Overlay(title="Top shelf"), "title"),
        (
            "Info band: hints, white 34 px; < > ^ v drawn as triangles",
            Overlay(title="Top shelf", hints=HINTS),
            "info",
        ),
        (
            "Info band: hold countdown at 60%: fills yellow, dark text where filled",
            Overlay(title="Top shelf", countdown=Countdown(0.6, "Hold > to exit")),
            "info",
        ),
        (
            "Info band: progress bar (a layer): RammpUI's light blue on the letterbox track",
            Overlay(title="Top shelf", layers=(Bar(0.45, "Planning"),)),
            "info",
        ),
    )
    tile, gap, cap = 360, 24, 40
    tiles = (
        ("Boxes: one yellow, the rest blue", Overlay(title="Top shelf", boxes=boxes())),
        (
            "Scan line: nothing selectable yet",
            Overlay(scanning=0.55, scan_text="Looking at the shelf"),
        ),
        (
            "Message pill: a short status",
            Overlay(title="Top shelf", boxes=boxes(None), message="Hold still", hints=HINTS),
        ),
    )
    sel = Phase.select({LEFT: "item", RIGHT: "item"})
    guided = (
        (
            "Stick dial: a step pushed is blue",
            guide_for(SHARED, sel, (0.9, 0.0), 0.0, engine="Fridge view"),
        ),
        (
            "Holding to exit: ring, word, band",
            guide_for(SHARED, sel, (0.0, -0.9), 0.0, engine="Fridge view", countdown=(DOWN, 0.6)),
        ),
        (
            "One meaning: just its word",
            guide_for(SHARED, Phase.hold_still(), (0.0, 0.0), 0.0, engine="Fridge view"),
        ),
    )
    w = 28 * 2 + 3 * tile + 2 * gap
    band = 78
    h = 24 + len(strips) * (cap + band + 20) + 2 * (cap + tile) + gap + 28
    c = sheet(w, h)
    y = 24
    for text, ov, which in strips:
        f = frame(ov, full)
        part = f[:band] if which == "title" else f[full - band :]
        c.text(text, 28, y, 22, NOTE)
        paste(c, part, 28, y + cap - 8)
        y += cap + band + 20
    for i, (text, ov) in enumerate(tiles):
        x = 28 + i * (tile + gap)
        c.text(text, x, y, 18, NOTE)
        paste(c, frame(ov, tile), x, y + cap - 10)
    y += cap + tile + gap
    for i, (text, g) in enumerate(guided):
        x = 28 + i * (tile + gap)
        c.text(text, x, y, 18, NOTE)
        paste(c, frame(g.apply(Overlay(title="Top shelf", boxes=boxes())), tile), x, y + cap - 10)
    return write(c, out / "components.png")


# ---------------------------------------------------------------- do_dont.png

SENTENCE = "Choose an item with the joystick, then press Grab. Hold the joystick at an end to exit."


def pairs():
    sel = boxes()
    return (
        (
            ("One yellow thing: the selected item", Overlay(title="Top shelf", boxes=sel)),
            (
                "Two selected boxes and a yellow title",
                Overlay(boxes=boxes(0, 2), layers=(Title("Top shelf", style.ACCENT_YELLOW),)),
            ),
        ),
        (
            ("Dark text on yellow: 6.4:1", Overlay(title="Top shelf", boxes=sel)),
            (
                "White text on yellow: 1.9:1",
                Overlay(
                    title="Top shelf",
                    boxes=tuple(
                        Box(b.xyxy, b.label if not b.selected else "", b.selected) for b in sel
                    ),
                    layers=(LabelAt(TOP[0][0], "can", style.ACCENT_YELLOW, style.WHITE),),
                ),
            ),
        ),
        (
            (
                "Few words in the feed; the sentence in the panel",
                Overlay(title="Top shelf", boxes=sel, hints=HINTS),
            ),
            (
                "The panel's sentence in the band: shrunk to fit, unreadable",
                Overlay(title="Top shelf", boxes=sel, hints=(SENTENCE,)),
            ),
        ),
        (
            (
                "Labels kept on the image (render() places them)",
                Overlay(title="Top shelf", boxes=sel),
            ),
            (
                "A label drawn off the image, over the band",
                Overlay(
                    title="Top shelf",
                    boxes=tuple(Box(b.xyxy, "", b.selected) for b in sel),
                    layers=(Pill("food container", 520, 56, style.ITEM_BLUE, style.WHITE),),
                ),
            ),
        ),
        (
            (
                "Status: a dot and a word",
                Overlay(title="Top shelf", boxes=sel, layers=(Status(style.ERROR, "No depth"),)),
            ),
            (
                "Status by colour alone",
                Overlay(title="Top shelf", boxes=sel, layers=(Status(style.ERROR),)),
            ),
        ),
        (
            (
                "Progress in RammpUI's light blue",
                Overlay(title="Grab", boxes=sel, layers=(Bar(0.45, "Planning"),)),
            ),
            (
                "Progress in the selection's yellow",
                Overlay(title="Grab", boxes=sel, layers=(YellowBar(0.45, "Planning"),)),
            ),
        ),
    )


def do_dont(out: Path) -> Path:
    tile, gap, pair_gap, cap = 300, 16, 48, 64
    rows = [pairs()[i : i + 2] for i in range(0, len(pairs()), 2)]
    pw = 2 * tile + gap
    w = 28 * 2 + 2 * pw + pair_gap
    h = 24 + len(rows) * (cap + tile + 28)
    c = sheet(w, h)
    y = 24
    for row in rows:
        for j, ((do_text, do_ov), (dont_text, dont_ov)) in enumerate(row):
            x = 28 + j * (pw + pair_gap)
            for k, (word, ink, text, ov) in enumerate(
                (("Do", DO_INK, do_text, do_ov), ("Don't", DONT_INK, dont_text, dont_ov))
            ):
                xx = x + k * (tile + gap)
                ww = c.text(word, xx, y, 22, ink)[0]
                lines = wrap(c, text, 16, tile)
                for n, line in enumerate(lines):
                    c.text(line, xx if n else xx + ww + 8, y + 3 + n * 20, 16, NOTE)
                paste(c, frame(ov, tile), xx, y + cap - 12)
                if k:
                    c.round_rect(
                        xx - 2, y + cap - 14, xx + tile + 1, y + cap - 11 + tile, 6, DONT_INK, 2
                    )
        y += cap + tile + 28
    return write(c, out / "do_dont.png")


def wrap(c: Canvas, text: str, px: int, width: int) -> list[str]:
    lines, line = [], ""
    for word in text.split():
        trial = f"{line} {word}".strip()
        limit = width - (60 if not lines else 0)
        if c.text_size(trial, px)[0] > limit and line:
            lines.append(line)
            line = word
        else:
            line = trial
    return lines + [line]


# ---------------------------------------------------------------- fonts.png


def fonts(out: Path) -> Path:
    size, gap = 540, 32
    ov = Overlay(title="Top shelf", boxes=boxes(), hints=HINTS)
    spec = (
        ("Top shelf", style.TEXT_TITLE),
        ("< > item  ^ v row", style.TEXT_HINT),
        ("food container", style.TEXT_LABEL),
    )
    w = 28 * 2 + 2 * size + gap
    h = 24 + 48 + size + 24 + 3 * 52 + 24
    c = sheet(w, h)
    before = style.font_choice()
    try:
        for i, (key, name) in enumerate(
            (
                ("lexend", "Lexend SemiBold (default, RammpUI's)"),
                ("quicksand", "Quicksand Bold (selectable)"),
            )
        ):
            style.set_font(key)
            x = 28 + i * (size + gap)
            paste(c, frame(ov, size), x, 24 + 48)
            y = 24 + 48 + size + 24
            for text, px in spec:  # at the size a 720 px frame draws it
                c.text(f"{text}", x, y, px, INK)
                c.text(f"{px} px", x + size - 70, y + 10, 20, NOTE)
                y += 52
            style.set_font("lexend")  # the headings in one font
            c.text(name, x, 24, 26, INK)
    finally:
        style.set_font(before)
    return write(c, out / "fonts.png")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)
    made = [palette(args.out), components(args.out), do_dont(args.out), fonts(args.out)]
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
