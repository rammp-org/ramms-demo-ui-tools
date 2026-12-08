"""Renders docs/img/showcase.png, the README's contact sheet: one still from each example 00 to 05
in a 3 x 2 grid, each captioned. The stills are the examples' own preview PNGs (examples/*/out/),
so rerun the previews first when the look changes:

    uv run --python 3.10 --with-editable . python tools/render_showcase.py [--out docs/img]

No ROS. The page colour is render_style_guide's (chrome only, not a UI colour).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Canvas, style

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "img"
sys.path.insert(0, str(ROOT / "tools"))
from render_style_guide import BG, INK, NOTE  # noqa: E402  (the sheets' shared chrome)

STILLS = (  # (example directory, still, caption, a few words on what it shows)
    ("00_canvas", "canvas.png", "00 The feed as a canvas", "bands, boxes, a pan, hints"),
    ("01_tap_pick_mask", "tap_pick.png", "01 Tap to pick a mask", "a tap picks SAM 3's mask"),
    ("02_tap_two_corners", "two_corners.png", "02 Tap two corners", "two taps box an object"),
    ("03_loading_bars", "loading.png", "03 Loading bars", "steps, a wait pill, a bar"),
    ("04_bounding_boxes", "boxes.png", "04 Bounding boxes", "3D boxes on a moving camera"),
    ("05_control_guides", "control_guides.png", "05 Control guides", "who has the stick, and how"),
)
TILE, GAP, MARGIN, CAPTION = 360, 24, 28, 64  # px of the sheet


def showcase(out: Path, examples: Path = ROOT / "examples") -> Path:
    cols, rows = 3, (len(STILLS) + 2) // 3
    w = 2 * MARGIN + cols * TILE + (cols - 1) * GAP
    h = 2 * MARGIN + rows * (CAPTION + TILE) + (rows - 1) * GAP
    sheet = np.empty((h, w, 3), np.uint8)
    sheet[:] = BG
    c = Canvas(sheet, bgr=False)
    for i, (folder, name, caption, note) in enumerate(STILLS):
        x = MARGIN + (i % cols) * (TILE + GAP)
        y = MARGIN + (i // cols) * (CAPTION + TILE + GAP)
        c.text(caption, x, y, 26, INK)
        c.text(note, x, y + 32, 20, NOTE)
        still = cv2.imread(str(examples / folder / "out" / name), cv2.IMREAD_COLOR)
        if still is None:
            raise FileNotFoundError(f"{folder}/out/{name}: run the example's preview.py first")
        still = cv2.resize(still[..., ::-1], (TILE, TILE), interpolation=cv2.INTER_AREA)
        sheet[y + CAPTION : y + CAPTION + TILE, x : x + TILE] = still
    out.mkdir(parents=True, exist_ok=True)
    path = out / "showcase.png"
    cv2.imwrite(str(path), sheet[..., ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 9])
    return path


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)
    p = showcase(args.out)
    print(f"{p}  {p.stat().st_size / 1024:.0f} kB, font {style.font_name()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
