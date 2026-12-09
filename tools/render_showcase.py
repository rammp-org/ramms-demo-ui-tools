"""Renders the README's two contact sheets, one captioned still per example:

    docs/img/showcase.png        the building blocks, 00 to 05, in a 3 x 2 grid
    docs/img/showcase_tasks.png  the task examples, 06 to 10, 3 then 2 (centred)
    docs/img/showcase_more.png   11 to 13: the scan finish, the robot's model, where to park

The stills are the examples' own preview PNGs (examples/*/out/; a tile cut from a sheet of
states where the example has no single still), so rerun the previews first when the look changes:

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

# (example directory, still, the part of it to show (x0, y0, x1, y1) or None for all, caption,
# a few words on what it shows)
BLOCKS = (
    ("00_canvas", "canvas.png", None, "00 The feed as a canvas", "bands, boxes, a pan, hints"),
    ("01_tap_pick_mask", "tap_pick.png", None, "01 Tap to pick a mask", "a tap picks SAM 3's mask"),
    ("02_tap_two_corners", "two_corners.png", None, "02 Tap two corners", "two taps box an object"),
    ("03_loading_bars", "loading.png", None, "03 Loading bars", "steps, a wait pill, a bar"),
    ("04_bounding_boxes", "boxes.png", None, "04 Bounding boxes", "3D boxes on a moving camera"),
    (
        "05_control_guides",
        "control_guides.png",
        None,
        "05 Control guides",
        "who has the stick, and how",
    ),
)
TASKS = (
    (
        "06_microwave_peer",
        "microwave_peer.png",
        None,
        "06 Microwave peer",
        "a dim cavity lifted, then choose",
    ),
    ("07_feeding", "feeding.png", (0, 0, 360, 360), "07 Feeding", "pick a bite, then it comes"),
    ("08_drinking", "drinking.png", (360, 360, 720, 720), "08 Drinking", "the sip, back in 4 s"),
    ("09_table_place", "table_place.png", None, "09 Where on the table", "a tap, checked in words"),
    (
        "10_drive_to_spot",
        "drive_to_spot.png",
        None,
        "10 Drive to a spot",
        "where to park, in words",
    ),
)
MORE = (
    ("11_scan_sparkles", "scan_sparkles.png", None, "11 Scan sparkles", "gold glints on edges"),
    ("12_robot_model", "robot_model.png", None, "12 What the robot thinks", "its model on camera"),
    ("13_placement_zone", "floorbox.png", None, "13 Where to park", "a box sized from data"),
)
STILLS = BLOCKS + TASKS + MORE
TILE, GAP, MARGIN, CAPTION = 360, 24, 28, 64  # px of the sheet


def sheet(stills, out: Path, name: str, examples: Path = ROOT / "examples") -> Path:
    """`stills` captioned in rows of three; a shorter last row is centred."""
    cols, rows = 3, (len(stills) + 2) // 3
    w = 2 * MARGIN + cols * TILE + (cols - 1) * GAP
    h = 2 * MARGIN + rows * (CAPTION + TILE) + (rows - 1) * GAP
    page = np.empty((h, w, 3), np.uint8)
    page[:] = BG
    c = Canvas(page, bgr=False)
    for i, (folder, file, part, caption, note) in enumerate(stills):
        row, col = divmod(i, cols)
        in_row = min(cols, len(stills) - row * cols)
        x = MARGIN + col * (TILE + GAP) + (cols - in_row) * (TILE + GAP) // 2
        y = MARGIN + row * (CAPTION + TILE + GAP)
        c.text(caption, x, y, 26, INK)
        c.text(note, x, y + 32, 20, NOTE)
        still = cv2.imread(str(examples / folder / "out" / file), cv2.IMREAD_COLOR)
        if still is None:
            raise FileNotFoundError(f"{folder}/out/{file}: run the example's preview.py first")
        if part is not None:
            x0, y0, x1, y1 = part
            still = still[y0:y1, x0:x1]
        still = cv2.resize(still[..., ::-1], (TILE, TILE), interpolation=cv2.INTER_AREA)
        page[y + CAPTION : y + CAPTION + TILE, x : x + TILE] = still
    out.mkdir(parents=True, exist_ok=True)
    path = out / name
    cv2.imwrite(str(path), page[..., ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 9])
    return path


def showcase(out: Path, examples: Path = ROOT / "examples") -> list[Path]:
    return [
        sheet(BLOCKS, out, "showcase.png", examples),
        sheet(TASKS, out, "showcase_tasks.png", examples),
        sheet(MORE, out, "showcase_more.png", examples),
    ]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)
    for p in showcase(args.out):
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB, font {style.font_name()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
