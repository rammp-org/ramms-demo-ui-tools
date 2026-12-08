"""Example 00, offline: the overlay feed as a canvas, rendered on a drawn stand-in camera image
through the same Feed an engine uses, into examples/00_canvas/out/:

    canvas.gif   6 s at 12 fps, half size: a scan, then boxes with a digital pan following the
                 selection, then a hold-to-exit countdown
    canvas.png   one full-size (720 x 720) frame of the middle part

    uv run --python 3.10 --with-editable . python examples/00_canvas/preview.py [--process]
        [--screenshot rammpui.png]

--process draws in a worker process (ProcessRenderer), as an engine should; the pixels are the
same. --screenshot pastes the PNG frame into a RammpUI screenshot (1080 x 1920 portrait) as
in_rammpui.png. No ROS.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from pathlib import Path

from ramms_ui_tools import (
    Z_BANDS,
    Box,
    Countdown,
    CropTween,
    Feed,
    Overlay,
    crop,
    font_name,
    make_renderer,
    style,
)
from ramms_ui_tools.preview import in_rammpui, stand_in, time_frames, write_gif, write_png

OUT = Path(__file__).resolve().parent / "out"
FPS = 12.0  # the preview's rate (the robot's feed runs at 24 Hz)
SCAN_S, PICK_S, EXIT_S = 1.5, 3.0, 1.5
HINTS = ("< > item", "hold > to exit")


@dataclass(frozen=True)
class CameraTag:
    """A layer: a pill at the right of the title band naming the camera, 28 px (TEXT_MIN) white
    on the backdrop colour (not blue: blue means something to choose). Above the bands
    (z > Z_BANDS) so it draws on the band; a plain frozen dataclass, so it pickles to a worker."""

    text: str = "wrist camera"
    z: float = Z_BANDS + 1

    def draw(self, canvas, layout) -> None:
        if not layout.title_h:
            return
        px = canvas.px(style.TEXT_MIN)  # the smallest text the guide allows
        w, h = canvas.text_size(self.text, px)
        pw, ph = w + 2 * canvas.px(14), h + 2 * canvas.px(5)
        x = canvas.w - canvas.px(20) - pw
        y = (layout.title_h - ph) / 2
        canvas.pill(self.text, x, y, px, style.ROLE_BACKDROP, style.ROLE_TEXT, pad=(14, 5))


class Script:
    """The overlay as a function of time: what an engine's loop would set as things happen."""

    def __init__(self, boxes, width, height):
        self.boxes = boxes[:4]  # the top shelf
        self.w, self.h = width, height
        self.tween = CropTween(0.25, lead=1.0 / FPS)

    def __call__(self, t: float) -> Overlay:
        tag = (CameraTag(),)
        if t < SCAN_S:
            return Overlay(
                scanning=(t % 1.5) / 1.5,
                scan_text="Looking at the shelf",
                message="Hold still",
                layers=tag,
            )
        k = min(int((t - SCAN_S) / (PICK_S / len(self.boxes))), len(self.boxes) - 1)
        boxes = tuple(Box(b, label, i == k) for i, (b, label) in enumerate(self.boxes))
        xyxys = [b for b, _ in self.boxes]
        target = crop(xyxys, xyxys[k], self.w, self.h, max_zoom=2.0, margin=0.04)
        pan = self.tween.at(target, (0, 0, self.w, self.h), "stand-in", t)
        if t < SCAN_S + PICK_S:
            return Overlay(title="Pick an item", boxes=boxes, hints=HINTS, crop=pan, layers=tag)
        fraction = (t - SCAN_S - PICK_S) / EXIT_S
        return Overlay(
            title="Pick an item",
            boxes=boxes,
            countdown=Countdown(fraction, "Hold > to exit"),
            crop=pan,
            layers=tag,
        )


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--screenshot", type=Path, help="a RammpUI screenshot to paste a frame into")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)

    img, boxes = stand_in(640, 360)
    frames = []
    now = [0.0]
    with make_renderer(process=args.process) as renderer:
        # the engine's wiring, offline: publish appends, the clock is the preview's
        feed = Feed(frames.append, aspect=1.0, height=720, renderer=renderer, clock=lambda: now[0])
        feed.set_source((img, False))
        feed.set_overlay(Script(boxes, 640, 360))
        n = int((SCAN_S + PICK_S + EXIT_S) * FPS)
        for i in range(n):
            now[0] = i / FPS
            feed.tick()
        still = frames[int((SCAN_S + 1.2) * FPS)]
        ov = Script(boxes, 640, 360)(SCAN_S + 1.2)
        ms = time_frames(lambda: renderer.render(img, ov, bgr=False, aspect=1.0, height=720))
        mode = "in-process" if renderer.in_process else "worker process"

    made = [
        write_gif(frames, args.out / "canvas.gif", fps=FPS, scale=0.5),
        write_png(still, args.out / "canvas.png"),
    ]
    if args.screenshot:
        p = in_rammpui(still, args.screenshot, args.out / "in_rammpui.png")
        made += [p] if p else []
    print(
        f"{len(frames)} frames, 720 x 720, font {font_name()}; one frame {mode}: "
        f"median {ms[0]:.1f}, p95 {ms[1]:.1f}, max {ms[2]:.1f} ms"
    )
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
