"""Example 01, offline: tap the feed to pick a mask, on a drawn stand-in with synthetic masks (as
SAM 3 would send them) and simulated taps drawn as a fingertip, into examples/01_tap_pick_mask/out/:

    tap_pick.gif   8.4 s at 10 fps, half size: the detect's scan, then four taps: a can (on it),
                   the shelf's back (nothing there), just beside the bowl (near it), a container
    tap_pick.png   one full-size (720 x 720) frame: the bowl picked by a tap just beside it

    uv run --python 3.10 --with-editable . python examples/01_tap_pick_mask/preview.py [--process]

Every tap goes the engine's way: a frame point (where the finger is on our frame) becomes a
RammpUI event dict, ros.tap_of() reads it and feed.to_source() maps it back to source pixels
through the last published frame's layout. --process draws in a worker process. No ROS.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Feed, Overlay, font_name, make_renderer
from ramms_ui_tools.preview import stand_in, time_frames, write_gif, write_png
from ramms_ui_tools.ros import OVERLAY_STREAM_ID, tap_of
from ramms_ui_tools.taps import Finger, Mask, MaskPicker, source_radius

OUT = Path(__file__).resolve().parent / "out"
FPS = 10.0
SCAN_S = 1.4  # the detect (SAM 3 takes 0.4 to 0.9 s on the Orin, plus a frame)
END_S = 8.4
# the simulated taps: (time s, source point). Can, shelf back, just right of the bowl, container.
TAPS = ((2.2, (232.0, 196.0)), (3.8, (575.0, 70.0)), (5.4, (243.0, 312.0)), (7.0, (330.0, 160.0)))
STILL_S = 5.65
PALETTE = (0, 26, 57, 80)  # GIF palette frames: the scan, then each pick (their yellow tints)
BACK = (70, 74, 82)  # the stand-in's shelf back


def scene(width=640, height=360):
    """The stand-in with its objects redrawn as shapes, and their masks (what SAM 3 would send:
    one per object, source-sized, labelled)."""
    img, boxes = stand_in(width, height)
    masks = []
    for (x0, y0, x1, y1), label in boxes:
        x0, y0, x1, y1 = int(x0), int(y0), int(x1), int(y1)
        rgb = tuple(int(v) for v in img[(y0 + y1) // 2, (x0 + x1) // 2])
        img[y0 - 3 : y1 + 4, x0 - 3 : x1 + 4] = BACK
        m = np.zeros((height, width), np.uint8)
        w, h = x1 - x0, y1 - y0
        if label == "can":
            cv2.rectangle(m, (x0, y0 + 8), (x1, y1 - 8), 1, -1)
            for yc in (y0 + 8, y1 - 8):
                cv2.ellipse(m, ((x0 + x1) // 2, yc), (w // 2, 8), 0, 0, 360, 1, -1)
        elif label == "cup":
            pts = [(x0, y0), (x1, y0), (x1 - w // 6, y1), (x0 + w // 6, y1)]
            cv2.fillConvexPoly(m, np.array(pts, np.int32), 1)
        elif label == "bowl":
            cv2.ellipse(m, ((x0 + x1) // 2, y0 + h // 3), (w // 2, h * 2 // 3), 0, 0, 180, 1, -1)
        else:  # a container: a tub with a lid
            cv2.rectangle(m, (x0 + 4, y0 + 10), (x1 - 4, y1), 1, -1)
            cv2.rectangle(m, (x0, y0), (x1, y0 + 12), 1, -1)
        mb = m.astype(bool)
        img[mb] = rgb
        edge = cv2.morphologyEx(m, cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8)).astype(bool)
        img[edge] = tuple(int(v * 0.6) for v in rgb)
        masks.append(Mask(mb, label=label, instance_id=f"{label}_{len(masks) + 1}", score=0.9))
    return img, masks


def finger_at(t):
    """The simulated finger at time t: a Finger layer, or None."""
    for t_tap, xy in TAPS:
        if t_tap - 0.4 <= t < t_tap + 0.5:
            if t < t_tap:  # coming in from the lower right
                k = (t_tap - t) / 0.4
                return Finger((xy[0] + 30 * k, xy[1] + 50 * k), False, 1.0 - 0.6 * k)
            if t < t_tap + 0.2:
                return Finger(xy, True)
            k = (t - t_tap - 0.2) / 0.3
            return Finger((xy[0] + 12 * k, xy[1] + 20 * k), False, 1.0 - k)
    return None


class Script:
    """The engine's overlay function: the scan while SAM 3 runs, then the picker's layers. The
    finger is the preview's own."""

    def __init__(self, picker):
        self.picker = picker

    def __call__(self, now):
        if now < SCAN_S:
            return Overlay(
                scanning=(now % 1.4) / 1.4, scan_text="Finding objects", message="Hold still"
            )
        f = finger_at(now)
        layers = self.picker.layers(now) + ((f,) if f else ())
        return Overlay(title="Tap to pick", message=self.picker.message(), layers=layers)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)

    img, masks = scene()
    picker = MaskPicker(masks)
    frames, now = [], [0.0]
    pending = list(TAPS)
    still = None
    with make_renderer(process=args.process) as renderer:
        feed = Feed(frames.append, aspect=1.0, height=720, renderer=renderer, clock=lambda: now[0])
        feed.set_source((img, False))
        feed.set_overlay(Script(picker))
        for i in range(int(END_S * FPS)):
            now[0] = t = i / FPS
            while pending and pending[0][0] <= t:
                _, xy = pending.pop(0)
                # the finger lands on our frame; RammpUI sends the point in the frame's pixels
                fx, fy = feed.layout.to_frame(xy)
                lay = feed.layout
                event = {
                    "type": "image_tapped",
                    "stream_id": OVERLAY_STREAM_ID,
                    "tap_point": [fx, fy],
                    "image_size": [lay.width, lay.height],
                }
                p = feed.to_source(*tap_of(event))
                pick = picker.tap(p, t, source_radius(lay))
                print(f"t {t:4.1f}  tap at source ({p[0]:.0f}, {p[1]:.0f}): {pick}")
            feed.tick()
            if still is None and t >= STILL_S:
                still = frames[-1]
        ov = Script(picker)(STILL_S)
        ms = time_frames(lambda: renderer.render(img, ov, bgr=False, aspect=1.0, height=720))
        mode = "in-process" if renderer.in_process else "worker process"

    made = [
        write_gif(frames, args.out / "tap_pick.gif", fps=FPS, scale=0.5, palette=PALETTE),
        write_png(still, args.out / "tap_pick.png"),
    ]
    print(
        f"{len(frames)} frames, font {font_name()}; one frame {mode}: "
        f"median {ms[0]:.1f}, p95 {ms[1]:.1f}, max {ms[2]:.1f} ms"
    )
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
