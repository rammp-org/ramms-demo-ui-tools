"""Example 02, offline: two taps mark a box, resolved to SAM 3's best mask in it or to a depth cut,
on a drawn stand-in with synthetic masks, a synthetic aligned depth image and simulated taps drawn
as a fingertip, into examples/02_tap_two_corners/out/:

    two_corners.gif   9 s at 10 fps, half size: a box round the can (SAM 3's mask), then a third
                      tap starts a box round the apple, which SAM 3 was not asked for (a depth cut)
    two_corners.png   one full-size (720 x 720) frame: the apple's depth cut

    uv run --python 3.10 --with-editable . python examples/02_tap_two_corners/preview.py [--process]

The view is a fixed crop (a 1.5x zoom), so the taps go through a cropped layout. Every tap goes
the engine's way: frame point -> RammpUI event -> ros.tap_of -> feed.to_source. No ROS.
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
from ramms_ui_tools.taps import BoxPicker, Finger, Mask

OUT = Path(__file__).resolve().parent / "out"
FPS = 10.0
SCAN_S = 1.2
END_S = 9.0
CROP = (60, 90, 540, 360)  # held still while waiting for taps
# (time s, source point): the can's corners (a little loose), then the apple's
TAPS = (
    (2.0, (192.0, 133.0)),
    (3.4, (268.0, 236.0)),
    (5.4, (270.0, 282.0)),
    (6.8, (342.0, 343.0)),
)
STILL_S = 7.6
PALETTE = (0, 30, 50, 80)
BACK = (70, 74, 82)
APPLE = ((306, 318), 24)  # centre, radius: on the lower shelf, not in SAM 3's prompts


def scene(width=640, height=360):
    """(image, masks SAM 3 would send, depth in mm aligned to the image). The apple has depth but
    no mask: SAM 3 was not prompted for it."""
    img, boxes = stand_in(width, height)
    depth = np.full((height, width), 950.0, np.float32)  # the shelf's back
    for y in (232, 344):  # the shelf boards' front edges
        depth[y : y + 8, 30:610] = 700.0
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
        else:
            cv2.rectangle(m, (x0 + 4, y0 + 10), (x1 - 4, y1), 1, -1)
            cv2.rectangle(m, (x0, y0), (x1, y0 + 12), 1, -1)
        mb = m.astype(bool)
        _paint(img, m, rgb)
        xs = np.arange(width, dtype=np.float32)[None, :]
        bulge = 25.0 * (np.abs(xs - (x0 + x1) / 2) / max(w / 2, 1)) ** 2  # a rounded front
        depth[mb] = np.broadcast_to(640.0 + bulge, depth.shape)[mb]
        masks.append(Mask(mb, label=label, instance_id=f"{label}_{len(masks) + 1}", score=0.9))
    (cx, cy), r = APPLE
    m = np.zeros((height, width), np.uint8)
    cv2.circle(m, (cx, cy), r, 1, -1)
    cv2.ellipse(m, (cx + 3, cy - r - 4), (3, 7), 20, 0, 360, 1, -1)  # a stalk
    _paint(img, m, (200, 40, 45))
    yy, xx = np.mgrid[0:height, 0:width].astype(np.float32)
    d2 = ((xx - cx) ** 2 + (yy - cy) ** 2) / float(r * r)
    depth[m.astype(bool)] = (600.0 + 24.0 * np.sqrt(np.clip(d2, 0, 1)))[m.astype(bool)]
    noise = np.random.default_rng(3).normal(0.0, 2.0, depth.shape)
    depth = np.round(depth + noise).astype(np.uint16)
    depth[np.random.default_rng(4).random(depth.shape) < 0.02] = 0  # dropouts
    return img, masks, depth


def _paint(img, m, rgb):
    img[m.astype(bool)] = rgb
    edge = cv2.morphologyEx(m, cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8)).astype(bool)
    img[edge] = tuple(int(v * 0.6) for v in rgb)


def finger_at(t):
    for t_tap, xy in TAPS:
        if t_tap - 0.4 <= t < t_tap + 0.5:
            if t < t_tap:
                k = (t_tap - t) / 0.4
                return Finger((xy[0] + 30 * k, xy[1] + 50 * k), False, 1.0 - 0.6 * k)
            if t < t_tap + 0.2:
                return Finger(xy, True)
            k = (t - t_tap - 0.2) / 0.3
            return Finger((xy[0] + 12 * k, xy[1] + 20 * k), False, 1.0 - k)
    return None


class Script:
    def __init__(self, picker):
        self.picker = picker

    def __call__(self, now):
        if now < SCAN_S:
            return Overlay(
                scanning=(now % 1.2) / 1.2,
                scan_text="Finding objects",
                message="Hold still",
                crop=CROP,
            )
        f = finger_at(now)
        layers = self.picker.layers(now) + ((f,) if f else ())
        return Overlay(
            title="Box an object", message=self.picker.message(), crop=CROP, layers=layers
        )


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)

    img, masks, depth = scene()
    picker = BoxPicker(masks, depth, shape=img.shape[:2])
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
                lay = feed.layout
                fx, fy = lay.to_frame(xy)
                event = {
                    "type": "image_tapped",
                    "stream_id": OVERLAY_STREAM_ID,
                    "tap_point": [fx, fy],
                    "image_size": [lay.width, lay.height],
                }
                p = feed.to_source(*tap_of(event))
                state = picker.tap(p, t)
                found = f" -> {picker.how}: {picker.result.label}" if state == "box" else ""
                print(f"t {t:4.1f}  tap at source ({p[0]:.0f}, {p[1]:.0f}): {state}{found}")
            feed.tick()
            if still is None and t >= STILL_S:
                still = frames[-1]
        ov = Script(picker)(STILL_S)
        ms = time_frames(lambda: renderer.render(img, ov, bgr=False, aspect=1.0, height=720))
        mode = "in-process" if renderer.in_process else "worker process"

    made = [
        write_gif(frames, args.out / "two_corners.gif", fps=FPS, scale=0.5, palette=PALETTE),
        write_png(still, args.out / "two_corners.png"),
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
