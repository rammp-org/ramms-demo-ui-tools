"""Example 11, offline: gold sparkles on the edges the scan line passes, into
examples/11_scan_sparkles/out/:

    sweep.gif          two sweeps over the drawn shelf (the package's stand-in scene)
    microwave.gif      two sweeps looking into example 06's microwave (a shaded scene)
    moving.gif         example 06's look-in move (the camera eases from the chair's view to the
                       look-in pose) with the scan on: the sparkles ride the edges, no jitter
    states.png         one frame four ways (half size): the scan line alone; with sparkles;
                       density 0.5 at low quality; reduced motion (a still glow, no particles)
    scan_sparkles.png  one full-size (720 x 720) frame looking into the microwave

    uv run --python 3.10 --with-editable . python examples/11_scan_sparkles/preview.py
        [--process] [--out DIR] [--bench]

It also prints the jitter: how far a sparkle moves between frames of a still camera with sensor
noise. --bench times the frame with and without the effect at 720, in this process and in a
worker (ProcessRenderer), idle and with a busy Python thread (docs/performance.md's `full`
load), on eight frames of fresh sensor noise in turn (a new camera frame every time). The
microwave scene is example 06's, loaded from its preview.py. No ROS.
"""

from __future__ import annotations

import argparse
import importlib.util
import sys
import threading
import time
from pathlib import Path

import numpy as np

from ramms_ui_tools import Overlay, make_renderer, style
from ramms_ui_tools.preview import stand_in, time_frames, write_gif, write_png
from ramms_ui_tools.sparkles import ScanSparkles

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
FPS = 10.0
SCAN_S = 1.5  # one sweep (SCAN_PERIOD_S in the fridge feed)
GIF_H = 360  # the GIFs are drawn at half size (the effect scales with the frame)
NOISE = 2.5  # the live feed's sensor noise, grey levels (sigma)


def microwave_scene():
    """Example 06's preview module: its microwave world, camera windows and shoot()."""
    path = HERE.parent / "06_microwave_peer" / "preview.py"
    spec = importlib.util.spec_from_file_location("microwave_peer_preview", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def live(img: np.ndarray, k: int) -> np.ndarray:
    """`img` as camera frame number k: its own sensor noise (deterministic per k)."""
    rng = np.random.default_rng(1000 + k)
    noise = rng.normal(0.0, NOISE, img.shape[:2])[..., None]
    return np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)


def phase_at(t: float) -> float:
    return (t % SCAN_S) / SCAN_S


def overlay(t: float, title: str, fx=True) -> Overlay:
    return Overlay(title=title, scanning=phase_at(t), scan_sparkles=fx)


def keep_colours():
    """The effect's colours, for the GIF palette: gold, white and gold half way to white."""
    gold, white = style.ROLE_SCAN, style.WHITE
    return (gold, white, tuple((g + w) // 2 for g, w in zip(gold, white, strict=True)))


def clips(renderer, mw):
    n = int(round(2 * SCAN_S * FPS))
    shelf, _ = stand_in()
    sweep = [
        renderer.render(shelf, overlay(k / FPS, "Looking at the shelf"), **_size(GIF_H))
        for k in range(n)
    ]
    world = mw.world()
    micro = []
    for k in range(n):
        t = k / FPS
        img = mw.shoot(world, mw.LOOK, steam=None)
        micro.append(renderer.render(img, overlay(t, "Looking inside"), **_size(GIF_H)))
    move_s, hold_s = 2.4, 0.4  # example 06's look-in move, then a moment at the pose
    m = int(round((move_s + hold_s) * FPS))
    moving = []
    for k in range(m):
        t = k / FPS
        win = mw.window(mw.FAR, mw.LOOK, min(t / move_s, 1.0))
        img = mw.shoot(world, win)
        moving.append(renderer.render(img, overlay(t, "Looking inside"), **_size(GIF_H)))
    return sweep, micro, moving


def stills(renderer, mw):
    img = mw.shoot(mw.world(), mw.LOOK, steam=1.3)
    t = 0.66 * SCAN_S
    ways = (
        Overlay(title="Scan line alone", scanning=phase_at(t)),
        overlay(t, "Sparkles"),
        overlay(t, "Fewer, low quality", ScanSparkles(density=0.5, quality="low")),
        overlay(t, "Reduced motion", ScanSparkles(reduced_motion=True)),
    )
    tiles = [renderer.render(img, ov, **_size(360)) for ov in ways]
    big = renderer.render(img, overlay(t, "Looking inside"), **_size(720))
    return np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])]), big


def jitter(mw, frames: int = 12) -> str:
    """How far (px at 720) a sparkle moves between frames of a still camera with sensor noise:
    every sparkle alive at 20 phases across a sweep, matched by its cell to the next frame's."""
    from ramms_ui_tools import layout_for, render
    from ramms_ui_tools.sparkles import edge_maps, sparkle_sites

    base = mw.shoot(mw.world(), mw.LOOK)
    lay = layout_for(base.shape, Overlay(), aspect=1.0, height=720)
    x0, y0, x1, y1 = lay.shown
    moves, prev = [], None
    for k in range(frames):
        frame = render(live(base, k), Overlay(), bgr=False, aspect=1.0, height=720)
        edges, _, pull = edge_maps(frame[y0:y1, x0:x1], False, 200)
        pts = {}
        for phase in np.arange(20) / 20.0:
            sp = sparkle_sites(edges, x1 - x0, y1 - y0, phase, pull=pull)
            if sp is not None:
                pts.update(
                    {c: (x, y) for c, x, y in zip(sp.cell.tolist(), sp.x, sp.y, strict=True)}
                )
        if prev is not None:
            moves += [
                np.hypot(x - prev[c][0], y - prev[c][1]) for c, (x, y) in pts.items() if c in prev
            ]
        prev = pts
    m = np.array(moves)
    return f"median {np.median(m):.2f}, p95 {np.percentile(m, 95):.2f}, max {m.max():.2f} px at 720"


def _size(h: int) -> dict:
    return {"bgr": False, "aspect": 1.0, "height": h}


# ---------------------------------------------------------------- --bench


def _busy(stop: threading.Event) -> None:
    x = 0
    while not stop.is_set():
        for i in range(200):
            x += i * i


def bench(mw) -> None:
    still = mw.shoot(mw.world(), mw.LOOK, steam=1.3)
    imgs = [live(still, k) for k in range(8)]  # a new camera frame every time, as on the robot
    cells = []
    for name, process in (("in-process", False), ("worker", True)):
        with make_renderer(process=process) as r:
            for load in ("idle", "busy"):
                stop = threading.Event()
                th = threading.Thread(target=_busy, args=(stop,), daemon=True)
                if load == "busy":
                    th.start()
                    time.sleep(0.05)
                row = []
                for fx in (False, True):
                    k = [0]

                    def one(fx=fx, k=k):
                        k[0] += 1
                        img = imgs[k[0] % len(imgs)]
                        r.render(img, overlay(k[0] / 24.0, "Looking inside", fx), **_size(720))

                    row.append(time_frames(one, n=120, warmup=10))
                stop.set()
                if th.is_alive():
                    th.join()
                cells.append((name, load, *row))
    print("budget at 24 Hz: 41.7 ms per frame. median / p95 / max ms at 720:")
    print(f"{'renderer':12}{'load':6}{'scan line':>24}{'+ sparkles':>24}{'effect (median)':>18}")
    for name, load, off, on in cells:
        f = "{:6.2f} /{:6.2f} /{:6.2f}"
        print(
            f"{name:12}{load:6}{f.format(*off):>24}{f.format(*on):>24}{on[0] - off[0]:>+15.2f} ms"
        )


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--bench", action="store_true", help="time the effect (no images written)")
    args = ap.parse_args(argv)
    mw = microwave_scene()
    if args.bench:
        bench(mw)
        return 0

    with make_renderer(process=args.process) as renderer:
        sweep, micro, moving = clips(renderer, mw)
        states, big = stills(renderer, mw)
    keep = keep_colours()

    def pal(frames):  # the GIF's one palette from frames across the clip
        return tuple(range(0, len(frames), max(1, len(frames) // 4)))

    made = [
        write_gif(sweep, args.out / "sweep.gif", fps=FPS, palette=pal(sweep), keep=keep),
        write_gif(micro, args.out / "microwave.gif", fps=FPS, palette=pal(micro), keep=keep),
        write_gif(moving, args.out / "moving.gif", fps=FPS, palette=pal(moving), keep=keep),
        write_png(states, args.out / "states.png"),
        write_png(big, args.out / "scan_sparkles.png"),
    ]
    print(f"jitter on a still camera with sensor noise: {jitter(mw)}")
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
