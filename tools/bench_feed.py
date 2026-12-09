"""The whole feed under a busy engine, three ways, without ROS: a fake camera (the drawn shelf,
640 x 400, fresh noise per frame) at 30 Hz, the feed at 24 Hz, 720 x 720 frames.

    in-process    Feed + InProcessRenderer: everything in the engine's process (the old default)
    worker        Feed + ProcessRenderer: drawn in a worker; the camera callback, the feed thread,
                  decode / encode / publish still in the engine's process
    feed process  FeedProcess + FakeTransport: camera, feed, drawing and publishing in their own
                  process; the engine only sends the overlay when it changes

Scenes: "sparkles" (the scan line with scan sparkles, animated) and "boxes" (four boxes with
labels, title, hints: the choosing frame). Load: "idle", or "busy" (one Python thread in the
engine's process that never sleeps, as tools/bench_gil.py's `full`).

Per cell: the published rate (Hz), the frame time in the process that draws (decode to publish;
median / p95 ms), the latency from capture to publish (median / p95 ms), and the engine's cost:
how much of the busy thread's work the feed takes away (its loop rate against the same thread
with no feed), and for the feed process what one set_overlay costs in the engine.

    uv run --python 3.10 --with-editable . python tools/bench_feed.py [--seconds 6]
"""

from __future__ import annotations

import argparse
import platform
import sys
import threading
import time

import cv2
import numpy as np

from ramms_ui_tools import Box, Feed, InProcessRenderer, Overlay, ProcessRenderer
from ramms_ui_tools.feedproc import FakeCamera, FakeTransport, FeedProcess, Scanning
from ramms_ui_tools.malloc import tune_malloc

SQ = {"aspect": 1.0, "height": 720}
CAMERA = FakeCamera(640, 400)


def overlay_for(scene: str, t0: float):
    if scene == "sparkles":
        return Scanning(Overlay(scan_text="Looking inside", scan_sparkles=True), 1.5, t0)
    boxes = tuple(
        Box((60 + 140 * i, 120 + 10 * i, 160 + 140 * i, 300), "food container", i == 1)
        for i in range(4)
    )
    return Overlay(title="Pick an item", boxes=boxes, hints=("< > item", "^ v row", "hold: exit"))


class Busy:
    """A Python thread that never sleeps; counts its loops (the engine's work)."""

    def __init__(self):
        self.n = 0
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self._stop.is_set():
            for i in range(100):
                self.n += i & 1

    def __enter__(self):
        self._th.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._th.join()


def busy_rate(seconds: float) -> float:
    with Busy() as b:
        time.sleep(seconds)
    return b.n / seconds


def summary(times_ms, published, seconds):
    t = np.array([p[0] for p in published])
    lat = np.array([1000.0 * p[1] for p in published])
    rate = (len(t) - 1) / (t[-1] - t[0]) if len(t) > 2 else 0.0
    ft = np.array(times_ms) if len(times_ms) else np.zeros(1)
    return rate, np.median(ft), np.percentile(ft, 95), np.median(lat), np.percentile(lat, 95)


def run_in_engine(renderer, scene, load, seconds):
    """Feed in this process; the fake camera's thread in this process too (an rclpy callback)."""
    published = []

    def publish(msg):
        frame, stamp = msg
        now = time.monotonic()
        published.append((now, now - stamp))

    feed = Feed(
        publish,
        hz=24.0,
        renderer=renderer,
        decode=lambda s: (s[0], False),
        encode=lambda f, bgr, s: (f, s[1]),
        log=lambda m: None,
        keep=100000,
        **SQ,
    )
    ov = overlay_for(scene, time.monotonic())
    feed.set_overlay(ov.at if hasattr(ov, "at") else ov)
    stop = threading.Event()

    def camera():
        due = time.monotonic()
        for img in CAMERA.frames():
            due += 1.0 / 30.0
            if stop.wait(max(0.0, due - time.monotonic())):
                return
            feed.set_source((img, time.monotonic()))

    cam = threading.Thread(target=camera, daemon=True)
    cam.start()
    feed.start()
    time.sleep(1.0)  # warm up (first frames, caches)
    published.clear()
    for q in feed.stage_s.values():
        q.clear()
    busy = Busy() if load == "busy" else None
    if busy:
        busy.__enter__()
    time.sleep(seconds)
    n = busy.n if busy else 0
    if busy:
        busy.__exit__()
    feed.stop()
    stop.set()
    cam.join()
    times = [1000.0 * v for v in feed.stage_s["total"]]
    return (*summary(times, published, seconds), n / seconds, None)


def run_feed_process(fp, scene, load, seconds):
    fp.begin(bytes(range(1, 17)), overlay_for(scene, time.monotonic()))
    time.sleep(1.0)
    before = len(fp.stats()["transport"]["published"])
    busy = Busy() if load == "busy" else None
    if busy:
        busy.__enter__()
    t0 = time.monotonic()
    # what the engine does: send a changed overlay now and then (here: 5 times a second)
    costs = []
    while time.monotonic() - t0 < seconds:
        ov = overlay_for(scene, t0)
        t = time.perf_counter()
        fp.set_overlay(ov)
        costs.append(1000.0 * (time.perf_counter() - t))
        time.sleep(0.2)
    n = busy.n if busy else 0
    if busy:
        busy.__exit__()
    st = fp.stats(timeout_s=10.0)
    fp.end()
    published = st["transport"]["published"][before:]
    k = len(published)
    times = st["samples_ms"]["total"][-k:] if k else []
    return (*summary(times, published, seconds), n / seconds, float(np.median(costs)))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seconds", type=float, default=6.0)
    args = ap.parse_args(argv)
    tune_malloc()
    print(
        f"{platform.system()} {platform.machine()}, Python {platform.python_version()}, "
        f"OpenCV {cv2.__version__}; camera 640 x 400 at 30 Hz, feed 24 Hz, 720 x 720, "
        f"{args.seconds:g} s per cell",
        flush=True,
    )
    alone = busy_rate(3.0)
    print(f"busy thread alone: {alone / 1e6:.2f} M loops/s", flush=True)
    head = (
        f"{'mode':13}{'scene':9}{'load':6}{'Hz':>6}{'frame med/p95 ms':>18}"
        f"{'latency med/p95 ms':>20}{'engine thread kept':>20}{'set_overlay ms':>16}"
    )
    print(head, flush=True)

    def row(mode, scene, load, r):
        rate, fm, fp95, lm, lp95, loops, cost = r
        kept = f"{100.0 * loops / alone:.0f} %" if load == "busy" else "-"
        c = f"{cost:.3f}" if cost is not None else "-"
        print(
            f"{mode:13}{scene:9}{load:6}{rate:6.1f}{fm:9.1f} /{fp95:6.1f}"
            f"{lm:11.1f} /{lp95:6.1f}{kept:>20}{c:>16}",
            flush=True,
        )

    for scene in ("sparkles", "boxes"):
        for load in ("idle", "busy"):
            row(
                "in-process",
                scene,
                load,
                run_in_engine(InProcessRenderer(), scene, load, args.seconds),
            )
            with ProcessRenderer() as worker:
                row("worker", scene, load, run_in_engine(worker, scene, load, args.seconds))
    with FeedProcess(FakeTransport(CAMERA, hz=30.0), hz=24.0, **SQ) as fp:
        for scene in ("sparkles", "boxes"):
            for load in ("idle", "busy"):
                row("feed process", scene, load, run_feed_process(fp, scene, load, args.seconds))
    return 0


if __name__ == "__main__":
    sys.exit(main())
