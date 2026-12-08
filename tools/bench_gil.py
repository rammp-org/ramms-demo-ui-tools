"""render() under GIL contention: how long one 720 x 720 frame takes when another Python thread is
busy, drawn several ways.

    busy    none: nothing else running; duty: a thread computing 3 ms then sleeping 7 ms (30%,
            like an executor handling callbacks); full: a thread always computing
    as-is   render() in this thread, sys.setswitchinterval 5 ms (Python's default)
    sw0.5   render() in this thread, sys.setswitchinterval 0.5 ms
    worker  ProcessRenderer: render() in a worker process (shared memory for the frames)
    w+sw    the worker, with sys.setswitchinterval 0.5 ms in this process
    floor   one native call alone (a 640 x 360 -> 720 x 564 cv2.resize): the least any frame
            drawn in this process can cost under that load

Prints median/p95/max ms per cell. Run (from the repo root):

    uv run --python 3.10 --with-editable . python tools/bench_gil.py
"""

from __future__ import annotations

import platform
import sys
import threading
import time

import cv2
import numpy as np

from ramms_ui_tools import Box, Overlay, ProcessRenderer, render
from ramms_ui_tools.preview import time_frames

N = 120


def scene():
    rng = np.random.default_rng(0)
    src = rng.integers(30, 90, (400, 640, 3)).astype(np.uint8)
    boxes = tuple(
        Box(
            (60 + 140 * i, 120 + 10 * i, 160 + 140 * i, 300),
            "food container" if i % 2 else "cup",
            i == 1,
        )
        for i in range(4)
    )
    ov = Overlay(
        boxes=boxes,
        title="Row 1 of 2",
        hints=("< > item", "^ v row", "hold at an end to exit"),
        crop=(40, 60, 600, 380),
    )
    return src, ov


def busy(kind: str, stop: threading.Event) -> None:
    x = 0
    while not stop.is_set():
        t = time.perf_counter()
        while time.perf_counter() - t < 0.003:
            for i in range(200):
                x += i * i
        if kind == "duty":
            time.sleep(0.007)


def cell(fn) -> str:
    med, p95, mx = time_frames(fn, N, warmup=10)
    return f"{med:6.1f}/{p95:6.1f}/{mx:6.1f}"


def main() -> int:
    src, ov = scene()
    small = src[:360]

    def direct():
        render(src, ov, bgr=False, aspect=1.0, height=720)

    def floor():
        cv2.resize(small, (720, 564), interpolation=cv2.INTER_LINEAR)

    print(
        f"{platform.system()} {platform.machine()}, Python {platform.python_version()}, "
        f"OpenCV {cv2.__version__}; 720 x 720 frame; median/p95/max ms over {N} frames"
    )
    print(f"{'busy':5} {'as-is':>20} {'sw0.5':>20} {'worker':>20} {'w+sw':>20} {'floor':>20}")
    with ProcessRenderer() as worker:
        assert worker.alive, worker.fallback_reason

        def proc():
            worker.render(src, ov, bgr=False, aspect=1.0, height=720)

        for kind in ("none", "duty", "full"):
            stop = threading.Event()
            th = threading.Thread(target=busy, args=(kind, stop), daemon=True)
            if kind != "none":
                th.start()
            try:
                sys.setswitchinterval(0.005)
                r1 = cell(direct)
                sys.setswitchinterval(0.0005)
                r2 = cell(direct)
                r4 = cell(proc)
                sys.setswitchinterval(0.005)
                r3 = cell(proc)
                r5 = cell(floor)
            finally:
                stop.set()
                if kind != "none":
                    th.join()
            print(f"{kind:5} {r1:>20} {r2:>20} {r3:>20} {r4:>20} {r5:>20}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
