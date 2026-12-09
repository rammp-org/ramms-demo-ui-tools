"""Every example's frame time: each example's preview is run once (into a temporary directory) with
the renderer recording what it was asked to draw; then up to FRAMES of those (image, overlay)
pairs, spread across the preview, are drawn again at 720 x 720 and timed in a FRESH process, as a
render worker would draw them (the allocator's history changes the result: see
docs/performance.md, "Allocation").

    uv run --python 3.10 --with-editable . python tools/bench_examples.py [--only 06 11] [--reps 5]

Prints, per example, median / p95 / max ms over FRAMES x reps frames (idle: nothing else
running), drawn in the timing process and in a worker. The base row is tools/bench_gil.py's
scene (boxes, labels, title, hints, a crop). --no-tune sets RAMMS_UI_TUNE_MALLOC=0, so neither
process tunes glibc's malloc (malloc.tune_malloc(); a no-op off Linux): what the tuning buys.
"""

from __future__ import annotations

import argparse
import atexit
import contextlib
import importlib
import io
import os
import pickle
import platform
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from ramms_ui_tools import process  # noqa: E402
from ramms_ui_tools.render import render  # noqa: E402

try:
    from ramms_ui_tools.malloc import tune_malloc
except ImportError:  # before the helper existed: the baseline

    def tune_malloc() -> bool:
        return False


FRAMES = 24


def load_preview(name: str):
    """Example `name`'s preview.py as module preview_<name>, importable by that name (a link to
    it in a temporary directory on sys.path), so its layers unpickle in a spawned worker too."""
    script = ROOT / "examples" / name / "preview.py"
    links = Path(tempfile.mkdtemp(prefix="ramms-ui-bench-"))
    atexit.register(shutil.rmtree, links, True)
    (links / f"preview_{name}.py").symlink_to(script)
    sys.path.insert(0, str(links))
    return importlib.import_module(f"preview_{name}")


def record(name: str, to: Path) -> None:
    """Run example `name`'s preview; pickle FRAMES of the (image, overlay) pairs it drew."""
    calls = []
    real = process.InProcessRenderer.render

    def rec(self, image, overlay, **kw):
        calls.append((image, overlay))
        return real(self, image, overlay, **kw)

    process.InProcessRenderer.render = rec
    try:
        mod = load_preview(name)
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            mod.main(["--out", tmp])
    finally:
        process.InProcessRenderer.render = real
    pick = np.linspace(0, len(calls) - 1, min(FRAMES, len(calls))).round().astype(int)
    to.write_bytes(pickle.dumps(([calls[i] for i in pick], len(calls))))


def timed(draw, pairs, reps: int) -> tuple[float, float, float]:
    ts = []
    for image, ov in pairs[:3]:  # warm the caches (text, sprites)
        draw(image, ov, bgr=False, aspect=1.0, height=720)
    for _ in range(reps):
        for image, ov in pairs:
            t = time.perf_counter()
            draw(image, ov, bgr=False, aspect=1.0, height=720)
            ts.append(1000.0 * (time.perf_counter() - t))
    a = np.array(ts)
    return float(np.median(a)), float(np.percentile(a, 95)), float(a.max())


def time_one(name: str, frm: Path | None, reps: int) -> None:
    """The pairs recorded for `name` (or the base scene) timed in this process and in a fresh
    worker (ProcessRenderer: a process that has only ever drawn, as in an engine)."""
    tune_malloc()  # RAMMS_UI_TUNE_MALLOC=0 (--no-tune) turns it off here and in the worker
    if name == "base":
        import bench_gil

        src, ov = bench_gil.scene()
        pairs, n = [(src, ov)] * FRAMES, FRAMES
    else:
        load_preview(name)  # its classes, for unpickling
        pairs, n = pickle.loads(frm.read_bytes())
    cells = [timed(render, pairs, reps)]
    with process.ProcessRenderer() as worker:
        assert worker.alive, worker.fallback_reason
        cells.append(timed(worker.render, pairs, reps))
    f = "{:7.2f} /{:7.2f} /{:7.2f}"
    print(f"{name:20}{f.format(*cells[0]):>26}{f.format(*cells[1]):>26}   ({n} drawn)", flush=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--only", nargs="*", default=None, help="example number prefixes")
    ap.add_argument("--reps", type=int, default=5)
    ap.add_argument("--no-tune", action="store_true", help="leave glibc's malloc as it is")
    ap.add_argument("--record", help=argparse.SUPPRESS)
    ap.add_argument("--time", help=argparse.SUPPRESS)
    ap.add_argument("--file", type=Path, help=argparse.SUPPRESS)
    args = ap.parse_args(argv)
    if args.record:
        record(args.record, args.file)
        return 0
    if args.time:
        time_one(args.time, args.file, args.reps)
        return 0
    print(
        f"{platform.system()} {platform.machine()}, Python {platform.python_version()}, "
        f"numpy {np.__version__}, OpenCV {cv2.__version__}, malloc tuning "
        f"{'off' if args.no_tune else 'on (where glibc)'}; 720 x 720, each in a fresh process",
        flush=True,
    )
    print(f"{'median / p95 / max ms':20}{'in this process':>26}{'worker':>26}", flush=True)
    me = [sys.executable, str(Path(__file__).resolve())]
    extra = ["--reps", str(args.reps)]
    env = dict(os.environ, RAMMS_UI_TUNE_MALLOC="0" if args.no_tune else "1")
    subprocess.run([*me, "--time", "base", *extra], check=True, env=env)
    names = sorted(p.parent.name for p in ROOT.glob("examples/*/preview.py"))
    for name in names:
        if args.only and not any(name.startswith(p) for p in args.only):
            continue
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "pairs.pkl"
            subprocess.run([*me, "--record", name, "--file", str(f)], check=True)
            subprocess.run([*me, "--time", name, "--file", str(f), *extra], check=True, env=env)
    return 0


if __name__ == "__main__":
    sys.exit(main())
