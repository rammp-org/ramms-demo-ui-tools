"""Example 03, offline: loading bars on the overlay feed, rendered on a drawn stand-in camera image
through the same Feed an engine uses, into examples/03_loading_bars/out/:

    action.gif   a four-step action (plan, SAM 3 detect, move, scan) at 8 fps, half size: the
                 step checklist, the band bar estimated from expected step times, a wait pill
                 counting seconds while SAM 3 overruns its expected time, then Done
    bars.gif     the bar variants, 2 s each: determinate and indeterminate (shimmer), in the info
                 band and slim at the image area's foot
    loading.png  one full-size (720 x 720) frame of the action, mid-detect

    uv run --python 3.10 --with-editable . python examples/03_loading_bars/preview.py [--process]

--process draws in a worker process (ProcessRenderer), as an engine should; the pixels are the
same. No ROS.
"""

from __future__ import annotations

import argparse
import sys
from itertools import accumulate
from pathlib import Path

from ramms_ui_tools import Box, Feed, Overlay, make_renderer
from ramms_ui_tools.preview import stand_in, time_frames, write_gif, write_png
from ramms_ui_tools.progress import (
    BAND,
    IMAGE,
    Checklist,
    ProgressBar,
    Shimmer,
    StageTimer,
    Steps,
    WaitPill,
    elapsed_label,
    estimate,
)

OUT = Path(__file__).resolve().parent / "out"
FPS = 8.0  # the preview's rate (the robot's feed runs at 24 Hz)
TITLE = "Get the can"
STEPS = Steps(("Planning", "Detecting", "Moving", "Scanning"), expected_s=(1.0, 2.0, 3.0, 3.0))
ACTUAL_S = (0.7, 3.6, 2.6, 3.0)  # SAM 3 overruns its expected 2 s; the rest are on time
WAITING = {0: "Planning the move", 1: "Waiting for SAM 3"}  # the steps with nothing to watch
DONE_HOLD_S = 1.2
SCAN_PERIOD_S = 1.5
SHIMMER_PERIOD_S = 1.4


class Action:
    """The overlay as a function of time, like the function an engine passes to set_overlay: it
    reads the engine's StageTimer (here moved along by the preview's clock) and builds layers."""

    def __init__(self, boxes, clock):
        self.boxes = boxes[:4]
        self.starts = (0.0, *accumulate(ACTUAL_S))  # when each step begins; the last: done
        self.timer = StageTimer(STEPS, clock=clock)

    def __call__(self, t: float) -> Overlay:
        stage = sum(1 for s in self.starts[1:] if t >= s)  # 0..len(STEPS)
        if stage != self.timer.stage:  # the engine's loop would call timer.next() here
            self.timer.begin(stage, now=self.starts[stage])
        if self.timer.done:
            return Overlay(
                title=TITLE,
                boxes=self._boxes(),
                layers=(
                    Checklist(STEPS.names, len(STEPS)),
                    ProgressBar(1.0, "Done", elapsed_label(self.starts[-1])),
                ),
            )
        e = self.timer.elapsed(t)
        # the run's total time on the band's right, unless a wait pill already counts seconds
        total = "" if stage in WAITING else elapsed_label(self.timer.total(t))
        layers = [
            Checklist(STEPS.names, stage, spin_s=e),
            ProgressBar(self.timer.fraction(t), STEPS.label(stage, " · "), total),
        ]
        if stage in WAITING:
            layers.append(WaitPill(WAITING[stage], elapsed_s=e))
        scanning = (e % SCAN_PERIOD_S) / SCAN_PERIOD_S if STEPS.names[stage] == "Scanning" else None
        return Overlay(
            title=TITLE,
            boxes=self._boxes() if stage >= 2 else (),  # SAM 3's detections, once it answered
            scanning=scanning,
            layers=tuple(layers),
        )

    def _boxes(self):
        return tuple(Box(b, label, label == "can") for b, label in self.boxes)


def bars(t: float) -> Overlay:
    """The four bar variants, 2 s each."""
    k, u = int(t // 2.0) % 4, (t % 2.0) / 2.0
    place = (BAND, BAND, IMAGE, IMAGE)[k]
    if k % 2 == 0:
        layer = ProgressBar(0.05 + 0.85 * u, "3 of 4 · Moving", place=place)
        name = "ProgressBar"
    else:
        layer = Shimmer((t % SHIMMER_PERIOD_S) / SHIMMER_PERIOD_S, "Detecting", place=place)
        name = "Shimmer"
    return Overlay(title=f"{name}, place={place!r}", layers=(layer,))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)

    img, boxes = stand_in(640, 360)
    action_frames, bar_frames = [], []
    with make_renderer(process=args.process) as renderer:
        now = [0.0]
        action = Action(boxes, clock=lambda: now[0])
        feed = Feed(
            action_frames.append, aspect=1.0, height=720, renderer=renderer, clock=lambda: now[0]
        )
        feed.set_source((img, False))
        feed.set_overlay(action)
        for i in range(int((sum(ACTUAL_S) + DONE_HOLD_S) * FPS)):
            now[0] = i / FPS
            feed.tick()
        still = action_frames[int((ACTUAL_S[0] + 3.2) * FPS)]

        feed = Feed(bar_frames.append, aspect=1.0, height=720, renderer=renderer, clock=lambda: 0)
        feed.set_source((img, False))
        for i in range(int(8.0 * FPS)):
            feed.set_overlay(bars(i / FPS))
            feed.tick()

        ov = bars(0.5)
        ms = time_frames(lambda: renderer.render(img, ov, bgr=False, aspect=1.0, height=720))
        mode = "in-process" if renderer.in_process else "worker process"

    made = [
        write_gif(action_frames, args.out / "action.gif", fps=FPS, scale=0.5),
        write_gif(bar_frames, args.out / "bars.gif", fps=FPS, scale=0.5),
        write_png(still, args.out / "loading.png"),
    ]
    print(f"one bar frame {mode}: median {ms[0]:.1f}, p95 {ms[1]:.1f}, max {ms[2]:.1f} ms")
    print("estimate() of one 2 s step: elapsed s -> fraction")
    print("  " + ", ".join(f"{e:g}: {estimate(0, e, (2.0,)):.2f}" for e in (0, 1, 2, 3, 4, 8, 20)))
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
