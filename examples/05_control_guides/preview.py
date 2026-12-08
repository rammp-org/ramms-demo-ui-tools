"""Example 05, offline: control guides through one simulated joystick session, rendered on the
stand-in camera image through the same Feed and GuideModel an engine uses, into
examples/05_control_guides/out/:

    session.gif         the whole session, 8 fps, half size: driving; the engine takes the stick
                        (hold still while it looks); flicks select items; it waits for Grab;
                        the stick held left exits; going home; let go; driving again
    exit.gif            the exit and the hand-back, 3/4 size, cropped to the dial and the
                        info band
    states.png          six states side by side (half size)
    control_guides.png  one full-size (720 x 720) frame: choosing, the stick pushed right

    uv run --python 3.10 --with-editable . python examples/05_control_guides/preview.py
        [--process] [--out DIR]

The base's state is simulated (ENABLED, then SHARED while the engine has the stick, IDLE for a
moment after the release, ENABLED again). No ROS.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

from ramms_ui_tools import Box, Feed, Overlay, make_renderer
from ramms_ui_tools.gestures import LEFT, RIGHT
from ramms_ui_tools.guides import ENABLED, ESTOP, IDLE, SHARED, GuideModel, Phase, guide_for
from ramms_ui_tools.preview import stand_in, write_gif, write_png

OUT = Path(__file__).resolve().parent / "out"
FPS = 8.0
ENGINE = "Fridge view"

# the session's script (s)
TAKE_S = 1.2  # the engine takes the stick: the base goes SHARED
SCAN_S = 1.3  # hold still while it looks
CHOOSE_UNTIL = 5.6  # then it waits for Grab
HOME_S = 1.2  # going home after the exit
IDLE_S = 0.3  # the base IDLE between the release and the ENABLE
END_AFTER_S = 1.2  # driving again, then the clip ends

# the pilot's stick: (start, end, x, y) pushes, eased in and out over RAMP_S; centred otherwise
RAMP_S = 0.08
PUSHES = (
    (0.15, 1.05, 0.0, 0.65),  # driving forward
    (2.95, 3.2, 0.9, 0.05),  # flick right: next item
    (3.6, 3.85, 0.92, -0.08),  # flick right
    (4.3, 4.55, -0.9, 0.06),  # flick left
    (4.9, 5.2, 0.0, 0.85),  # flick up: nothing up there, but a flick is not a hold
    (7.0, 10.75, -0.93, 0.04),  # push left and hold: exit; still held while the arm goes home
    (12.4, 13.2, 0.0, 0.5),  # driving again
)


def stick(t: float) -> tuple[float, float]:
    """The simulated stick at t: the pushes above, a small hand tremor."""
    x = 0.012 * math.sin(7.1 * t)
    y = 0.01 * math.cos(5.3 * t)
    for t0, t1, px, py in PUSHES:
        if t0 <= t <= t1:
            k = min(1.0, (t - t0) / RAMP_S, (t1 - t) / RAMP_S)
            return x + px * k, y + py * k
    return x, y


class Session:
    """The engine's side, offline: its phase and the base's state as time goes on, driven by the
    GuideModel's events like a real engine's loop. Called once per frame, in time order."""

    def __init__(self, boxes):
        self.boxes = boxes  # both shelves: the dial finds the corner that hides none
        self.model = GuideModel(ENGINE)
        self.k = 1  # the selected item
        self.stage = "drive"
        self.since = 0.0  # when the stage began
        self.log = []

    def _to(self, stage, t):
        self.stage, self.since = stage, t
        self.log.append((round(t, 2), stage))

    def base(self, t) -> str:
        if self.stage == "drive":
            return ENABLED
        if self.stage == "idle":
            return IDLE
        return SHARED

    def phase(self, t) -> Phase:
        s = self.stage
        if s in ("drive", "driving_again"):
            return Phase.driving()
        if s == "look":
            return Phase.hold_still("Hold still: looking in the fridge")
        if s == "choose":
            steps = {}
            if self.k > 0:
                steps[LEFT] = "item"
            if self.k < len(self.boxes) - 1:
                steps[RIGHT] = "item"
            return Phase.select(steps)
        if s == "grab":
            return Phase.press("Grab")
        if s == "home":
            return Phase.hold_still("Going home: the arm is moving", exits=())
        return Phase.let_go()  # "let_go", "idle"

    def __call__(self, t: float) -> Overlay:
        s = self.stage
        if s == "drive" and t >= TAKE_S:
            self._to("look", t)
        elif s == "look" and t - self.since >= SCAN_S:
            self._to("choose", t)
        elif s == "choose" and t >= CHOOSE_UNTIL:
            self._to("grab", t)
        elif s == "home" and t - self.since >= HOME_S:
            self._to("let_go", t)
        elif s == "idle" and t - self.since >= IDLE_S:
            self._to("driving_again", t)
        base = ENABLED if self.stage == "driving_again" else self.base(t)
        guide, event = self.model.update(base, self.phase(t), stick(t), t)
        if event is not None:
            self.log.append((round(t, 2), f"{event.kind} {event.direction or ''}".strip()))
            if event.kind == "step":
                self.k += -1 if event.direction == LEFT else 1
            elif event.kind == "exit":
                self._to("home", t)
            elif event.kind == "centred":
                self._to("idle", t)  # release the base, then ENABLE (R5: still centred)
        return guide.apply(self.overlay(t))

    def overlay(self, t) -> Overlay:
        s = self.stage
        if s in ("drive", "driving_again"):
            return Overlay(title="Kitchen")
        if s == "look":
            return Overlay(scanning=((t - self.since) % 1.3) / 1.3, scan_text="Looking inside")
        boxes = tuple(Box(b, label, i == self.k) for i, (b, label) in enumerate(self.boxes))
        name = self.boxes[self.k][1]
        if s == "choose":
            return Overlay(title="Pick an item", boxes=boxes)
        if s == "grab":
            return Overlay(title=f"{name.capitalize()} selected", boxes=boxes)
        return Overlay(title="Going home" if s == "home" else "")


def states(img, boxes) -> list[Overlay]:
    """Six states for the PNG, built with guide_for directly (no session)."""
    bx = tuple(Box(b, label, i == 1) for i, (b, label) in enumerate(boxes))
    sel = Phase.select({LEFT: "item", RIGHT: "item"})
    shot = [
        (guide_for(SHARED, sel, (0.62, 0.08), 0.0, engine=ENGINE), "Pick an item", bx),
        (
            guide_for(SHARED, sel, (0.0, -0.9), 0.0, engine=ENGINE, countdown=("down", 0.6)),
            "Pick an item",
            bx,
        ),
        (guide_for(SHARED, Phase.press("Grab"), (0.0, 0.0), 0.2, engine=ENGINE), "Can", bx),
        (
            guide_for(SHARED, Phase.hold_still("Hold still: the arm is moving"), (0, 0), 0.0),
            "Moving to the can",
            (),
        ),
        (guide_for(SHARED, Phase.let_go(), (0.01, 0.0), 0.0, engine=ENGINE, centred=0.55), "", ()),
        (guide_for(ESTOP, sel, None, 0.0, engine=ENGINE), "Pick an item", ()),
    ]
    return [g.apply(Overlay(title=title, boxes=b)) for g, title, b in shot]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)

    img, boxes = stand_in(640, 360)
    frames, times = [], []
    now = [0.0]
    session = Session(boxes)
    with make_renderer(process=args.process) as renderer:
        feed = Feed(frames.append, aspect=1.0, height=720, renderer=renderer, clock=lambda: now[0])
        feed.set_source((img, False))
        feed.set_overlay(session)
        i = 0
        while session.stage != "driving_again" or now[0] - session.since < END_AFTER_S:
            now[0] = i / FPS
            times.append(now[0])
            feed.tick()
            i += 1
            if i > 60 * FPS:
                raise RuntimeError(f"the session did not finish: {session.log}")
        tiles = [
            renderer.render(img, ov, bgr=False, aspect=1.0, height=360) for ov in states(img, boxes)
        ]
        still = renderer.render(img, states(img, boxes)[0], bgr=False, aspect=1.0, height=720)

    exit_at = next(t for t, what in session.log if what.startswith("exit"))
    t0 = exit_at - 1.8  # from the push, through home and the let-go, to driving
    close = [f[330:720] for f, t in zip(frames, times, strict=True) if t >= t0]
    made = [
        write_gif(frames, args.out / "session.gif", fps=FPS, scale=0.5),
        write_gif(close, args.out / "exit.gif", fps=FPS, scale=0.75),
        write_png(np.vstack([np.hstack(tiles[:3]), np.hstack(tiles[3:])]), args.out / "states.png"),
        write_png(still, args.out / "control_guides.png"),
    ]
    print(f"{len(frames)} frames ({len(frames) / FPS:.1f} s)")
    print("session: " + ", ".join(f"{t:g} {what}" for t, what in session.log))
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
