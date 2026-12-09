"""Example 08, offline: a drink, phase by phase, on drawn stand-ins (a mug on the table seen from
the wrist camera, then a drawn face), through the same Feed, GuideModel and layers an engine
uses, into examples/08_drinking/out/:

    drinking.gif  the run-through, 6 fps, half size: looking for the cup; the handle gripped and
                  the cup lifted; Give me a sip; the drink comes over, level; no face, then a
                  face, then an open mouth; it comes closer and holds for the sip ("Back in 4 s");
                  Done sipping; it takes the drink back; the stick held down to put the cup down;
                  the cup put down; let go; driving again
    stop.gif      a stop mid-transfer: the stick held left while the drink comes closer; the arm
                  holds where it is, the cup level; the user lets go, taps Put the drink down;
                  the arm backs away first
    drinking.png  six states (half size): the cup found, gripping, the choice, no face, the sip,
                  stopped near the face

    uv run --python 3.10 --with-editable . python examples/08_drinking/preview.py [--process]

The base's state, the stick, the panel's buttons and the face camera's open ratio are simulated.
The panel's sentence for each phase is printed. No ROS.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Box, Feed, Overlay, make_renderer, style
from ramms_ui_tools.gestures import DOWN, GestureParams
from ramms_ui_tools.guides import ENABLED, IDLE, SHARED, GuideModel, Phase
from ramms_ui_tools.pan import ease_in_out
from ramms_ui_tools.preview import stand_in_face, write_gif, write_png
from ramms_ui_tools.progress import ProgressBar, Shimmer, Steps, estimate
from ramms_ui_tools.transfer import (
    APPROACH,
    AT_MOUTH,
    CARRY,
    CUP,
    LEAVING,
    LOOK_AT,
    STOPPED,
    WAIT,
    Approach,
    FaceStatus,
    OpenMouth,
    compose,
    stop_phase,
    track_position,
)

KEEP = (style.SUCCESS, style.OFF)  # the face pill's dots: tiny, so name them for the GIF
OUT = Path(__file__).resolve().parent / "out"
FPS = 6.0
ENGINE = "Drinking"
PANEL_SIDE = DOWN

# rammp-drinking's step texts (actions.py), the ones the panel shows
PICK = Steps(
    (
        "Moving in front of the handle",
        "Reaching into the handle",
        "Gripping the handle",
        "Lifting the cup",
    ),
    expected_s=(0.8, 0.7, 0.6, 0.7),  # the preview's pace
)
PUT = Steps(
    (
        "Taking the cup back to the table",
        "Lowering the cup onto the table",
        "Letting go of the cup",
        "Going home",
    ),
    expected_s=(0.6, 0.5, 0.4, 0.6),
)
SIP_S = 5.0  # drinking.yaml sip_s: the cup held at the mouth this long, unless Done sipping
# What the panel says: rammp-drinking's own words where it has them; [new] marks what this design
# adds (the engine has no stick, no face state and no level wording today).
PANEL = {
    "find": "Give a drink: the arm is moving. Looking for the cup.",
    "grasp": "Finding the cup's handle, then gripping it.",
    "choice": "The cup is in the gripper. Would you like a sip, or should the arm put the cup "
    "down?",
    "carry": "Bringing the drink over. [new] The cup stays level. Tap Cancel sip to take it back.",
    "wait": "[new] Open your mouth when you're ready: the arm then comes closer and stops about "
    "10 cm away. Tap Cancel sip to take it back.",
    "approach": "[new] Coming closer. It stops about 10 cm from your mouth: lean in to sip.",
    "sip": "Holding the drink at your mouth. Tap Done sipping when you are ready. [new] It takes "
    "the drink back after 5 s.",
    "back": "Taking the drink back.",
    "again": "Would you like another sip, or should the arm put the cup down?",
    "put": "Putting the cup down.",
    "let_go": "[new] Let go of the joystick to drive.",
    "away": "Moving back from your face.",
    "stopped": "Stopped. The arm is holding still where it was. [new] The cup stays level. Tap "
    "Put the drink down: the arm backs away from you first, then puts the cup on the table.",
}

# the script (s), each relative to its stage's start
FIND_S = 1.4
SIP_AT = 1.6  # the choice: Give me a sip
CARRY_S = 1.8
FACE_AT, OPEN_AT = 0.8, 2.2  # the wait: the user leans into view, then opens their mouth
APPROACH_S = 1.6
DONE_AT = 2.4  # the sip: Done sipping
BACK_S = 1.8
HOLD_AT = 1.2  # the choice again: the stick pushed down and held (exit: put the cup down)
LET_GO_AFTER = 0.6
IDLE_S = 0.3
END_AFTER_S = 1.0
# stop.gif
STOP_PUSH_AT = 0.3  # into the approach: the stick pushed left and held
STOP_LET_GO = 1.2  # into the stop: the user lets go ...
PUT_DOWN_AT = 2.4  # ... and taps Put the drink down

# ---------------------------------------------------------------- the stand-in table and cup

_TABLE, _EDGE = (150, 136, 118), (120, 108, 92)  # stand-in scene
_MUG, _MUG_SHADE, _HANDLE = (238, 238, 234), (200, 200, 196), (60, 110, 200)  # stand-in scene
_COFFEE, _WALL = (120, 74, 40), (96, 100, 108)  # stand-in scene
CUP_BOX = (250, 120, 420, 300)  # the mug and its handle, source px
HANDLE_BOX = (370, 160, 420, 260)


def table(width=640, height=360):
    """The wrist camera looking at a mug on the table, its handle (blue, as SAM 3 is prompted for
    on the robot) toward the arm."""
    img = np.zeros((height, width, 3), np.uint8)
    img[:] = _WALL
    cv2.rectangle(img, (0, 150), (width, height), _TABLE, -1)
    cv2.line(img, (0, 150), (width, 150), _EDGE, 3)
    cv2.ellipse(img, (330, 292), (90, 18), 0, 0, 360, _EDGE, -1)  # its shadow
    cv2.rectangle(img, (255, 140), (375, 292), _MUG, -1)
    cv2.rectangle(img, (340, 140), (375, 292), _MUG_SHADE, -1)
    cv2.ellipse(img, (315, 292), (60, 12), 0, 0, 180, _MUG_SHADE, -1)
    cv2.ellipse(img, (315, 140), (60, 16), 0, 0, 360, _MUG_SHADE, -1)
    cv2.ellipse(img, (315, 142), (54, 12), 0, 0, 360, _COFFEE, -1)
    cv2.ellipse(img, (378, 212), (34, 44), 0, -90, 90, _HANDLE, 14, cv2.LINE_AA)
    return img


TABLE = table()


def flick(t, at, x, y):
    k = min(1.0, (t - at) / 0.06, (at + 0.25 - t) / 0.06)
    return (x * k, y * k) if 0 < k else None


def zoom(f, box, z_max=0.5):
    """A crop easing from the whole image toward `box`, f in 0..1 (the camera closing in)."""
    z = ease_in_out(f) * z_max
    x0, y0, x1, y1 = box
    cx, cy, w = (x0 + x1) / 2, (y0 + y1) / 2, 640 * (1 - z)
    left = min(max(cx - w / 2, 0), 640 - w)
    top = min(max(cy - w * 9 / 32, 0), 360 - w * 9 / 16)
    return tuple(int(round(v)) for v in (left, top, left + w, top + w * 9 / 16))


# ---------------------------------------------------------------- the engine's side, offline


class Drink:
    """A drink, as the engine would run it, driven by simulated inputs. Each frame, in time
    order: advance(t), then frame(t) -> (source image, Overlay). `stop_run`: the second script,
    a stop while the drink comes closer."""

    def __init__(self, stop_run: bool = False):
        self.choose = GuideModel(ENGINE, panel_side=PANEL_SIDE)
        self.moving = GuideModel(ENGINE, GestureParams(exit_hold_s=0.5), panel_side=PANEL_SIDE)
        self.stop = stop_phase()
        self.mouth = OpenMouth()
        self.stop_run = stop_run
        self.log = []
        self.hold = None  # (from, to, x, y): a push held
        self.pos = 0.0  # where on the track the arm is (kept when it stops)
        self.near = 0.0
        self.held = (0.0, 0.0)  # (pos, near) where a stop left the arm
        self.stage, self.since = "", 0.0
        if stop_run:  # the drink already over, the mouth open: straight into the approach
            self.mouth.go = True
            self._to("approach", 0.0)
            self.hold = (STOP_PUSH_AT, APPROACH_S + STOP_LET_GO, -0.92, 0.04)
        else:
            self._to("find", 0.0)

    def _to(self, stage, t):
        self.stage, self.since = stage, t
        self.log.append((round(t, 2), stage))
        print(f"t {t:5.1f}  {stage:9s} panel: {PANEL.get(stage, '')}")

    def stick(self, t):
        if self.hold and self.hold[0] <= t <= self.hold[1]:
            return self.hold[2], self.hold[3]
        return (0.01 * math.sin(7 * t), 0.01 * math.cos(5 * t))

    def base(self):
        if self.stage == "idle":
            return IDLE
        return ENABLED if self.stage == "driving" else SHARED

    def advance(self, t) -> None:
        e, s = t - self.since, self.stage
        if s == "find" and e >= FIND_S:
            self._to("grasp", t)
        elif s == "grasp" and e >= sum(PICK.expected_s):
            self._to("choice", t)
        elif s == "choice" and e >= SIP_AT:
            self._to("carry", t)  # the panel's Give me a sip
        elif s == "carry" and e >= CARRY_S:
            self.mouth.reset()
            self._to("wait", t)
        elif s == "wait" and self.mouth.go:
            self._to("approach", t)
        elif s == "approach" and e >= APPROACH_S:
            self._to("sip", t)
        elif s == "sip" and e >= min(DONE_AT, SIP_S):
            self._to("back", t)  # the panel's Done sipping (or the 5 s)
        elif s == "back" and e >= BACK_S:
            self.hold = (
                t + HOLD_AT,
                t + HOLD_AT + 1.5 + sum(PUT.expected_s) + LET_GO_AFTER,
                0.03,
                -0.93,
            )
            self._to("again", t)
        elif s == "put" and e >= sum(PUT.expected_s):
            self._to("let_go", t)
        elif s == "idle" and e >= IDLE_S:
            self._to("driving", t)
        elif s == "stopped" and e >= PUT_DOWN_AT:
            self._to("away", t)  # the panel's Put the drink down: back away first

    # ------------------------------------------------------------ what the feed shows

    def frame(self, t):
        s, e = self.stage, t - self.since
        stick, base = self.stick(t), self.base()
        cup = Box(CUP_BOX, "cup", selected=True)  # the cup the user tapped in RammpUI
        if s in ("choice", "again", "stopped"):
            if s == "stopped":
                phase = Phase.press("Put the drink down")
            else:
                phase = Phase.press("Give me a sip" if s == "choice" else "Another sip")
            guide, ev = self.choose.update(base, phase, stick, t)
            if ev and ev.kind == "exit" and s == "again":
                self._to("put", t)
            if s == "stopped":
                band = Approach(STOPPED, self.pos, "Stopped, cup level", item=CUP)
                img = stand_in_face(near=self.near, mouth=1.0, item=CUP)
                return img, compose(guide, Overlay(title="Stopped"), band)
            title = "Cup in hand" if s == "choice" else "Another sip?"
            ov = Overlay(title=title, crop=zoom(1.0, HANDLE_BOX, 0.3))
            return TABLE, compose(guide, ov)
        if s in ("let_go", "idle"):
            guide, ev = self.choose.update(base, Phase.let_go(), stick, t)
            if ev and ev.kind == "centred":
                self._to("idle", t)
            return TABLE, guide.apply(Overlay())
        if s == "driving":
            guide, _ = self.choose.update(base, Phase.driving(), stick, t)
            return TABLE, guide.apply(Overlay(title="Kitchen"))
        if s == "put":  # on the way out: the user chose it, nothing on the stick
            guide, _ = self.choose.update(
                base, Phase.hold_still("Putting the cup down", ()), stick, t
            )
            return TABLE, compose(guide, Overlay(title="Putting it down"), self._bar(PUT, e))
        guide, ev = self.moving.update(base, self.stop, stick, t)
        if ev and ev.kind == "exit":  # the stick held: stop, the arm holds where it is
            self.log.append((round(t, 2), "stop"))
            self.held = (self.pos, self.near)  # where it stopped
            self._to("stopped", t)
            return self.frame(t)
        if s == "find":
            ov = Overlay(title="Finding the cup", scanning=(e % 1.5) / 1.5)
            return TABLE, compose(guide, ov, Shimmer(e / 1.5, "Looking for the cup"))
        if s == "grasp":
            ov = Overlay(title="Getting the cup", boxes=(cup,), crop=zoom(e / 1.5, HANDLE_BOX, 0.3))
            return TABLE, compose(guide, ov, self._bar(PICK, e))
        return self.at_user(s, e, t, guide)

    @staticmethod
    def _bar(steps, e):
        ends = np.cumsum(steps.expected_s)
        i = min(int(np.searchsorted(ends, e, side="right")), len(steps) - 1)
        within = estimate(0, e - (ends[i - 1] if i else 0.0), (steps.expected_s[i],))
        return ProgressBar(steps.fraction(i, within), steps.names[i], f"{i + 1} of {len(steps)}")

    def at_user(self, s, e, t, guide):
        mouth, turn, loaded, layers = 0.0, 0.0, True, ()
        if s == "carry":  # the camera swings round toward the user, who is leaning aside
            f = e / CARRY_S
            turn = 1.0 - 0.3 * ease_in_out(f)
            self.pos, self.near = track_position(CARRY, f), 0.0
            band = Approach(CARRY, self.pos, "Coming over, level", item=CUP)
            title = "Drink coming"
        elif s == "wait":
            turn = 0.7 * (1 - ease_in_out((e - FACE_AT) / 0.5))  # the user leans into view
            seen = turn < 0.3  # MediaPipe finds the face once it is well inside the image
            opened = min(1.0, max(0.0, (e - OPEN_AT) / 0.2))
            self.mouth.update(0.02 + 0.33 * opened if seen else None, t)
            mouth = opened
            layers = (FaceStatus(self.mouth.state),)
            band, title = Approach(WAIT, LOOK_AT, item=CUP), "Open when ready"
        elif s == "approach":
            f = ease_in_out(e / APPROACH_S)
            mouth, self.near = 1.0, f
            self.pos = track_position(APPROACH, f)
            band, title = Approach(APPROACH, self.pos, item=CUP), "Coming to you"
        elif s == "sip":
            mouth = 1.0 if e < 0.4 else 0.2
            left = math.ceil(SIP_S - e)
            band = Approach(AT_MOUTH, 1.0, f"Back in {left} s", item=CUP)
            title = "Take a sip"
        else:  # back, away: back to the look pose, then round to the hold pose
            f = e / BACK_S
            pos0, near0 = self.held if s == "away" else (1.0, 1.0)
            self.near = near0 * max(0.0, 1 - 2 * f)
            turn = 0.9 * ease_in_out(max(0.0, 2 * f - 1))
            loaded = s != "back"
            self.pos = pos0 * track_position(LEAVING, f)
            band, title = Approach(LEAVING, self.pos, item=CUP), "Taking it back"
        img = stand_in_face(near=self.near, mouth=mouth, item=CUP, loaded=loaded, turn=turn)
        return img, compose(guide, Overlay(title=title, layers=layers), band)


def run(drink, renderer, until):
    """Frames of one script through the Feed, until `until(drink, t)`."""
    frames, stages, now = [], [], [0.0]
    feed = Feed(frames.append, aspect=1.0, height=720, renderer=renderer, clock=lambda: now[0])
    i = 0
    while not until(drink, now[0]):
        now[0] = t = i / FPS
        drink.advance(t)
        img, ov = drink.frame(t)
        feed.set_source((img, False))
        feed.set_overlay(ov)
        feed.tick()
        stages.append((drink.stage, t - drink.since))
        i += 1
        if i > 60 * FPS:
            raise RuntimeError(f"the script did not finish: {drink.log}")
    return frames, stages


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)

    with make_renderer(process=args.process) as renderer:
        drink = Drink()
        frames, stages = run(
            drink, renderer, lambda d, t: d.stage == "driving" and t - d.since >= END_AFTER_S
        )
        print("events: " + ", ".join(f"{t:g} {what}" for t, what in drink.log))
        print("-- a stop mid-transfer")
        halt = Drink(stop_run=True)
        stop_frames, stop_stages = run(
            halt, renderer, lambda d, t: d.stage == "away" and t - d.since >= BACK_S / 2
        )
        print("events: " + ", ".join(f"{t:g} {what}" for t, what in halt.log))

    def at(fr, st, stage, after):
        return next(f for f, (s, e) in zip(fr, st, strict=True) if s == stage and e >= after)

    shots = [
        at(frames, stages, "grasp", 0.1),
        at(frames, stages, "grasp", 1.8),
        at(frames, stages, "choice", 0.5),
        at(frames, stages, "wait", 0.3),
        at(frames, stages, "sip", 1.2),
        at(stop_frames, stop_stages, "stopped", 1.5),
    ]
    tiles = [cv2.resize(f, (360, 360), interpolation=cv2.INTER_AREA) for f in shots]
    first = {}
    for k, (s, _) in enumerate(stages):
        first.setdefault(s, k)
    palette = (first["grasp"] + 6, first["wait"] + 12, first["sip"] + 3)
    stop_first = {}
    for k, (s, _) in enumerate(stop_stages):
        stop_first.setdefault(s, k)
    stop_palette = (0, stop_first["stopped"] - 1, stop_first["stopped"] + 2, len(stop_frames) - 1)
    made = [
        write_gif(
            frames, args.out / "drinking.gif", fps=FPS, scale=0.5, palette=palette, keep=KEEP
        ),
        write_gif(stop_frames, args.out / "stop.gif", fps=FPS, scale=0.5, palette=stop_palette),
        write_png(
            np.vstack([np.hstack(tiles[:3]), np.hstack(tiles[3:])]), args.out / "drinking.png"
        ),
    ]
    print(f"{len(frames)} + {len(stop_frames)} frames")
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
