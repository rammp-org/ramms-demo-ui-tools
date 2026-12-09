"""Example 06, offline: peering into a microwave, on a drawn stand-in scene, through the same Feed,
GuideModel, Choice and Lift an engine uses, into examples/06_microwave_peer/out/:

    session.gif         the arm looks in (scan), three items appear on the turntable, the bowl
                        first; a flick right picks the mug, partly hidden by the door frame (the
                        view pans; a tab at the left edge points at the food container out of
                        view); a tap on that tab picks the food container; a flick right the bowl;
                        Grab
    take_out.gif        the same run from Grab: the take-out's checklist while the arm reaches
                        in and lifts the bowl out
    exit.gif            nothing inside: Look again, or exit; the stick held left exits, the arm
                        backs out and goes home, let go, driving again
    states.png          six states (half size): looking in, three items, partly hidden, one
                        item, nothing inside, taking it out
    lift.png            the dim cavity three ways (half size) as the camera comes in: as seen,
                        lifted by levels measured on the whole image, lifted by levels measured
                        on the cavity with the rest shaded
    microwave_peer.png  one full-size (720 x 720) frame: three items, the bowl selected

    uv run --python 3.10 --with-editable . python examples/06_microwave_peer/preview.py
        [--process] [--out DIR]

The base is simulated (SHARED while the engine has the stick; IDLE, then ENABLED after the exit).
No ROS.
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Feed, Overlay, layout_for, make_renderer
from ramms_ui_tools.exposure import LevelsFollow, Lift, levels_of
from ramms_ui_tools.guides import ENABLED, IDLE, SHARED, GuideModel, Phase, guide_for
from ramms_ui_tools.pan import CropTween, ease_in_out
from ramms_ui_tools.peer import LOOK_AGAIN, Choice, Found, edge_tabs, title_for
from ramms_ui_tools.preview import write_gif, write_png
from ramms_ui_tools.progress import Checklist
from ramms_ui_tools.taps import Finger, Shape

OUT = Path(__file__).resolve().parent / "out"
FPS = 6.0
ENGINE = "Microwave"
PANEL_SIDE = "down"  # RammpUI portrait: the button panel is below the camera panel
SRC_W, SRC_H = 640, 480  # the wrist camera
GRAB_STEPS = ("Reach in", "Pinch the rim", "Lift out", "Back out")

# ---------------------------------------------------------------- the stand-in scene (world px)
# A microwave on a counter with its door open, drawn once in a 1600 x 1200 "world"; the wrist
# camera is a window on it (a crop resized to 640 x 480). Colours are the scene's, not the UI's.

WW, WH = 1600, 1200
BODY = (300, 250, 1320, 900)
OPENING = (380, 320, 1060, 820)  # the door frame's inner edge: the cavity as seen
BACK = (520, 400, 930, 650)  # the cavity's back wall
DIM = 0.3  # the cavity's light, a fraction of the room's
WALL, COUNTER = (178, 172, 160), (120, 104, 88)  # stand-in scene
BODY_C, PANEL_C, DOOR_C = (52, 54, 58), (34, 36, 40), (58, 60, 66)  # stand-in scene
CAVITY = {
    "back": (150, 146, 136),  # stand-in scene
    "left": (128, 124, 116),  # stand-in scene
    "right": (112, 108, 100),  # stand-in scene
    "top": (140, 136, 128),  # stand-in scene
    "floor": (104, 100, 94),  # stand-in scene
}
GLASS, GLASS_RIM = (128, 134, 132), (176, 182, 180)  # stand-in scene
LID, TUB, SLEEVE = (222, 226, 228), (196, 200, 202), (52, 104, 196)  # stand-in scene
BOWL, SOUP, MUG, STEAM = (236, 232, 222), (214, 120, 52), (178, 58, 52), (238, 238, 238)  # scene

# the items' boxes as detected (world px; the mug's is cut where the door frame hides it)
ITEMS_W = (
    ((394, 592, 542, 702), "food container"),
    ((644, 600, 836, 712), "bowl"),
    ((960, 578, 1060, 704), "mug"),
)
ALL = tuple(label for _, label in ITEMS_W)
HOT = ("bowl",)  # steam rises off these (the panel's caution is for anything in a used microwave)

# camera windows: (centre x, centre y, width) in world px; the height is 3/4 of the width
FAR = (840.0, 640.0, 1560.0)  # before the look-in: the microwave from the chair
LOOK = (720.0, 570.0, 760.0)  # the look-in pose (microwave_grab's take_home_joints)


def _quad(img, pts, rgb):
    cv2.fillConvexPoly(img, np.array(pts, np.int32), rgb, cv2.LINE_AA)


def _interior(items) -> np.ndarray:
    """The lit cavity, world-sized, with `items` on the turntable; darkened by world()."""
    c = np.zeros((WH, WW, 3), np.uint8)
    (ox0, oy0, ox1, oy1), (bx0, by0, bx1, by1) = OPENING, BACK
    _quad(c, [(ox0, oy0), (ox1, oy0), (bx1, by0), (bx0, by0)], CAVITY["top"])
    _quad(c, [(ox0, oy0), (bx0, by0), (bx0, by1), (ox0, oy1)], CAVITY["left"])
    _quad(c, [(ox1, oy0), (ox1, oy1), (bx1, by1), (bx1, by0)], CAVITY["right"])
    _quad(c, [(ox0, oy1), (bx0, by1), (bx1, by1), (ox1, oy1)], CAVITY["floor"])
    cv2.rectangle(c, (bx0, by0), (bx1, by1), CAVITY["back"], -1)
    cv2.ellipse(c, (720, 700), (330, 78), 0, 0, 360, GLASS, -1, cv2.LINE_AA)
    cv2.ellipse(c, (720, 700), (330, 78), 0, 0, 360, GLASS_RIM, 3, cv2.LINE_AA)
    if "food container" in items:
        cv2.rectangle(c, (398, 612), (538, 700), TUB, -1)
        cv2.rectangle(c, (398, 640), (538, 700), SLEEVE, -1)
        cv2.rectangle(c, (394, 594), (542, 614), LID, -1)
    if "bowl" in items:
        cv2.ellipse(c, (740, 626), (96, 84), 0, 0, 180, BOWL, -1, cv2.LINE_AA)
        cv2.ellipse(c, (740, 626), (96, 24), 0, 0, 360, BOWL, -1, cv2.LINE_AA)
        cv2.ellipse(c, (740, 627), (86, 18), 0, 0, 360, SOUP, -1, cv2.LINE_AA)
    if "mug" in items:
        cv2.rectangle(c, (962, 596), (1082, 702), MUG, -1)
        cv2.ellipse(c, (1022, 596), (60, 14), 0, 0, 360, MUG, -1, cv2.LINE_AA)
        cv2.ellipse(c, (1022, 597), (52, 10), 0, 0, 360, (90, 40, 30), -1)  # stand-in scene
    return c


def world(items=ALL) -> np.ndarray:
    """The kitchen, the microwave with its door open and a dim cavity with `items` in it."""
    img = np.empty((WH, WW, 3), np.uint8)
    yy = np.linspace(0.0, 1.0, WH, dtype=np.float32)[:, None, None]
    img[:] = (np.array(WALL, np.float32) * (1.06 - 0.16 * yy)).astype(np.uint8)
    for y in range(120, 900, 110):  # the backsplash's tile lines
        cv2.line(img, (0, y), (WW, y), (160, 154, 142), 2)  # stand-in scene
    cv2.rectangle(img, (0, 900), (WW, WH), COUNTER, -1)
    cv2.rectangle(img, BODY[:2], BODY[2:], BODY_C, -1)
    cv2.rectangle(img, (1110, 320), (1270, 820), PANEL_C, -1)
    cv2.rectangle(img, (1130, 350), (1250, 400), (20, 60, 40), -1)  # stand-in scene
    for k in range(8):
        y = 440 + 44 * k
        cv2.rectangle(img, (1135, y), (1245, y + 30), (70, 72, 78), -1)  # stand-in scene
    inner = _interior(items).astype(np.float32) * DIM
    x0, y0, x1, y1 = OPENING
    img[y0:y1, x0:x1] = np.clip(inner[y0:y1, x0:x1], 0, 255).astype(np.uint8)
    _quad(img, [(300, 250), (96, 176), (96, 976), (300, 900)], DOOR_C)  # the open door
    _quad(img, [(270, 300), (130, 250), (130, 900), (270, 850)], (30, 32, 36))  # stand-in scene
    return img


def window(a, b, u):
    """The camera window eased from a to b, u in [0, 1]."""
    e = ease_in_out(u)
    return tuple(p + (q - p) * e for p, q in zip(a, b, strict=True))


def shoot(scene: np.ndarray, win, steam: float | None = None) -> np.ndarray:
    """What the wrist camera sees through window `win` (640 x 480 RGB); `steam`: the time, for
    steam rising off the bowl (None: no steam)."""
    cx, cy, w = win
    h = w * SRC_H / SRC_W
    x0, y0 = int(round(cx - w / 2)), int(round(cy - h / 2))
    x1, y1 = int(round(cx + w / 2)), int(round(cy + h / 2))
    part = scene[max(y0, 0) : y1, max(x0, 0) : x1]
    if steam is not None:
        part = part.astype(np.float32)
        _steam(part, steam, max(x0, 0), max(y0, 0))
        part = np.clip(part, 0, 255).astype(np.uint8)
    pad = ((max(-y0, 0), max(y1 - WH, 0)), (max(-x0, 0), max(x1 - WW, 0)), (0, 0))
    part = np.pad(part, pad, mode="edge")
    return cv2.resize(part, (SRC_W, SRC_H), interpolation=cv2.INTER_AREA)


def _steam(part, t, ox, oy) -> None:
    """Two soft plumes rising slowly off the bowl, onto `part` (float, world px offset ox, oy)."""
    for k in range(2):
        u = (t * 0.22 + k / 2.0) % 1.0
        cx, cy = 720 + 40 * k + 18 * math.sin(1.3 * t + 2.0 * k), 590 - 150 * u
        r = 40 + 40 * u
        a = 0.3 * math.sin(math.pi * u)
        x0, y0 = int(cx - 2 * r) - ox, int(cy - 2 * r) - oy
        x1, y1 = x0 + int(4 * r), y0 + int(4 * r)
        sx0, sy0 = max(x0, 0), max(y0, 0)
        sx1, sy1 = min(x1, part.shape[1]), min(y1, part.shape[0])
        if sx1 <= sx0 or sy1 <= sy0:
            continue
        yy, xx = np.mgrid[sy0:sy1, sx0:sx1].astype(np.float32)
        g = a * np.exp(-((xx + ox - cx) ** 2 + (yy + oy - cy) ** 2) / (2 * r * r))
        roi = part[sy0:sy1, sx0:sx1]
        roi[:] = roi * (1 - g[..., None]) + np.array(STEAM, np.float32) * DIM * 1.6 * g[..., None]


def to_source(box, win):
    """A world box in the source image of window `win`."""
    cx, cy, w = win
    h = w * SRC_H / SRC_W
    s = SRC_W / w
    x0, y0 = cx - w / 2, cy - h / 2
    return ((box[0] - x0) * s, (box[1] - y0) * s, (box[2] - x0) * s, (box[3] - y0) * s)


def cavity(win) -> Shape:
    """The cavity seen through the door (SAM 3's "inside of microwave" on the robot) as a Shape."""
    x0, y0, x1, y1 = to_source(OPENING, win)
    poly = np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], np.float32)
    return Shape((poly,), (x0, y0, x1, y1), "inside of microwave")


def found(items, win) -> list[Found]:
    return [Found(to_source(b, win), label, key=label) for b, label in ITEMS_W if label in items]


def press(phase_choice: Choice) -> Phase:
    """What the engine waits for while the user chooses: Grab (flicks step), or Look again."""
    if phase_choice.selected is None:
        return Phase.press(LOOK_AGAIN)
    return Phase.press("Grab", phase_choice.steps())


# ---------------------------------------------------------------- the simulated stick

RAMP_S = 0.08


def stick_of(pushes):
    def stick(t: float) -> tuple[float, float]:
        x, y = 0.012 * math.sin(7.1 * t), 0.01 * math.cos(5.3 * t)  # a small hand tremor
        for t0, t1, px, py in pushes:
            if t0 <= t <= t1:
                k = min(1.0, (t - t0) / RAMP_S, (t1 - t) / RAMP_S)
                return x + px * k, y + py * k
        return x, y

    return stick


# ---------------------------------------------------------------- the engine's side, offline

MOVE_S = 2.4  # the look-in move
DETECT_S = 1.2  # SAM 3 on the look-in frame
CHECK_S = (1.4, 0.8, 1.1, 1.0)  # the take-out's steps
DONE_S = 1.4  # the clip ends this long after the take-out
BACK_S = HOME_S = 1.0  # the exit: backing out, then home


class Session:
    """The engine's side: its stage, the camera, the guide and the overlay, driven by the
    GuideModel's events like a real engine's loop. Called once per frame, in time order.

    script: items, the stick's pushes, taps ((t, label): on the item, or on its tab when it is
    out of view), grab_at (s, or None), start ("move", or "detect": already at the look-in)."""

    def __init__(self, script):
        self.items = script["items"]
        self.scene = world(self.items)
        self.stick = stick_of(script.get("pushes", ()))
        self.taps = list(script.get("taps", ()))
        self.grab_at = script.get("grab_at")
        self.steam = script.get("steam", False)  # off in the GIFs: it costs ~4 kB a frame
        self.model = GuideModel(ENGINE, panel_side=PANEL_SIDE)
        self.levels = LevelsFollow(tau=0.12)
        self.tween = CropTween(0.25, lead=1 / FPS)
        self.choice = Choice(found(self.items, LOOK), (SRC_W, SRC_H), opening=cavity(LOOK).box)
        self.stage, self.since = script.get("start", "move"), 0.0
        self.base = SHARED
        self.log = [(0.0, self.stage)]
        self.win = FAR if self.stage == "move" else LOOK
        self.taking, self.without, self.held = "", None, None  # the take-out
        self.tapped, self.aim = set(), {}

    def _to(self, stage, t):
        self.stage, self.since = stage, t
        self.log.append((round(t, 2), stage))

    # -------------------------------------------------------- the camera

    def frame(self, t) -> np.ndarray:
        s, dt = self.stage, t - self.since
        if s == "move":
            self.win = window(FAR, LOOK, dt / MOVE_S)
        elif s in ("backing", "home"):
            self.win = window(LOOK, FAR, (dt + (0.0 if s == "backing" else BACK_S)) / 2.0)
        elif s == "grab":
            self.win = self._grab_window(dt)
        if self.held is None:
            hot = self.steam and any(i in self.items for i in HOT)
            return shoot(self.scene, self.win, t if hot else None)
        img = shoot(self.without, self.win)  # the item is in the gripper: it moves with the camera
        m, px = self.held
        img[m] = px[m]
        return img

    def _grab_window(self, dt):
        target = next(b for b, label in ITEMS_W if label == self.taking)
        near = ((target[0] + target[2]) / 2, (target[1] + target[3]) / 2 - 20, 420.0)
        lifted = (near[0] + 40, near[1] - 120, 640.0)
        backed = (760.0, 520.0, 1180.0)
        a, b, c, _ = np.cumsum(CHECK_S)
        if dt < a:
            return window(LOOK, near, dt / CHECK_S[0])
        if dt < b:
            return near
        if self.held is None:  # the pinch has closed
            with_it, without = shoot(self.scene, near), shoot(self.without, near)
            m = np.abs(with_it.astype(np.int16) - without.astype(np.int16)).max(axis=2) > 6
            self.held = (m, with_it)
        if dt < c:
            return window(near, lifted, (dt - b) / CHECK_S[2])
        return window(lifted, backed, (dt - c) / CHECK_S[3])

    # -------------------------------------------------------- the engine's phase

    def phase(self) -> Phase:
        s = self.stage
        if s == "move":  # a planned move: Stop on the panel; no exit by the stick mid-move
            return Phase.hold_still("Hold still: the arm is moving", exits=())
        if s == "detect":  # SAM 3 runs in the background: holding the stick still exits
            return Phase.hold_still("Hold still: looking inside")
        if s == "choose":
            return press(self.choice)
        if s in ("grab", "backing", "home"):
            return Phase.hold_still("Hold still: the arm is moving", exits=())
        if s in ("done", "driving"):
            return Phase.driving()
        return Phase.let_go()

    def __call__(self, t: float, src: np.ndarray) -> Overlay:
        s, dt = self.stage, t - self.since
        if s == "move" and dt >= MOVE_S:
            self._to("detect", t)
        elif s == "detect" and dt >= DETECT_S:
            self._to("choose", t)
        elif s == "choose" and self.grab_at is not None and t >= self.grab_at:
            self.taking = self.choice.selected.label
            self.without = world(tuple(i for i in self.items if i != self.taking))
            self._to("grab", t)
        elif s == "grab" and dt >= sum(CHECK_S):
            self._to("done", t)
        elif s == "backing" and dt >= BACK_S:
            self._to("home", t)
        elif s == "home" and dt >= HOME_S:
            self._to("let_go", t)
        elif s == "idle" and dt >= 0.3:
            self.base = ENABLED
            self._to("driving", t)
        guide, event = self.model.update(self.base, self.phase(), self.stick(t), t)
        if event is not None:
            self.log.append((round(t, 2), f"{event.kind} {event.direction or ''}".strip()))
            if event.kind == "step":
                self.choice.step(event.direction)
            elif event.kind == "exit":
                self._to("backing", t)
            elif event.kind == "centred":
                self.base = IDLE  # released; ENABLE once it has gone IDLE (R5: still centred)
                self._to("idle", t)
        return guide.apply(self.overlay(t, src))

    # -------------------------------------------------------- what the frame shows

    def overlay(self, t, src) -> Overlay:
        s = self.stage
        if s in ("detect", "choose"):  # at the look-in pose: measured on the cavity, rest shaded
            cav = cavity(LOOK)
            lift = (Lift(self.levels.at(levels_of(src, cav), t), cav),)
        else:  # the camera moves: the whole image, measured on the whole image
            lift = (Lift(self.levels.at(levels_of(src), t)),)
        if s in ("move", "detect"):
            fx = s == "detect"  # example 11's sparkles, at the look-in pose (a smaller GIF)
            return Overlay(
                title="Looking inside", scanning=(t % 1.5) / 1.5, scan_sparkles=fx, layers=lift
            )
        if s == "choose":
            return self.choosing(t, src, lift)
        if s == "grab":
            k = int(np.searchsorted(np.cumsum(CHECK_S), t - self.since, side="right"))
            steps = Checklist(GRAB_STEPS, min(k, len(GRAB_STEPS)), spin_s=t - self.since)
            return Overlay(title="Taking it out", layers=(*lift, steps))
        if s == "done":
            done = Checklist(GRAB_STEPS, len(GRAB_STEPS))
            return Overlay(
                title="Taken out", message=f"Holding the {self.taking}", layers=(*lift, done)
            )
        if s == "backing":
            return Overlay(title="Backing out", layers=lift)
        if s == "home":
            return Overlay(title="Going home", layers=lift)
        return Overlay(layers=lift)

    def choosing(self, t, src, lift) -> Overlay:
        ch = self.choice
        crop = self.tween.at(ch.crop_target(), (0, 0, SRC_W, SRC_H), "look", t)
        ov = Overlay(title=title_for(ch), crop=crop)
        layout = layout_for(src.shape, ov, aspect=1.0, height=720)
        extra = []
        for t_tap, label in self.taps:  # a finger comes in, taps, lifts
            if not t_tap - 0.5 <= t <= t_tap + 0.4:
                continue
            if (t_tap, label) not in self.aim:  # where the finger goes, fixed when it sets off
                k = next(i for i, f in enumerate(ch.items) if f.label == label)
                tab = next((b for b in edge_tabs(layout, ch._boxes(), ch.k) if b.index == k), None)
                if tab is not None:  # out of view: tap its tab
                    x0, y0, x1, y1 = tab.rect
                    self.aim[t_tap, label] = layout.to_source(((x0 + x1) / 2, (y0 + y1) / 2))
                else:
                    self.aim[t_tap, label] = (ch.items[k].centre[0] - 6, ch.items[k].centre[1] + 8)
            at = self.aim[t_tap, label]
            pressed = t_tap <= t <= t_tap + 0.15
            alpha = min(1.0, (t - t_tap + 0.5) / 0.25, (t_tap + 0.4 - t) / 0.2)
            extra.append(Finger(at, pressed, alpha))
            if pressed and (t_tap, label) not in self.tapped:
                self.tapped.add((t_tap, label))
                got = ch.tap_at(layout, layout.to_frame(at), None, t)
                self.log.append((round(t, 2), f"tap {label} ({got.how})"))
        return replace(ov, title=title_for(ch), layers=(*lift, *ch.layers(t), *extra))


# ---------------------------------------------------------------- runs


SESSION = {
    "items": ALL,
    "pushes": (
        (4.9, 5.15, 0.9, 0.05),  # flick right: the mug, partly hidden
        (8.3, 8.55, 0.9, -0.05),  # flick right: the bowl
    ),
    "taps": ((6.9, "food container"),),  # out of view: its tab at the left edge
    "grab_at": 9.9,
}
EXIT = {
    "items": (),
    "start": "detect",
    "pushes": ((2.6, 6.9, -0.93, 0.04),),  # held left: exit; still held as the arm backs out
}


def run(script, renderer, end_after_s):
    """The frames of one session (FPS, a simulated clock) and its log."""
    session = Session(script)
    frames, now, src = [], [0.0], [None]
    feed = Feed(frames.append, aspect=1.0, height=720, renderer=renderer, clock=lambda: now[0])
    feed.set_overlay(lambda t: session(t, src[0]))
    i = 0
    while not (session.stage in ("done", "driving") and now[0] - session.since >= end_after_s):
        now[0] = i / FPS
        src[0] = session.frame(now[0])
        feed.set_source((src[0], False))
        feed.tick()
        i += 1
        if i > 40 * FPS:
            raise RuntimeError(f"the session did not finish: {session.log}")
    return frames, session.log


def stills():
    """The six states for states.png (the second is also microwave_peer.png): (image, Overlay)."""
    cav = cavity(LOOK)

    def lifted(img, region=cav):
        if region is None:
            return Lift(levels_of(img))
        return Lift(levels_of(img, region), region)

    def choosing(names, k=None):
        img = shoot(world(names), LOOK, steam=1.3 if "bowl" in names else None)
        ch = Choice(found(names, LOOK), (SRC_W, SRC_H), opening=cav.box)
        if k is not None:
            ch.select(k)
        g = guide_for(SHARED, press(ch), (0.0, 0.0), 0.2, engine=ENGINE, panel_side=PANEL_SIDE)
        ov = Overlay(
            title=title_for(ch),
            crop=ch.crop_target(),
            layers=(lifted(img), *ch.layers(0.0)),
        )
        return img, g.apply(ov)

    still = Phase.hold_still("Hold still: the arm is moving", exits=())
    coming = shoot(world(), window(FAR, LOOK, 0.55))
    look = guide_for(SHARED, still, (0.0, 0.0), 0.0, engine=ENGINE).apply(
        Overlay(title="Looking inside", scanning=0.55, layers=(lifted(coming, None),))
    )
    grab_img = shoot(world(), window(LOOK, (468.0, 620.0, 420.0), 0.7))
    grab = guide_for(SHARED, still, (0.0, 0.0), 0.0, engine=ENGINE).apply(
        Overlay(
            title="Taking it out",
            layers=(lifted(grab_img, None), Checklist(GRAB_STEPS, 0, spin_s=0.3)),
        )
    )
    return [
        (coming, look),
        choosing(ALL),
        choosing(ALL, 2),
        choosing(("bowl",)),
        choosing(()),
        (grab_img, grab),
    ]


def lift_overlays():
    """The dim cavity as the camera comes in: as seen, lifted on the whole image, on the cavity."""
    win = window(FAR, LOOK, 0.6)
    img = shoot(world(), win, steam=1.3)
    cav = cavity(win)
    ch = Choice(found(ALL, win), (SRC_W, SRC_H), opening=cav.box)
    boxes = ch.layers(0.0)[:1]
    whole, inside = levels_of(img), levels_of(img, cav)
    print(f"levels on the whole image: {whole}\nlevels on the cavity:      {inside}")
    return img, [
        Overlay(title="As seen", layers=boxes),
        Overlay(title="Lifted: whole image", layers=(Lift(whole), *boxes)),
        Overlay(title="Lifted: the cavity", layers=(Lift(inside, cav), *boxes)),
    ]


def _pal(frames, fps):
    """Frames for the GIF's one palette: one every 2 s, so every phase's colours are in it."""
    return tuple(range(0, len(frames), int(2 * fps))) + (len(frames) - 1,)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)

    with make_renderer(process=args.process) as renderer:
        session, log = run(SESSION, renderer, DONE_S)
        leave, log2 = run(EXIT, renderer, 1.2)
        shots = stills()
        tiles = [renderer.render(i, ov, bgr=False, aspect=1.0, height=360) for i, ov in shots]
        big = renderer.render(*shots[1], bgr=False, aspect=1.0, height=720)
        img, ovs = lift_overlays()
        lifts = [renderer.render(img, ov, bgr=False, aspect=1.0, height=360) for ov in ovs]

    grab_at = next(t for t, what in log if what == "grab")
    cut = int(round((grab_at + 0.35) * FPS))  # the choice ends just after Grab is pressed
    look, take = session[:cut], session[cut - 2 :]
    made = [
        write_gif(look, args.out / "session.gif", fps=FPS, scale=0.5, palette=_pal(look, FPS)),
        write_gif(take, args.out / "take_out.gif", fps=FPS, scale=0.5, palette=_pal(take, FPS)),
        write_gif(leave, args.out / "exit.gif", fps=FPS, scale=0.5, palette=_pal(leave, FPS)),
        write_png(np.vstack([np.hstack(tiles[:3]), np.hstack(tiles[3:])]), args.out / "states.png"),
        write_png(np.hstack(lifts), args.out / "lift.png"),
        write_png(big, args.out / "microwave_peer.png"),
    ]
    n = len(session)
    print(f"session: {n} frames ({n / FPS:.1f} s): " + ", ".join(f"{t:g} {w}" for t, w in log))
    print(f"exit: {len(leave)} frames: " + ", ".join(f"{t:g} {w}" for t, w in log2))
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
