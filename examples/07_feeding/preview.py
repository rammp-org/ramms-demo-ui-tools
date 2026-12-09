"""Example 07, offline: one bite of a meal, phase by phase, on drawn stand-ins (a bowl of cubes
seen from the wrist camera, then a drawn face), through the same Feed, GuideModel and layers an
engine uses, into examples/07_feeding/out/:

    feeding.gif   the run-through, 6 fps, half size: the fork is picked up; the bowl, the arm's
                  pick in yellow, changed by a flick, a tap and a flick; Feed a bite; the bite
                  picked up; the arm comes over and waits; the mouth opens; it comes closer and
                  holds; the bite is taken; back to the bowl; the stick held down to finish; the
                  fork put back; let go; driving again
    feeding.png   six states (half size): choose, picking up, waiting for an open mouth, coming
                  to you, at the mouth, stopped near the face

    uv run --python 3.10 --with-editable . python examples/07_feeding/preview.py [--process]

The base's state, the stick, the taps, the panel's buttons, the face camera's open ratio and the
bite's force are simulated. The panel's sentence for each phase is printed, so the run shows
what the panel says beside the feed. No ROS.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Feed, Overlay, make_renderer, style
from ramms_ui_tools.gestures import DOWN, LEFT, GestureParams
from ramms_ui_tools.guides import ENABLED, IDLE, SHARED, GuideModel, Phase, guide_for
from ramms_ui_tools.pan import ease_in_out
from ramms_ui_tools.preview import stand_in_face, write_gif, write_png
from ramms_ui_tools.progress import ProgressBar, Steps, estimate
from ramms_ui_tools.ros import OVERLAY_STREAM_ID, tap_of
from ramms_ui_tools.taps import Mask, MaskLayer, MaskPicker, source_radius
from ramms_ui_tools.transfer import (
    APPROACH,
    AT_MOUTH,
    CARRY,
    FORK,
    LEAVING,
    LOOK_AT,
    STOPPED,
    WAIT,
    Approach,
    FaceStatus,
    OpenMouth,
    compose,
    left_to_right,
    row_steps,
    stop_phase,
    track_position,
)

KEEP = (style.SUCCESS, style.OFF)  # the face pill's dots: tiny, so name them for the GIF
OUT = Path(__file__).resolve().parent / "out"
FPS = 6.0
ENGINE = "Feeding"
PANEL_SIDE = DOWN  # RammpUI portrait: the button panel is below the camera panel
LABEL = "piece of food"  # SAM 3's prompt in rammp-feeding (config/food/cubes.yaml)

# rammp-feeding's step texts (engine.py, ui_text.py), the ones the panel shows
ACQUIRE = Steps(
    ("Moving over the bowl", "Picking up the food", "Checking the food is on the fork"),
    expected_s=(0.8, 1.0, 0.8),  # the preview's pace; the robot's are longer (logs)
)
# What the panel says in each phase: rammp-feeding's own words where it has them; [new] marks a
# sentence this design adds (the engine has no bite choice, no stick and no face state today).
PANEL = {
    "fork": "Start the meal: the arm is moving. Picking up the fork.",
    "choose": "[new] The arm will take the yellow piece. Tap another piece or flick the joystick "
    "to change it, then tap Feed a bite. Tap Done eating to finish.",
    "acquire": "Picking up the food.",
    "carry": "Bringing the food over.",
    "wait": "[new] Open your mouth when you're ready: the arm then comes closer and stops about "
    "8 cm away. Tap Not now to skip this bite.",
    "approach": "[new] Coming closer. It stops about 8 cm from your mouth.",
    "at_mouth": "Take the bite when you're ready. Tap Got it if you took it, or Not now.",
    "leaving": "Going back to the bowl.",
    "next": "Bite taken. Ready for the next one? The arm is back over the bowl. Tap New bite, "
    "Same bite again or Done eating.",
    "finish": "Putting the fork back.",
    "let_go": "[new] Let go of the joystick to drive.",
    "stopped": "Stopped. The arm is holding still where it was. The fork is still in the "
    "gripper. Tap Put the fork back: the arm moves back over the bowl first, then returns the "
    "fork.",
}

# the script (s)
FORK_S = 1.4
FLICKS = ((1.0, 0.92, 0.04), (3.6, -0.9, 0.06))  # in the choice: (at, x, y), a 0.25 s flick
TAP_AT = 2.4  # in the choice: a tap on a piece
FEED_AT = 4.8  # in the choice: the panel's Feed a bite
CARRY_S = 1.8
OPEN_AT = 1.3  # in the wait: the mouth opens
APPROACH_S = 1.5
BITE_AT = 0.5  # at the mouth: the lips close on the fork
FORCE_AT = 0.9  # ... the force at the tool passes 2 N for 0.1 s: the bite is taken
LEAVE_AFTER = 0.5  # then it leaves
LEAVE_S = 1.8
HOLD_AT = 1.0  # back at the bowl: the stick pushed down and held (exit: Done eating)
LET_GO_AFTER = 0.7  # after the fork is back, the user lets go
FINISH_S = 1.6
IDLE_S = 0.3
END_AFTER_S = 1.0

# ---------------------------------------------------------------- the stand-in bowl

_TABLE, _BOWL, _BOWL_IN = (122, 98, 78), (236, 234, 228), (214, 210, 202)  # stand-in scene
_PIECES = (  # x, y, half size, RGB: cubes of fruit and cheese
    (215, 150, 30, (240, 150, 60)),  # stand-in scene
    (262, 228, 29, (150, 200, 90)),  # stand-in scene
    (305, 108, 30, (230, 70, 80)),  # stand-in scene
    (338, 188, 31, (244, 214, 120)),  # stand-in scene
    (402, 118, 28, (150, 200, 90)),  # stand-in scene
    (418, 205, 27, (240, 150, 60)),  # stand-in scene
)
ENGINE_PICK = 3  # the piece rammp-feeding's perception.rank would take (the highest)


def bowl(eaten=(), width=640, height=360):
    """The wrist camera over the bowl, and SAM 3's masks of the pieces not eaten."""
    img = np.zeros((height, width, 3), np.uint8)
    img[:] = _TABLE
    cv2.ellipse(img, (330, 185), (310, 172), 0, 0, 360, _BOWL, -1, cv2.LINE_AA)
    cv2.ellipse(img, (330, 190), (272, 146), 0, 0, 360, _BOWL_IN, -1, cv2.LINE_AA)
    masks = []
    for i, (x, y, s, rgb) in enumerate(_PIECES):
        if i in eaten:
            continue
        m = np.zeros((height, width), np.uint8)
        pts = np.array(
            [(x - s, y - s + 7), (x + s - 5, y - s), (x + s, y + s - 7), (x - s + 5, y + s)]
        )
        cv2.fillConvexPoly(m, pts.astype(np.int32), 1)
        mb = m.astype(bool)
        img[mb] = rgb
        cv2.polylines(img, [pts.astype(np.int32)], True, tuple(int(v * 0.7) for v in rgb), 2)
        masks.append(Mask(mb, label=LABEL, instance_id=f"piece_{i}", score=0.8))
    return img, masks


# ---------------------------------------------------------------- the engine's side, offline


def flick(t, at, x, y):
    k = min(1.0, (t - at) / 0.06, (at + 0.25 - t) / 0.06)
    return (x * k, y * k) if 0 < k else None


class Meal:
    """One bite, as the engine would run it, driven by simulated inputs. Each frame, in time
    order: advance(t) moves the script on, then frame(t) gives (source image, Overlay)."""

    def __init__(self):
        self.choose = GuideModel(ENGINE, panel_side=PANEL_SIDE)
        self.moving = GuideModel(ENGINE, GestureParams(exit_hold_s=0.5), panel_side=PANEL_SIDE)
        self.stop = stop_phase()  # one Phase for every moving stage: the stick stays armed
        self.mouth = OpenMouth()
        self.eaten = ()
        self._new_bowl()
        self.stage, self.since = "", 0.0
        self.log = []
        self.hold = None  # (from, to): the stick pushed down and held
        self.taps = []  # (t, source xy) for main() to send through the feed
        self._to("fork", 0.0)

    def _new_bowl(self):
        self.img, self.masks = bowl(self.eaten)
        self.picker = MaskPicker(self.masks)
        self.order = left_to_right([m.box for m in self.masks])
        ids = [m.instance_id for m in self.masks]
        pick = f"piece_{ENGINE_PICK}"
        k = ids.index(pick) if pick in ids else self.order[0]
        self.picker.picked = k  # the engine's own pick, preselected

    def _to(self, stage, t):
        self.stage, self.since = stage, t
        self.log.append((round(t, 2), stage))
        print(f"t {t:5.1f}  {stage:9s} panel: {PANEL.get(stage, '')}")

    def stick(self, t):
        if self.hold and self.hold[0] <= t <= self.hold[1]:
            return (0.03, -0.93)
        if self.stage == "choose":
            for at, x, y in FLICKS:
                s = flick(t - self.since, at, x, y)
                if s:
                    return s
        return (0.01 * math.sin(7 * t), 0.01 * math.cos(5 * t))

    def base(self, t):
        if self.stage == "idle":
            return IDLE
        return ENABLED if self.stage == "driving" else SHARED

    def advance(self, t) -> None:
        """Move the script on to time t (the engine's loop: stage changes, the user's inputs)."""
        e = t - self.since
        s = self.stage
        if s == "fork" and e >= FORK_S:
            self._to("choose", t)
        elif s == "choose" and e >= FEED_AT:
            self._to("acquire", t)  # the panel's Feed a bite
        elif s == "acquire" and e >= sum(ACQUIRE.expected_s):
            self._to("carry", t)
        elif s == "carry" and e >= CARRY_S:
            self.mouth.reset()
            self._to("wait", t)
        elif s == "wait" and self.mouth.go:
            self._to("approach", t)
        elif s == "approach" and e >= APPROACH_S:
            self._to("at_mouth", t)
        elif s == "at_mouth" and e >= FORCE_AT + LEAVE_AFTER:
            self.eaten = (*self.eaten, ENGINE_PICK)
            self._to("leaving", t)
        elif s == "leaving" and e >= LEAVE_S:
            self._new_bowl()
            self.hold = (t + HOLD_AT, t + HOLD_AT + 1.5 + FINISH_S + LET_GO_AFTER)
            self._to("next", t)
        elif s == "finish" and e >= FINISH_S:
            self._to("let_go", t)
        elif s == "idle" and e >= IDLE_S:
            self._to("driving", t)
        if s == "choose" and self.taps == [] and e >= TAP_AT:
            piece = self.masks[self.order[1]]
            x0, y0, x1, y1 = piece.box
            self.taps.append((t, ((x0 + x1) / 2 + 3, (y0 + y1) / 2 - 2)))

    # ------------------------------------------------------------ what the feed shows

    def frame(self, t):
        s, e = self.stage, t - self.since
        stick = self.stick(t)
        base = self.base(t)
        if s == "choose" or s == "next":
            k = self.order.index(self.picker.picked)
            button = "Feed a bite" if s == "choose" else "New bite"
            phase = Phase.press(button, row_steps(k, len(self.order), "piece"))
            guide, ev = self.choose.update(base, phase, stick, t)
            self._event(ev, t)
            title = "Pick a bite" if s == "choose" else "Next bite?"
            msg = "Bite taken" if s == "next" and e < 2.0 else ""
            ov = Overlay(title=title, message=msg, layers=self.picker.layers(t))
            return self.img, compose(guide, ov)
        if s in ("let_go", "idle"):
            guide, ev = self.choose.update(base, Phase.let_go(), stick, t)
            if ev and ev.kind == "centred":
                self._to("idle", t)
            return self.img, guide.apply(Overlay())
        if s == "driving":
            guide, _ = self.choose.update(base, Phase.driving(), stick, t)
            return self.img, guide.apply(Overlay(title="Kitchen"))
        if s == "finish":  # on the way out: the user chose it, nothing on the stick
            guide, _ = self.choose.update(
                base, Phase.hold_still("Putting the fork back", ()), stick, t
            )
            bar = ProgressBar(estimate(0, e, (FINISH_S + 0.4,)), "Putting the fork back")
            return self.img, compose(guide, Overlay(title="Finishing"), bar)
        guide, ev = self.moving.update(base, self.stop, stick, t)
        if ev and ev.kind == "exit":
            self.log.append((round(t, 2), "stop"))
        if s == "fork":
            bar = ProgressBar(estimate(0, e, (FORK_S + 0.5,)), "Picking up the fork")
            return self.img, compose(guide, Overlay(title="Getting ready"), bar)
        if s == "acquire":
            i = min(int(np.searchsorted(np.cumsum(ACQUIRE.expected_s), e, side="right")), 2)
            within = estimate(0, e - sum(ACQUIRE.expected_s[:i]), (ACQUIRE.expected_s[i],))
            bar = ProgressBar(ACQUIRE.fraction(i, within), ACQUIRE.names[i], f"{i + 1} of 3")
            piece = self.picker.masks[self.picker.picked]
            z = ease_in_out(e / 0.8)
            x0, y0, x1, y1 = piece.box
            cx, cy, w = (x0 + x1) / 2, (y0 + y1) / 2, 640 - 320 * z
            c = (cx - w / 2, cy - w * 9 / 32, cx + w / 2, cy + w * 9 / 32)
            c = tuple(int(round(v)) for v in c)
            layer = MaskLayer(self.picker.shapes, self.picker.picked, others=False)
            ov = Overlay(title="Getting your bite", crop=c, layers=(layer,))
            return self.img, compose(guide, ov, bar)
        return self.at_user(s, e, t, guide)

    def at_user(self, s, e, t, guide):
        """The transfer: the camera sees the user; the band is the approach cue."""
        mouth, near, turn, loaded = 0.0, 0.0, 0.0, True
        layers, title = (), ""
        if s == "carry":
            f = e / CARRY_S
            turn = 0.9 * (1 - ease_in_out(f))
            band = Approach(CARRY, track_position(CARRY, f), item=FORK)
            title = "Bite coming"
        elif s == "wait":
            opened = min(1.0, max(0.0, (e - OPEN_AT) / 0.2))
            ratio = 0.02 + 0.33 * opened  # the lip gap over the mouth width
            self.mouth.update(ratio, t)
            mouth = opened
            band = Approach(WAIT, LOOK_AT, item=FORK)
            layers = (FaceStatus(self.mouth.state),)
            title = "Open when ready"
        elif s == "approach":
            f = ease_in_out(e / APPROACH_S)
            mouth, near = 1.0, f
            band = Approach(APPROACH, track_position(APPROACH, f), item=FORK)
            title = "Coming to you"
        elif s == "at_mouth":
            near = 1.0
            mouth = 1.0 if e < BITE_AT else 0.15
            loaded = e < BITE_AT
            title = "Take the bite" if e < FORCE_AT else "Bite taken"
            band = Approach(AT_MOUTH, 1.0, item=FORK)
        else:  # leaving
            f = e / LEAVE_S
            near = max(0.0, 1 - 2 * f)
            turn = 0.9 * ease_in_out(max(0.0, 2 * f - 1))
            loaded = False
            band = Approach(LEAVING, track_position(LEAVING, f), item=FORK)
            title = "Back to the bowl"
        img = stand_in_face(near=near, mouth=mouth, item="fork", loaded=loaded, turn=turn)
        return img, compose(guide, Overlay(title=title, layers=layers), band)

    def _event(self, ev, t):
        if ev is None:
            return
        self.log.append((round(t, 2), f"{ev.kind} {ev.direction or ''}".strip()))
        if ev.kind == "step":
            k = self.order.index(self.picker.picked) + (-1 if ev.direction == LEFT else 1)
            self.picker.picked = self.order[k]
        elif ev.kind == "exit":  # Done eating, by the stick
            self._to("finish", t)


def stopped() -> Overlay:
    """Stop near the face (the panel's Stop, or the stick held): the arm holds where it is."""
    g = guide_for(
        SHARED,
        Phase.press("Put the fork back"),
        (0.0, 0.0),
        0.3,
        engine=ENGINE,
        panel_side=PANEL_SIDE,
    )
    return compose(g, Overlay(title="Stopped"), Approach(STOPPED, 0.82, item=FORK))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)

    meal = Meal()
    frames, times, stages = [], [], []
    now = [0.0]
    with make_renderer(process=args.process) as renderer:
        feed = Feed(frames.append, aspect=1.0, height=720, renderer=renderer, clock=lambda: now[0])
        i, sent = 0, 0
        while meal.stage != "driving" or now[0] - meal.since < END_AFTER_S:
            now[0] = t = i / FPS
            meal.advance(t)
            while sent < len(meal.taps):  # a tap lands on our frame: the engine's way back
                _, xy = meal.taps[sent]
                lay = feed.layout
                fx, fy = lay.to_frame(xy)
                event = {
                    "type": "image_tapped",
                    "stream_id": OVERLAY_STREAM_ID,
                    "tap_point": [fx, fy],
                    "image_size": [lay.width, lay.height],
                }
                p = feed.to_source(*tap_of(event))
                pick = meal.picker.tap(p, t, source_radius(lay))
                meal.log.append((round(t, 2), f"tap {pick.how}"))
                sent += 1
            img, ov = meal.frame(t)
            feed.set_source((img, False))
            feed.set_overlay(ov)
            feed.tick()
            times.append(t)
            stages.append((meal.stage, t - meal.since))
            i += 1
            if i > 60 * FPS:
                raise RuntimeError(f"the meal did not finish: {meal.log}")

        def at(stage, after):
            return next(
                f for f, (s, e) in zip(frames, stages, strict=True) if s == stage and e >= after
            )

        face = stand_in_face(near=0.6, mouth=1.0, item="fork")
        shots = [
            at("choose", TAP_AT + 0.6),
            at("acquire", 1.2),
            at("wait", 0.5),
            at("approach", 0.9),
            at("at_mouth", 0.2),
            renderer.render(face, stopped(), bgr=False, aspect=1.0, height=720),
        ]
    tiles = [cv2.resize(f, (360, 360), interpolation=cv2.INTER_AREA) for f in shots]
    first = {}
    for k, (s, _) in enumerate(stages):
        first.setdefault(s, k)
    palette = (0, first["choose"] + 4, first["wait"] + 3, first["at_mouth"], len(frames) - 1)
    made = [
        write_gif(frames, args.out / "feeding.gif", fps=FPS, scale=0.5, palette=palette, keep=KEEP),
        write_png(
            np.vstack([np.hstack(tiles[:3]), np.hstack(tiles[3:])]), args.out / "feeding.png"
        ),
    ]
    print(f"{len(frames)} frames ({len(frames) / FPS:.1f} s)")
    print("events: " + ", ".join(f"{t:g} {what}" for t, what in meal.log))
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
