"""Example 08 in an engine: a reference sketch, NOT run or imported by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy, rammp_peripheral_interfaces (XYTwist), rammp_base_interfaces (MibStatus), a UI bridge,
RammpUI, the HMI joystick and the MIB; and rammp-drinking's own parts (gaze and handle finding,
the pick, give_sip, the put-down). Base handling is fridge_peering_mode's base_shared.SharedBase,
as in example 05; example 07's snippet has the same wiring for feeding in more detail.

What it shows, wired into rammp-drinking's `drink` action (pick, sips, put down):
  - the feed on the wrist camera (/wrist_camera/color/image_raw), drawn in a worker process;
  - the stick taken for the whole drink (SHARED): the chair cannot drive with a full cup at the
    user's face; every arm move under one stop_phase() (any direction held 0.5 s stops it);
  - finding and gripping the cup: the scan line, then the cup the user tapped in RammpUI boxed
    yellow, with the pick's step words on a bar (actions.py PICK_STEPS);
  - the sip choice (Give me a sip / Put the cup down); holding the stick there puts it down;
  - the transfer: actions.py's SIP_STEPS (swing, look, wait, approach, sip, back) on the
    Approach band, the face pill while it waits for an open mouth, "Back in 4 s" while it holds
    the cup for the sip (sip_s), Done sipping or Cancel sip on the panel;
  - a stop anywhere: the arm holds where it is, the cup level, and the band says so.

NEW, not in rammp-drinking today (see the README): the stick, the face pill, the level wording,
the sip countdown in the feed and the callbacks it needs (`on_step`, `on_face`).
"""

import math
import time

from capability_engine import Action, CapabilityEngine, EngineError, run
from capability_ui import STOP, RunUI, cancel_own_run

from ramms_ui_tools import Box, Overlay, make_renderer
from ramms_ui_tools.gestures import DOWN, FreshStick, GestureParams
from ramms_ui_tools.guides import GuideModel, Phase, guide_for
from ramms_ui_tools.progress import ProgressBar, Shimmer
from ramms_ui_tools.ros import Heartbeat, overlay_feed, subscribe_camera
from ramms_ui_tools.transfer import (
    AT_MOUTH,
    CARRY,
    CUP,
    STOPPED,
    WAIT,
    Approach,
    FaceStatus,
    OpenMouth,
    compose,
    stop_phase,
    track_position,
)

from .base_shared import SharedBase  # fridge_peering_mode's, copied
from .mib_watch import MibWatch  # example 05's

NAME = "Drinking"
CAMERA = "/wrist_camera/color/image_raw"
# rammp-drinking engine.py's buttons
SIP = {"button_id": "sip", "label": "Give me a sip"}
ANOTHER = {"button_id": "sip", "label": "Another sip"}
PUT_DOWN = {"button_id": "put_down", "label": "Put the cup down"}
DONE = {"button_id": "done", "label": "Done sipping"}
NOT_NOW = {"button_id": "not_now", "label": "Not now"}
CANCEL_SIP = {"button_id": "cancel_sip", "label": "Cancel sip"}
PANEL_SIDE = DOWN
LOOP_S = 1 / 30
SIP_S = 5.0  # drinking.yaml sip_s
# actions.py's SIP_STEPS -> (the Approach band's stage, the title, the panel's sentence, buttons)
SIP_STEPS = {
    "swing": (
        CARRY,
        "Drink coming",
        "Bringing the drink over. The cup stays level. Tap Cancel sip to take it back.",
        [CANCEL_SIP, STOP],
    ),
    "look": (
        WAIT,
        "Open when ready",
        "Open your mouth when you're ready: the arm then comes closer and stops about 10 cm "
        "away. Tap Cancel sip to take it back.",
        [CANCEL_SIP, STOP],
    ),
    "approach": (
        "approach",
        "Coming to you",
        "Coming closer. It stops about 10 cm from your mouth: lean in to sip.",
        [CANCEL_SIP, STOP],
    ),
    "sip": (
        AT_MOUTH,
        "Take a sip",
        "Holding the drink at your mouth. Tap Done sipping when you are ready. It takes the "
        "drink back after 5 s.",
        [DONE, NOT_NOW, STOP],
    ),
    "back": ("leaving", "Taking it back", "Taking the drink back.", [STOP]),
}


class Capability(CapabilityEngine):
    display_name = NAME
    perception_classes = ["drink cup", "cup", "mug"]
    required_resources = ["arm", "gripper"]
    actions = [Action("drink", "Give a drink (full cycle)", params_schema={})]

    def __init__(self):
        super().__init__("drinking")
        self.mib = MibWatch(self)
        self.base = SharedBase(self, self.base_config())

    def execute(self, action_id, params, ctx):
        from rammp_peripheral_interfaces.msg import XYTwist
        from rclpy.qos import qos_profile_sensor_data

        log = self.get_logger()
        ui = RunUI(ctx, "Give a drink", cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=24.0, aspect=1.0, height=720, renderer=renderer, logger=log)
        subscribe_camera(self, feed, CAMERA)
        stick = FreshStick(timeout_s=0.25)
        self.create_action_subscription(
            XYTwist,
            "/rammp/joystick/xy_twist",
            lambda m: stick.put(m.x, m.y, time.monotonic()),
            qos_profile_sensor_data,
        )
        choose = GuideModel(NAME, panel_side=PANEL_SIDE)
        moving = GuideModel(NAME, GestureParams(exit_hold_s=0.5), panel_side=PANEL_SIDE)
        stop = stop_phase()
        mouth = OpenMouth()  # use rammp-feeding's delivery.open_mouth_* (drinking calls its face)
        state = {"step": None, "within": 0.0, "pos": 0.0, "t0": 0.0}
        shown = {"overlay": Overlay(title="Finding the cup")}
        feed.set_overlay(lambda now: shown["overlay"])

        def tick(title, band=None, layers=(), boxes=(), scanning=None):
            now = time.monotonic()
            guide, event = moving.update(self.mib.get(now), stop, stick.get(now), now)
            ov = Overlay(title=title, layers=layers, boxes=boxes, scanning=scanning)
            shown["overlay"] = compose(guide, ov, band)
            if event and event.kind == "exit":  # the stick held: as the panel's Stop
                cancel_own_run(self)

        def on_step(step, within):  # actions.py's step() (NEW callback): name, 0..1 through it
            if step != state["step"]:
                state["t0"] = time.monotonic()
            state.update(step=step, within=within)

        hb.start()
        try:
            with ui.overlay_shown():
                feed.start()
                ok, why = self.base.enter(ctx, timeout_s=5.0)
                if not ok:
                    raise EngineError("base_unavailable", why)
                cup = Box(self.tapped_cup_box(), "cup", selected=True)  # the user's tap
                job = self.start_pick(ctx, on_step=on_step)  # gaze, find, grasp, lift, hold
                while not job.done():
                    ctx.checkpoint()
                    if state["step"] in (None, "gaze", "find"):
                        phase = (time.monotonic() % 1.5) / 1.5
                        tick(
                            "Finding the cup", Shimmer(phase, "Looking for the cup"), scanning=phase
                        )
                    else:
                        tick(
                            "Getting the cup", ProgressBar(job.fraction, job.message), boxes=(cup,)
                        )
                    time.sleep(LOOP_S)
                first = True
                while self.ask_sip(ctx, ui, choose, stick, shown, first):
                    first = False
                    mouth.reset()
                    job = self.start_sip(ctx, on_step=on_step, on_face=mouth.update)
                    said = None
                    while not job.done():
                        ctx.checkpoint()  # Stop / Cancel sip raise here
                        step = state["step"] or "swing"
                        stage, title, sentence, buttons = SIP_STEPS.get(step, SIP_STEPS["swing"])
                        if stage != STOPPED:
                            state["pos"] = track_position(stage, state["within"])
                        text, layers = "", ()
                        if stage == CARRY:
                            text = "Coming over, level"
                        elif stage == WAIT:
                            layers = (FaceStatus(mouth.state),)
                        elif stage == AT_MOUTH:
                            left = max(1, math.ceil(SIP_S - (time.monotonic() - state["t0"])))
                            text = f"Back in {left} s"
                        tick(title, Approach(stage, state["pos"], text, item=CUP), layers)
                        if said != step:
                            ui.send(sentence, buttons)
                            said = step
                        time.sleep(LOOP_S)
                self.put_down(ctx)  # the user chose it: nothing on the stick but the panel's Stop
                self.hand_back(ctx, choose, stick, shown)  # example 05: let go, then ENABLE
                return {"result": "done"}
        except Exception:
            if ctx.cancelled():  # the arm holds where it is; the cup stays level (every carry is)
                now = time.monotonic()
                g = guide_for(
                    self.mib.get(now),
                    Phase.press("Put the drink down"),
                    None,
                    now,
                    engine=NAME,
                    panel_side=PANEL_SIDE,
                )
                band = Approach(STOPPED, state["pos"], "Stopped, cup level", item=CUP)
                shown["overlay"] = compose(g, Overlay(title="Stopped"), band)
            raise
        finally:
            if not self.base.handed_back:
                self.base.exit()
            feed.stop()
            renderer.close()
            hb.stop()

    def ask_sip(self, ctx, ui, model, stick, shown, first):
        """The sip choice: True for a sip, False to put the cup down (button, or the stick
        held: the exit)."""
        button = SIP if first else ANOTHER
        text = (
            "The cup is in the gripper. Would you like a sip, or should the arm put the cup down?"
            if first
            else "Would you like another sip, or should the arm put the cup down?"
        )
        ui.send(text, [button, PUT_DOWN, STOP])
        while True:
            ctx.checkpoint()
            now = time.monotonic()
            guide, event = model.update(
                self.mib.get(now), Phase.press(button["label"]), stick.get(now), now
            )
            if event and event.kind == "exit":
                return False
            ev = ctx.poll_ui_event()
            if ev and ev.get("type") == "button":
                return ev.get("button_id") == button["button_id"]
            title = "Cup in hand" if first else "Another sip?"
            shown["overlay"] = compose(guide, Overlay(title=title))
            time.sleep(LOOP_S)

    # rammp-drinking's own parts and the base wiring, elided
    def base_config(self): ...

    def tapped_cup_box(self): ...  # the tracker's box, projected into the wrist camera

    def start_pick(self, ctx, on_step): ...

    def start_sip(self, ctx, on_step, on_face): ...

    def put_down(self, ctx): ...

    def hand_back(self, ctx, model, stick, shown): ...


def main():
    run(Capability)
