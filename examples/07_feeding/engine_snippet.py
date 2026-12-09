"""Example 07 in an engine: a reference sketch, NOT run or imported by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy, rammp_peripheral_interfaces (XYTwist), rammp_base_interfaces (MibStatus), a UI bridge,
RammpUI, the HMI joystick and the MIB; and rammp-feeding's own parts (the fork pick, SAM 3 on the
bowl, the acquire, deliver.py). Taking the base into SHARED and handing driving back is
fridge_peering_mode's base_shared.SharedBase, as in example 05.

What it shows, wired into rammp-feeding's `start_meal` (one action for the whole meal):
  - the feed on the wrist camera (/wrist_camera/color/image_raw), drawn in a worker process;
  - the stick taken for the whole meal (SHARED): the chair cannot drive while the fork is out
    (rammp-feeding's runbook: never drive the chair while the fork is in the gripper), and the
    stick chooses a piece and stops the arm;
  - the bowl: SAM 3's pieces ("piece of food") as masks, the engine's own ranked pick preselected
    (perception.rank), changed by a tap on the feed (image_tapped) or a flick; Feed a bite;
  - every arm move under one stop_phase(): any direction held 0.5 s stops the arm (as Stop does);
  - the transfer: deliver.py's stages (swing, look, approach, bite, retract) to the Approach band;
    face.wait_open's per-frame open ratio to the FaceStatus pill (OpenMouth: the same test);
  - Done eating (button or the stick held at the bowl): the fork back, then let go, then driving.

NEW, not in rammp-feeding today (see the README): the bite choice, the stick, the face pill and
the two callbacks it needs from deliver.py and face.py (`on_stage`, `on_face`).
"""

import time

from capability_engine import Action, CapabilityEngine, EngineError, run
from capability_ui import STOP, RunUI, cancel_own_run

from ramms_ui_tools import Overlay, make_renderer
from ramms_ui_tools.gestures import DOWN, LEFT, FreshStick, GestureParams
from ramms_ui_tools.guides import GuideModel, Phase, guide_for
from ramms_ui_tools.progress import ProgressBar
from ramms_ui_tools.ros import Heartbeat, overlay_feed, subscribe_camera, tap_of
from ramms_ui_tools.taps import MaskPicker, source_radius
from ramms_ui_tools.transfer import (
    AT_MOUTH,
    FORK,
    MOVING,
    STOPPED,
    WAIT,
    Approach,
    FaceStatus,
    OpenMouth,
    OpenMouthParams,
    compose,
    left_to_right,
    row_steps,
    stop_phase,
    track_position,
)

from .base_shared import SharedBase  # fridge_peering_mode's, copied
from .mib_watch import MibWatch  # example 05's

NAME = "Feeding"
CAMERA = "/wrist_camera/color/image_raw"
# rammp-feeding engine.py's buttons
FEED = {"button_id": "feed", "label": "Feed a bite"}
NEW = {"button_id": "new", "label": "New bite"}
SAME = {"button_id": "same", "label": "Same bite again"}
FINISH = {"button_id": "finish", "label": "Done eating"}
GOT = {"button_id": "got", "label": "Got it"}
NOT_NOW = {"button_id": "not_now", "label": "Not now"}
NO_FOOD = {"button_id": "no_food", "label": "No food"}
PUT_BACK = {"button_id": "put_back", "label": "Put the fork back"}  # id assumed
PANEL_SIDE = DOWN
LOOP_S = 1 / 30
# The transfer's words: the title says what the user can do, the band what the arm does.
TITLES = {
    "swing": "Bite coming",
    "look": "Open when ready",
    "approach": "Coming to you",
    "bite": "Take the bite",
    "retract": "Back to the bowl",
}
STAGE_OF = {  # deliver.py's stage -> the Approach band's
    "swing": "carry",
    "look": WAIT,
    "approach": "approach",
    "bite": AT_MOUTH,
    "retract": "leaving",
}


class Capability(CapabilityEngine):
    display_name = NAME
    perception_classes = ["food container"]
    required_resources = ["arm", "gripper"]
    actions = [Action("start_meal", "Start the meal", params_schema={})]

    def __init__(self):
        super().__init__("feeding")
        self.mib = MibWatch(self)  # once, for the node's life
        self.base = SharedBase(self, self.base_config())

    def execute(self, action_id, params, ctx):
        from rammp_peripheral_interfaces.msg import XYTwist
        from rclpy.qos import qos_profile_sensor_data

        log = self.get_logger()
        ui = RunUI(ctx, "Start the meal", cancel=lambda: cancel_own_run(self), logger=log)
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
        stop = stop_phase()  # one instance for every move: the stick stays armed across them
        mouth = OpenMouth(OpenMouthParams(**self.open_mouth_config()))  # delivery.open_mouth_*
        # written by the loop and the callbacks, read by the feed thread: replace, never mutate
        shown = {"overlay": Overlay(title="Getting ready")}
        state = {"stage": None, "within": 0.0, "pos": 0.0}

        def overlay(now):
            return shown["overlay"]

        def moving_tick(title, band, layers=()):
            """While the arm moves: the guide (stop by the stick) and the band. A hold stops the
            arm exactly as the panel's Stop does: cancel_own_run, the arm holds where it is."""
            now = time.monotonic()
            guide, event = moving.update(self.mib.get(now), stop, stick.get(now), now)
            shown["overlay"] = compose(guide, Overlay(title=title, layers=layers), band)
            if event and event.kind == "exit":
                cancel_own_run(self)

        def on_stage(stage, within):
            """deliver.py's progress (NEW callback): swing / look / approach / bite / retract."""
            s = STAGE_OF[stage]
            state.update(stage=s, within=within)
            if s in MOVING or s in (WAIT, AT_MOUTH):
                state["pos"] = track_position(s, within)

        def on_face(ratio, t):
            """face.Face.wait_open, each frame (NEW callback): the open ratio, None for no face."""
            mouth.update(ratio, t)

        feed.set_overlay(overlay)
        hb.start()
        try:
            with ui.overlay_shown():
                feed.start()
                ok, why = self.base.enter(ctx, timeout_s=5.0)  # SHARED for the whole meal
                if not ok:
                    raise EngineError("base_unavailable", why)
                hb.progress("pick_up_fork", 0.05, "Picking up the fork")
                self.run_moving(  # the arm moves: the band's bar, the stick stops it
                    lambda: self.pick_up_fork(ctx),
                    lambda f: moving_tick("Getting ready", ProgressBar(f, "Picking up the fork")),
                )
                first = True
                while True:
                    masks, ranked = self.find_pieces()  # SAM 3 on the bowl; perception.rank's pick
                    choice = self.choose_bite(
                        ctx, ui, feed, shown, choose, stick, masks, ranked, first
                    )
                    if choice == "finish":
                        break
                    first = False
                    self.run_moving(
                        lambda piece=choice: self.acquire(ctx, piece),
                        lambda f: moving_tick(
                            "Getting your bite", ProgressBar(f, "Picking up the food")
                        ),
                    )
                    ui.send("Bringing the food over.", [NO_FOOD, STOP])
                    # deliver.py runs in its own thread; this loop draws its stages
                    job = self.start_deliver(ctx, on_stage=on_stage, on_face=on_face)
                    while not job.done():
                        ctx.checkpoint()  # Stop / a cancel raises: the arm holds where it is
                        s = state["stage"] or "carry"
                        layers = (FaceStatus(mouth.state),) if s == WAIT else ()
                        band = Approach(s, state["pos"], item=FORK)
                        moving_tick(TITLES.get(job.stage, ""), band, layers)
                        self.panel_for(ui, job.stage)
                        time.sleep(LOOP_S)
                    ui.send("Going back to the bowl.", [STOP])
                # Done eating: the fork back (the user chose it: nothing on the stick), let go
                shown["overlay"] = compose(
                    choose.update(
                        self.mib.get(time.monotonic()),
                        Phase.hold_still("", ()),
                        None,
                        time.monotonic(),
                    )[0],
                    Overlay(title="Finishing"),
                    ProgressBar(0.5, "Putting the fork back"),
                )
                self.put_down_fork(ctx)
                self.hand_back(ctx, choose, stick, shown)  # example 05: let go, then ENABLE
                return {"result": "finished"}
        except Exception:
            if ctx.cancelled():  # Stop (panel or stick): the arm holds where it is. Say so, and
                # where it is, for as long as the run is alive (UNVERIFIED: how long the feed
                # stays up once the stop notice shows; the orchestrator closes it at the end)
                now = time.monotonic()
                g = guide_for(
                    self.mib.get(now),
                    Phase.press(PUT_BACK["label"]),
                    None,
                    now,
                    engine=NAME,
                    panel_side=PANEL_SIDE,
                )
                band = Approach(STOPPED, state["pos"], item=FORK)
                shown["overlay"] = compose(g, Overlay(title="Stopped"), band)
            raise
        finally:
            if not self.base.handed_back:
                self.base.exit()  # release to IDLE; never ENABLE here
            feed.stop()
            renderer.close()
            hb.stop()

    def choose_bite(self, ctx, ui, feed, shown, model, stick, masks, ranked, first):
        """The bowl: the pieces, the engine's pick yellow; tap or flick to change it. Returns the
        Mask to take, or "finish"."""
        picker = MaskPicker(masks)
        picker.picked = ranked
        order = left_to_right([m.box for m in masks])
        buttons = [FEED, FINISH, STOP] if first else [NEW, SAME, FINISH, STOP]
        ui.send(
            "The arm will take the yellow piece. Tap another piece or flick the joystick to "
            f"change it, then tap {buttons[0]['label']}. Tap Done eating to finish.",
            buttons,
        )
        while True:
            ctx.checkpoint()
            now = time.monotonic()
            k = order.index(picker.picked)
            phase = Phase.press(buttons[0]["label"], row_steps(k, len(order), "piece"))
            guide, event = model.update(self.mib.get(now), phase, stick.get(now), now)
            if event and event.kind == "step":
                picker.picked = order[k + (-1 if event.direction == LEFT else 1)]
            elif event and event.kind == "exit":
                return "finish"
            ui_event = ctx.poll_ui_event()
            tap = tap_of(ui_event)
            if tap:  # a tap on the feed: frame px -> camera px -> the piece under it
                xy = feed.to_source(*tap)
                if xy is not None:
                    picker.tap(xy, now, source_radius(feed.layout))
            elif ui_event and ui_event.get("type") == "button":
                b = ui_event.get("button_id")
                if b == FINISH["button_id"]:
                    return "finish"
                if b in (FEED["button_id"], NEW["button_id"], SAME["button_id"]):
                    return picker.choice
            title = "Pick a bite" if first else "Next bite?"
            shown["overlay"] = compose(guide, Overlay(title=title, layers=picker.layers(now)))
            time.sleep(LOOP_S)

    def panel_for(self, ui, stage):
        """The panel beside the feed, once per stage (rammp-feeding's words; NEW where marked)."""
        texts = {
            "look": (  # NEW sentence; the engine says "Waiting for an open mouth" today
                "Open your mouth when you're ready: the arm then comes closer and stops about "
                "8 cm away. Tap Not now to skip this bite.",
                [NOT_NOW, NO_FOOD, STOP],
            ),
            "bite": (
                "Take the bite when you're ready. Tap Got it if you took it, or Not now.",
                [GOT, NOT_NOW, NO_FOOD, STOP],
            ),
        }
        if stage in texts and getattr(self, "_said", None) != stage:
            ui.send(*texts[stage])
            self._said = stage

    # rammp-feeding's own parts and fridge_peering_mode's base wiring, elided
    def base_config(self): ...

    def open_mouth_config(self): ...  # {"ratio": 0.20, "hold_s": 0.30, "gap_s": 0.30}

    def run_moving(self, work, tick): ...  # work() in a thread; tick(fraction) at 30 Hz

    def pick_up_fork(self, ctx): ...

    def find_pieces(self): ...

    def acquire(self, ctx, piece): ...

    def start_deliver(self, ctx, on_stage, on_face): ...

    def put_down_fork(self, ctx): ...

    def hand_back(self, ctx, model, stick, shown): ...


def main():
    run(Capability)
