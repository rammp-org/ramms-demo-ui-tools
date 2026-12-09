"""Example 06 in an engine: peer into the microwave, choose an item, take it out. A reference
sketch, NOT run or imported by the tests.

It needs the RAMMP stack: capability_engine (from `dev`, for image taps) and capability_ui
(rammp-kitchen-capability-engines), rclpy, sensor_msgs, rammp_perception_interfaces (SAM 3's
Detect), rammp_peripheral_interfaces (XYTwist), rammp_base_interfaces (MibStatus), a UI bridge,
RammpUI, the HMI joystick and the MIB. Names taken from the repo on 2026-12-08:

  - the look-in pose is microwave_grab's `take_home_joints` (a joint config, measured 2026-11-18;
    PR #146 shifts it sideways to follow the fitted mouth); the take-out is microwave_grab's
    `take_out` (cuRobo approach to 30 cm back, a straight line in, the gripper closes on the
    brim, a 2 cm lift, a level exit). On dev it picks SAM 3's best mask itself: it needs a
    target (the chosen item's mask) passed in, which is `self.take_out(...)` below;
  - the wrist camera is /wrist_camera/color/image_raw; SAM 3 is /perception/sam3/detect, asked
    for "inside of microwave" (microwave_grab's cavity prompt) and the items' classes;
  - the door must be open: the microwave engine writes world_state objects[id]["opened"];
  - taking the stick and handing driving back is fridge_peering_mode's base_shared.SharedBase,
    and MibWatch is example 05's: copied, not in this package.

What it shows, in execute():
  - the look-in: a planned move to take_home_joints with the scan line, the lift on the whole
    image (Phase.hold_still, no exit by the stick mid-move: Stop is on the panel);
  - one SAM 3 Detect in the background while the loop keeps the guide live (holding the stick
    still exits); the cavity's mask becomes the lift's region (peer and exposure);
  - the choice: flicks step, taps pick (on an item, or on its tab at the image's edge), the view
    pans (CropTween); the panel's sentence from panel_for, style "warning" while the food may
    be hot; Grab, Look again, Exit and Stop on the panel, exit by the stick held up or down;
  - the take-out with its checklist (Phase.hold_still, no exits; Stop on the panel);
  - the way out after an exit: back out of the doorway, home, let go, hand back (example 05).
"""

import math
import threading
import time
from concurrent.futures import ThreadPoolExecutor

from capability_engine import Action, CapabilityEngine, EngineError, run
from capability_ui import STOP, RunUI, cancel_own_run, panel_open
from rammp_perception_interfaces.srv import Detect
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from ramms_ui_tools import CropTween, Overlay, make_renderer
from ramms_ui_tools.exposure import LevelsFollow, Lift, levels_of
from ramms_ui_tools.gestures import DOWN, FreshStick, GestureParams
from ramms_ui_tools.guides import GuideModel, Phase, guide_for
from ramms_ui_tools.peer import LOOK_AGAIN, Choice, Found, panel_for, title_for
from ramms_ui_tools.progress import Checklist, StageTimer, Steps
from ramms_ui_tools.ros import OVERLAY_STREAM_ID, Heartbeat, image_array, overlay_feed, tap_of
from ramms_ui_tools.taps import (
    SAM3_SERVICE,
    detect_on_frame,
    masks_from_labels,
    plane_array,
    shape_of,
)

from .base_shared import SharedBase  # fridge_peering_mode's, copied
from .mib_watch import MibWatch  # example 05's engine_snippet.MibWatch, copied

NAME = "Microwave"
CAMERA = "/wrist_camera/color/image_raw"
CAVITY_PROMPT = "inside of microwave"  # microwave_grab's cavity prompt
ITEM_PROMPTS = ["food container", "bowl", "mug", "plate", "cup"]
TAKE_HOME_JOINTS = [0.58307, -0.74667, -1.68935, -2.00942, -1.02768, -1.73648, -3.03688]  # rad
GRAB = {"button_id": "grab", "label": "Grab"}
AGAIN = {"button_id": "look_again", "label": LOOK_AGAIN}
EXIT = {"button_id": "exit", "label": "Exit"}
PANEL_SIDE = DOWN  # RammpUI portrait: the button panel is below the camera panel
LOOP_S = 1 / 30  # the stick's rate; poll_ui_event keeps only the latest event, so poll this often
SCAN_S = 1.5  # one sweep of the scan line
PROGRESS_S = 5.0  # progress at least this often from every loop that waits
TAKE_OUT = Steps(("Reach in", "Pinch the rim", "Lift out", "Back out"), expected_s=(4, 2, 3, 3))


class Capability(CapabilityEngine):
    display_name = "Look inside the microwave"
    perception_classes = ["microwave"]  # offered on a tap of the microwave
    required_resources = ["arm", "gripper"]
    actions = [
        Action(
            "look_inside_microwave",
            "Look inside the microwave and take an item out",
            params_schema={
                "type": "object",
                "properties": {
                    # nothing measures heat: say so whenever the microwave may have just run
                    "may_be_hot": {"type": "boolean", "default": True},
                },
            },
        )
    ]

    def __init__(self):
        super().__init__("microwave_peer")
        self.mib = MibWatch(self)  # once, for the node's life (example 05)
        self.base = SharedBase(self, self.base_config())
        self.gestures = GestureParams()
        self._sam3 = self.create_client(
            Detect, SAM3_SERVICE, callback_group=ReentrantCallbackGroup()
        )
        self._still_pub = self.create_publisher(Image, "~/detect_image", qos_profile_sensor_data)

    def availability(self, world_state):  # the door must be open (the microwave engine says)
        ...

    def execute(self, action_id, params, ctx):
        from rammp_peripheral_interfaces.msg import XYTwist

        log = self.get_logger()
        hot = bool(params.get("may_be_hot", True))
        ui = RunUI(ctx, NAME, cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=24.0, aspect=1.0, height=720, renderer=renderer, logger=log)
        stick = FreshStick(timeout_s=0.25)
        st = {"msg": None, "img": None}  # the newest frame, for the detect and the lift

        def on_image(msg):  # the executor: store, never block
            st["msg"] = msg
            feed.set_source(msg)

        self.create_action_subscription(Image, CAMERA, on_image, qos_profile_sensor_data)
        self.create_action_subscription(
            XYTwist,
            "/rammp/joystick/xy_twist",
            lambda m: stick.put(m.x, m.y, time.monotonic()),
            qos_profile_sensor_data,
        )

        model = GuideModel(NAME, self.gestures, panel_side=PANEL_SIDE)
        levels, tween = LevelsFollow(tau=0.1), CropTween(0.25, lead=1 / 24)
        view = {"stage": "look", "choice": None, "cavity": None, "timer": None}
        shown = [guide_for(None, Phase.driving(), None, 0.0, engine=NAME)]
        handing_back = threading.Event()

        measured = {"at": -1.0, "levels": None}

        def lift(now, stage):
            """The lift: measured on the newest frame 5 times a second (on the cavity at the
            look-in pose, else the whole image), eased and deadbanded by LevelsFollow."""
            msg = st["msg"]
            if msg is None:
                return ()
            cav = view["cavity"] if stage == "choose" else None  # valid at the look-in pose only
            if now - measured["at"] >= 0.2:
                img, bgr = image_array(msg)
                if img is not None:
                    measured["levels"] = levels_of(img, cav, bgr=bgr)
                measured["at"] = now
            if measured["levels"] is None:
                return ()
            return (Lift(levels.at(measured["levels"], now), cav),)

        def overlay(now):  # the feed's thread, every tick: cheap; only the Overlay is pickled
            g = shown[0]
            if handing_back.is_set():  # the loop is blocked in hand_back(): follow the base
                g = guide_for(
                    self.mib.get(now), Phase.let_go(), stick.get(now), now, engine=NAME, centred=1
                )
            stage = view["stage"]
            lifted = lift(now, stage)
            if stage == "look":
                phase = (now % SCAN_S) / SCAN_S
                ov = Overlay(
                    title="Looking inside", scanning=phase, scan_sparkles=True, layers=lifted
                )
            elif stage == "choose":
                ch, msg = view["choice"], st["msg"]
                crop = tween.at(ch.crop_target(), (0, 0, msg.width, msg.height), "look", now)
                ov = Overlay(title=title_for(ch), crop=crop, layers=(*lifted, *ch.layers(now)))
            elif stage == "take_out":
                timer = view["timer"]
                steps = Checklist(TAKE_OUT.names, timer.stage, spin_s=timer.elapsed())
                ov = Overlay(title="Taking it out", layers=(*lifted, steps))
            else:  # "backing", "home", "let_go"
                title = {"backing": "Backing out", "home": "Going home"}.get(stage, "")
                ov = Overlay(title=title, layers=lifted)
            return g.apply(ov)

        def tick(phase):
            now = time.monotonic()
            guide, event = model.update(self.mib.get(now), phase, stick.get(now), now)
            shown[0] = guide
            return event

        def wait(future, phase):
            """Keep the guide live while `future` runs; "exit" if the stick exits first."""
            while not future.done():
                ctx.checkpoint()
                lost = self.base.check()
                if lost:
                    raise EngineError("base_lost", lost)
                event = tick(phase)
                if event and event.kind == "exit":
                    return "exit"
                time.sleep(LOOP_S)
            return future.result()

        moving = Phase.hold_still("Hold still: the arm is moving", exits=())
        feed.set_overlay(overlay)
        hb.start()
        pool = ThreadPoolExecutor(1)
        handed_back = False
        try:
            with ui.overlay_shown():
                feed.start()
                ok, why = self.base.enter(ctx, timeout_s=5.0)  # SHARED: the stick is ours
                if not ok:
                    raise EngineError("base_unavailable", why)
                outcome = "look_again"
                while outcome == "look_again":
                    view["stage"] = "look"
                    ui.send("Looking inside the microwave. Hold still.", [STOP])
                    hb.progress("look_in", 0.0, "moving to look inside")
                    tick(moving)  # cuRobo plans, the driver executes; blocks until there
                    self.arm.go_to_joint_config(TAKE_HOME_JOINTS)
                    got = wait(
                        pool.submit(self._detect, st, ctx),
                        Phase.hold_still("Hold still: looking inside"),
                    )
                    if got == "exit":
                        outcome = "exit"
                        break
                    view["choice"], view["cavity"] = got
                    view["stage"] = "choose"
                    outcome = self._choose(ui, hb, ctx, feed, view["choice"], hot, tick)

                if outcome == "grab":
                    item = view["choice"].selected
                    view["timer"] = StageTimer(TAKE_OUT)
                    view["stage"] = "take_out"
                    tick(moving)
                    ui.send(f"Taking out the {item.label}. Press Stop to stop the arm.", [STOP])
                    self.take_out(item, view["timer"])  # microwave_grab's take_out, with a target
                    ui.notice(f"Holding the {item.label}, out of the microwave.")
                    return {"result": "taken_out", "item": item.label, "instance_id": item.key}

                # the way out (example 05): back out of the doorway, home, let go, hand back
                view["stage"] = "backing"
                tick(moving)
                hb.progress("exiting", 0.0, "backing out")
                self.back_out()  # a straight retreat from the look-in pose, clear of the door
                view["stage"] = "home"
                self.arm.go_to_preset("home")
                view["stage"] = "let_go"
                said = 0.0
                while True:
                    ctx.checkpoint()
                    lost = self.base.check()
                    if lost:
                        raise EngineError("base_lost", lost)
                    event = tick(Phase.let_go())
                    if event and event.kind == "centred":
                        break
                    if time.monotonic() - said > PROGRESS_S:
                        hb.progress("let_go", 0.0, "waiting for the stick to be centred")
                        said = time.monotonic()
                    time.sleep(LOOP_S)

                def ready():  # still centred at the ENABLE (R5)
                    s = stick.get(time.monotonic())
                    return s is None or math.hypot(*s) <= self.gestures.centred_max

                handing_back.set()
                why = self.base.hand_back(ready, ctx.cancelled, timeout_s=10.0)
                handed_back = True
                return {"result": "exit", "driving": "enabled" if not why else why}
        finally:
            if not handed_back:
                self.base.exit()  # release to IDLE; never ENABLE here
            pool.shutdown(wait=False, cancel_futures=True)
            feed.stop()
            renderer.close()
            hb.stop()

    # ---------------------------------------------------------------- the choice

    def _choose(self, ui, hb, ctx, feed, choice, hot, tick):
        """Flicks and taps until Grab, Look again or an exit; returns which."""
        log = self.get_logger()
        sent, said = None, 0.0
        while True:
            ctx.checkpoint()
            lost = self.base.check()
            if lost:  # the user disabled it from the HMI, an e-stop: hold, no ENABLE
                raise EngineError("base_lost", lost)
            if choice.selected is None:
                phase = Phase.press(LOOK_AGAIN)  # nothing inside: every direction exits
            else:
                phase = Phase.press("Grab", choice.steps())  # up and down always exit
            event = tick(phase)
            if event and event.kind == "step":
                choice.step(event.direction)
            elif event and event.kind == "exit":
                return "exit"
            ui_event = ctx.poll_ui_event() or {}
            now = time.monotonic()  # the feed's clock: the tap ripple is timed on it
            if ui_event.get("type") == "button":
                button = ui_event.get("button_id")
                if button == STOP["button_id"]:
                    cancel_own_run(self)
                    ctx.checkpoint()
                if button == GRAB["button_id"] and choice.selected is not None:
                    return "grab"
                if button == AGAIN["button_id"]:
                    return "look_again"  # re-aimed at the selected item if it is cut (peek)
                if button == EXIT["button_id"]:
                    return "exit"
                sent = None  # a button ends the panel's goal: send it again
            tap = tap_of(ui_event)
            if tap and ui_event.get("stream_id", OVERLAY_STREAM_ID) == OVERLAY_STREAM_ID:
                if feed.layout is not None:
                    pick = choice.tap_at(feed.layout, *tap, now)
                    log.info(f"tap {tap[0]}: {pick}")
            say, style = panel_for(choice, hot)
            buttons = [GRAB, AGAIN, EXIT, STOP] if choice.selected else [AGAIN, EXIT, STOP]
            if not panel_open(ctx):
                sent = None
            if (say, style) != sent:  # re-send only on a change: an open panel re-sent flashes
                ui.send(say, buttons, style=style)
                sent = (say, style)
            if now - said > PROGRESS_S:
                hb.progress("choosing", 0.0, title_for(choice))
                said = now
            time.sleep(LOOP_S)

    def _detect(self, st, ctx):
        """SAM 3 on the newest frame: (Choice, the cavity's Shape or None). On the pool thread."""
        msg = st["msg"]
        if msg is None:
            raise EngineError("no_camera", f"no image on {CAMERA}")
        dets, why = detect_on_frame(
            self._sam3,
            self._still_pub,
            msg,
            [CAVITY_PROMPT, *ITEM_PROMPTS],
            score_threshold=0.4,
            cancelled=ctx.cancelled,
        )
        if dets is None:
            raise EngineError("refused", why, recoverable=True)
        masks = masks_from_labels(
            plane_array(dets.label_image), dets.objects, shape=(msg.height, msg.width)
        )
        cavity = max(
            (m for m in masks if m.label == CAVITY_PROMPT), key=lambda m: m.area, default=None
        )
        items = [
            Found(m.box, m.label, m.mask, m.instance_id) for m in masks if m.label != CAVITY_PROMPT
        ]
        opening = cavity.box if cavity is not None else None
        shape = shape_of(cavity.mask, CAVITY_PROMPT) if cavity is not None else None
        return Choice(items, (msg.width, msg.height), opening=opening), shape

    # ------------------------------------------------------------ the engine's own parts, elided

    def base_config(self): ...

    def take_out(self, item, timer): ...  # timer.begin(i) as each step starts, finish() at the end

    def back_out(self): ...


def main():
    run(Capability)
