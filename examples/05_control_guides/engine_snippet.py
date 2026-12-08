"""Example 05 in an engine: a reference sketch, NOT run or imported by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy, rammp_peripheral_interfaces (XYTwist), rammp_base_interfaces (MibStatus), a UI bridge,
RammpUI, the HMI joystick and the MIB. Taking the base into SHARED and handing driving back is
fridge_peering_mode's base_shared.SharedBase (enter / check / exit / hand_back): copy it, it is
not in this package.

What it shows, in execute():
  - the joystick: XYTwist on /rammp/joystick/xy_twist, best effort (a reliable subscription gets
    nothing from the HMI), into a FreshStick (a sample older than 0.25 s is no sample);
  - the base's state: MibStatus on /rammp/mib/status, best effort, subscribed ONCE when the node
    starts (subscriptions made and destroyed per run sometimes never match the MIB);
  - one GuideModel per run, updated by the engine's loop at 30 Hz: it returns the Guide the feed
    draws and the stick's events (step, exit, centred);
  - choose with the stick while the panel waits for Grab (Phase.press with steps); hold a side
    that does not step to exit (R4); the panel's Exit and Stop too;
  - the way out: home by a planned move (Phase.hold_still, no exits), then "Let go of the
    joystick to drive" (Phase.let_go) until the stick has been centred 0.5 s, then the hand-back
    (release to IDLE, ENABLE only while the stick is still centred: R5);
  - Stop, a cancel, an error or losing SHARED: the arm holds, the base is released to IDLE and
    driving is NOT re-enabled (the finally).
"""

import math
import threading
import time

from capability_engine import Action, CapabilityEngine, EngineError, run
from capability_ui import STOP, RunUI, cancel_own_run

from ramms_ui_tools import Box, Overlay, make_renderer
from ramms_ui_tools.gestures import DOWN, LEFT, RIGHT, FreshStick, GestureParams
from ramms_ui_tools.guides import GuideModel, Phase, base_state, guide_for
from ramms_ui_tools.ros import Heartbeat, overlay_feed, subscribe_camera

from .base_shared import SharedBase  # fridge_peering_mode's, copied

NAME = "Pick a shelf item"
GRAB = {"button_id": "grab", "label": "Grab"}
EXIT = {"button_id": "exit", "label": "Exit"}
PANEL_SIDE = DOWN  # RammpUI portrait: the button panel is below the camera panel
LOOP_S = 1 / 30  # the stick's rate
PROGRESS_S = 5.0  # R6: progress at least this often from every loop that waits on the stick
NO_STICK_S = 3.0  # no joystick this long while waiting to hand back: leave the base IDLE
MIB_TIMEOUT_S = 1.5  # MibStatus ticks at 2 Hz


class MibWatch:
    """The base's state from /rammp/mib/status (best effort), None once stale."""

    def __init__(self, node):
        from rammp_base_interfaces.msg import MibStatus
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1
        )
        self._last = None  # (system_state, monotonic)
        node.create_subscription(MibStatus, "/rammp/mib/status", self._on_status, qos)

    def _on_status(self, msg):  # on the executor: never block
        self._last = (int(msg.system_state), time.monotonic())

    def get(self, now: float):
        """A guides base state name ("shared", "enabled", "idle", "estop", ...) or None."""
        last = self._last
        if last is None or now - last[1] > MIB_TIMEOUT_S:
            return None
        return base_state(last[0])


class Capability(CapabilityEngine):
    display_name = NAME
    perception_classes = []
    required_resources = ["arm"]
    actions = [Action("pick", "Pick a shelf item with the joystick", params_schema={})]

    def __init__(self):
        super().__init__("pick_shelf_item")
        self.mib = MibWatch(self)  # once, for the node's life
        self.base = SharedBase(self, self.base_config())  # its endpoints are made once too
        self.gestures = GestureParams()  # fire 0.5, rearm 0.2, exit 1.5 s, centred 0.05 / 0.5 s

    def execute(self, action_id, params, ctx):
        from rammp_peripheral_interfaces.msg import XYTwist
        from rclpy.qos import qos_profile_sensor_data

        log = self.get_logger()
        ui = RunUI(ctx, NAME, cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=24.0, aspect=1.0, height=720, renderer=renderer, logger=log)
        subscribe_camera(self, feed, "/wrist/color/image_raw")
        stick = FreshStick(timeout_s=0.25)
        self.create_action_subscription(
            XYTwist,
            "/rammp/joystick/xy_twist",
            lambda m: stick.put(m.x, m.y, time.monotonic()),  # x + right, y + up, [-1, 1]
            qos_profile_sensor_data,
        )

        items = self.items_in_view()  # [(xyxy, label)], from the perception already running
        k = [0]
        model = GuideModel(NAME, self.gestures, panel_side=PANEL_SIDE)
        shown = [guide_for(None, Phase.driving(), None, 0.0, engine=NAME)]
        handing_back = threading.Event()

        def scene() -> Overlay:
            boxes = tuple(Box(b, label, i == k[0]) for i, (b, label) in enumerate(items))
            return Overlay(title=items[k[0]][1].capitalize() if items else "", boxes=boxes)

        def overlay(now):  # the feed's thread: cheap; only the Overlay goes to the worker
            g = shown[0]
            if handing_back.is_set():  # the loop is blocked in hand_back(): follow the base live
                g = guide_for(
                    self.mib.get(now), Phase.let_go(), stick.get(now), now, engine=NAME, centred=1
                )
            return g.apply(scene())

        def tick(phase):
            """One pass of a loop: the guide for now, and the stick's event."""
            now = time.monotonic()
            guide, event = model.update(self.mib.get(now), phase, stick.get(now), now)
            shown[0] = guide
            return event

        def steps():
            s = {}
            if k[0] > 0:
                s[LEFT] = "item"
            if k[0] < len(items) - 1:
                s[RIGHT] = "item"
            return s  # up, down and the ends exit (R4)

        feed.set_overlay(overlay)
        hb.start()
        handed_back = False
        try:
            with ui.overlay_shown():
                feed.start()
                ok, why = self.base.enter(ctx, timeout_s=5.0)  # SHARED: the stick is ours
                if not ok:
                    raise EngineError("base_unavailable", why)
                if not items:
                    raise EngineError("nothing_found", "Nothing to pick")
                ui.send("Choose with the joystick, then press Grab.", [GRAB, EXIT, STOP])
                choice, said = None, 0.0
                while choice is None:
                    ctx.checkpoint()  # Stop / a cancel raises here
                    lost = self.base.check()
                    if lost:  # the user disabled it from the HMI, an e-stop: hold, no ENABLE
                        raise EngineError("base_lost", lost)
                    event = tick(Phase.press("Grab", steps()))
                    if event and event.kind == "step":
                        k[0] += -1 if event.direction == LEFT else 1
                    elif event and event.kind == "exit":
                        choice = "exit"
                    ui_event = ctx.poll_ui_event()
                    if ui_event and ui_event.get("type") == "button":
                        button = ui_event.get("button_id")
                        if button == STOP["button_id"]:
                            cancel_own_run(self)
                            ctx.checkpoint()
                        if button in (GRAB["button_id"], EXIT["button_id"]):
                            choice = button
                        else:  # a button ends the panel's goal: reopen it
                            ui.send(
                                "Choose with the joystick, then press Grab.", [GRAB, EXIT, STOP]
                            )
                    if time.monotonic() - said > PROGRESS_S:
                        hb.progress("choosing", 0.0, f"{items[k[0]][1]} selected")
                        said = time.monotonic()
                    time.sleep(LOOP_S)

                if choice == "grab":
                    tick(Phase.hold_still("Hold still: the arm is moving", exits=()))
                    self.grab(items[k[0]])  # a planned move; ends holding, base still SHARED
                    return {"result": "grabbed", "item": items[k[0]][1]}

                # the way out: home, then let go, then driving back
                tick(Phase.hold_still("Going home: the arm is moving", exits=()))
                hb.progress("exiting", 0.0, "going home")
                self.arm.go_to_preset("home")  # cuRobo plans, the driver executes
                last_stick, said = time.monotonic(), 0.0
                while True:
                    ctx.checkpoint()
                    lost = self.base.check()
                    if lost:
                        raise EngineError("base_lost", lost)
                    event = tick(Phase.let_go())
                    if event and event.kind == "centred":
                        break
                    now = time.monotonic()
                    if stick.get(now) is not None:
                        last_stick = now
                    elif now - last_stick > NO_STICK_S:  # the finally leaves the base IDLE
                        return {"result": "exit", "driving": "no joystick: left IDLE"}
                    if now - said > PROGRESS_S:
                        hb.progress("let_go", 0.0, "waiting for the stick to be centred")
                        said = now
                    time.sleep(LOOP_S)

                def ready():  # still centred at the ENABLE (no sample: the MIB may stop in IDLE)
                    s = stick.get(time.monotonic())
                    return s is None or math.hypot(*s) <= self.gestures.centred_max

                handing_back.set()
                why = self.base.hand_back(ready, ctx.cancelled, timeout_s=10.0)
                handed_back = True
                return {"result": "exit", "driving": "enabled" if not why else why}
        finally:
            if not handed_back:
                self.base.exit()  # release to IDLE; never ENABLE here
            feed.stop()
            renderer.close()
            hb.stop()

    # the engine's own parts, elided
    def base_config(self): ...

    def items_in_view(self): ...

    def grab(self, item): ...


def main():
    run(Capability)
