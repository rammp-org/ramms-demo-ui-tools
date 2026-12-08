"""Example 01 in an engine: tap the feed to pick a mask. A reference sketch, NOT run by the tests.

It needs the RAMMP stack: capability_engine (from `dev`, for image taps) and capability_ui
(rammp-kitchen-capability-engines), rclpy, sensor_msgs, rammp_perception_interfaces, SAM 3's node,
a UI bridge and RammpUI.

What it shows, in execute():
  - the overlay feed (wrist camera in, our frame out), drawn in a worker process at 24 Hz;
  - one SAM 3 Detect on the frame the user sees (taps.detect_on_frame publishes that frame as
    Detect's image_topic), under RunUI.motion so Stop works while it runs; the feed then freezes
    on that frame, so the masks stay on what they cover;
  - a tap loop of its own (RunUI.ask() ignores image taps): poll_ui_event() at 20 Hz, a tap mapped
    to camera pixels with feed.to_source(), the mask under it picked (taps.MaskPicker);
  - the panel re-sent only when its content changes: message, Confirm (once something is picked),
    Clear, Stop;
  - everything stopped in a finally, the worker included. Nothing moves.
"""

import time

from capability_engine import Action, CapabilityEngine, EngineError, run
from capability_ui import STOP, RunUI, cancel_own_run, panel_open
from rammp_perception_interfaces.srv import Detect
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from ramms_ui_tools import Overlay, make_renderer
from ramms_ui_tools.ros import OVERLAY_STREAM_ID, Heartbeat, overlay_feed, tap_of
from ramms_ui_tools.taps import (
    SAM3_SERVICE,
    MaskPicker,
    detect_on_frame,
    frame_point,
    masks_from_labels,
    plane_array,
    source_radius,
)

CONFIRM = {"button_id": "confirm", "label": "Confirm"}
CLEAR = {"button_id": "clear", "label": "Clear"}
POLL_S = 0.05  # poll_ui_event() keeps only the latest event: poll often or taps are lost
SCAN_PERIOD_S = 1.5


class Capability(CapabilityEngine):
    display_name = "Tap to pick"
    perception_classes = []
    required_resources = []  # nothing moves
    actions = [
        Action(
            "pick_by_tap",
            "Tap an object on the camera to pick it",
            params_schema={
                "type": "object",
                "properties": {
                    "prompts": {
                        "type": "array",
                        "items": {"type": "string"},
                        "default": ["food container", "can", "cup", "bowl", "bottle"],
                    },
                    "camera_topic": {"type": "string", "default": "/wrist_camera/color/image_raw"},
                    "score_threshold": {"type": "number", "default": 0.3},
                    "timeout_s": {"type": "number", "default": 300.0},
                },
            },
        )
    ]

    def __init__(self):
        super().__init__("tap_pick_demo")
        self._sam3 = self.create_client(
            Detect, SAM3_SERVICE, callback_group=ReentrantCallbackGroup()
        )
        # SAM 3 detects the next frame on its image_topic: we send it the frame we froze
        self._still_pub = self.create_publisher(Image, "~/tap_image", qos_profile_sensor_data)

    def execute(self, action_id, params, ctx):
        log = self.get_logger()
        ui = RunUI(ctx, "Tap to pick", cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=24.0, aspect=1.0, height=720, renderer=renderer, logger=log)
        st = {"latest": None, "frozen": False, "picker": None}

        def on_image(msg):  # on the executor: store, never block
            st["latest"] = msg
            if not st["frozen"]:
                feed.set_source(msg)

        self.create_action_subscription(
            Image,
            params.get("camera_topic", "/wrist_camera/color/image_raw"),
            on_image,
            qos_profile_sensor_data,
        )

        def overlay(now):  # the feed's thread, every tick: cheap; only the Overlay is pickled
            picker = st["picker"]
            if picker is None:
                return Overlay(
                    scanning=(now % SCAN_PERIOD_S) / SCAN_PERIOD_S,
                    scan_text="Finding objects",
                    message="Hold still",
                )
            return Overlay(title="Tap to pick", message=picker.message(), layers=picker.layers(now))

        feed.set_overlay(overlay)
        hb.start()
        try:
            with ui.overlay_shown():
                feed.start()
                still = self._wait_for_frame(st, ctx)
                dets = ui.motion(
                    "Finding objects. Hold still.",
                    lambda: self._detect(still, params, ctx),
                )
                st["frozen"] = True
                feed.set_source(still)  # the masks are this frame's: show it, not the live one
                masks = masks_from_labels(
                    plane_array(dets.label_image), dets.objects, shape=(still.height, still.width)
                )
                if not masks:
                    raise EngineError("SAM 3 found none of the objects asked for")
                picker = st["picker"] = MaskPicker(masks)
                return self._tap_loop(ui, hb, ctx, feed, picker, params)
        except EngineError as error:
            ui.error(f"Couldn't pick: {error}.")
            raise
        finally:
            feed.stop()
            renderer.close()
            hb.stop()

    def _wait_for_frame(self, st, ctx, timeout_s=3.0):
        deadline = time.monotonic() + timeout_s
        while st["latest"] is None:
            ctx.checkpoint()
            if time.monotonic() > deadline:
                raise EngineError("no camera image")
            time.sleep(POLL_S)
        return st["latest"]

    def _detect(self, still, params, ctx):
        dets, why = detect_on_frame(
            self._sam3,
            self._still_pub,
            still,
            params.get("prompts") or ["food container", "can", "cup", "bowl", "bottle"],
            score_threshold=float(params.get("score_threshold", 0.3)),
            cancelled=ctx.cancelled,
        )
        ctx.checkpoint()  # a Stop during the detect raises Cancelled here
        if dets is None:
            raise EngineError(why)
        return dets

    def _tap_loop(self, ui, hb, ctx, feed, picker, params):
        log = self.get_logger()
        shown = None

        def panel():  # re-send only on a change: re-sending an open panel makes it flash
            nonlocal shown
            buttons = ([CONFIRM] if picker.choice else []) + [CLEAR, STOP]
            content = (picker.message(), tuple(b["button_id"] for b in buttons))
            if content != shown:
                ui.send(picker.message(), buttons)
                shown = content

        panel()
        hb.progress("waiting", 0.0, "Waiting for a tap")
        deadline = time.monotonic() + float(params.get("timeout_s", 300.0))
        while time.monotonic() < deadline:
            ctx.checkpoint()
            event = ctx.poll_ui_event() or {}
            now = time.monotonic()  # the feed's clock (its default): ripples are timed on it
            if event.get("type") == "button":
                button = event.get("button_id")
                if button == STOP["button_id"]:
                    cancel_own_run(self)
                    ctx.checkpoint()
                if button == CONFIRM["button_id"] and picker.choice is not None:
                    m = picker.choice
                    log.info(f"picked {m.instance_id} ({m.label}, {m.area} px)")
                    return {
                        "instance_id": m.instance_id,
                        "perception_class": m.label,
                        "score": m.score,
                        "box": list(m.box),
                        "mask_px": m.area,
                    }
                if button == CLEAR["button_id"]:
                    picker.clear()
                shown = None  # a button press ends the panel's goal: send it again
            tap = (
                tap_of(event)
                if event.get("stream_id", OVERLAY_STREAM_ID) == OVERLAY_STREAM_ID
                else None
            )
            if tap is not None and feed.layout is not None:
                p = feed.to_source(*tap)  # None: a band or the letterbox
                if p is None:
                    picker.off_image(frame_point(feed.layout, *tap), now)
                else:
                    pick = picker.tap(p, now, source_radius(feed.layout))
                    log.info(f"tap at ({p[0]:.0f}, {p[1]:.0f}): {pick}")
            if not panel_open(ctx):
                shown = None
            panel()
            time.sleep(POLL_S)
        raise EngineError("no object confirmed in time")


def main():
    run(Capability)
