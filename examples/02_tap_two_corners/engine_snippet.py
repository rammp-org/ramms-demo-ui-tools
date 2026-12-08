"""Example 02 in an engine: two taps mark a box; SAM 3's best mask in it, or a depth cut. A
reference sketch, NOT run by the tests.

It needs the RAMMP stack: capability_engine (from `dev`, for image taps) and capability_ui
(rammp-kitchen-capability-engines), rclpy, sensor_msgs, rammp_perception_interfaces, SAM 3's node,
a UI bridge and RammpUI, and a depth image ALIGNED TO COLOUR (same pixels as the colour image).

What it shows, in execute():
  - the overlay feed, drawn in a worker process; the colour frame and the depth frame nearest it
    in time held still together;
  - one SAM 3 Detect on that frame (taps.detect_on_frame) under RunUI.motion (Stop works), then
    the feed frozen on it;
  - a tap loop: the first tap a corner marker, the second the box, resolved at once to SAM 3's
    best mask in it (taps.best_in_box) or a depth cut (taps.depth_cut); a third tap starts again;
  - Confirm (once the box found something), Clear, Stop on the panel, re-sent only on a change.
Nothing moves.
"""

import time
from collections import deque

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
    BoxPicker,
    detect_on_frame,
    masks_from_labels,
    plane_array,
)

CONFIRM = {"button_id": "confirm", "label": "Confirm"}
CLEAR = {"button_id": "clear", "label": "Clear"}
POLL_S = 0.05
SCAN_PERIOD_S = 1.5
SYNC_S = 0.1  # a depth frame within this of the colour frame's stamp is its depth
PROMPTS = ["food container", "can", "cup", "bowl", "bottle"]


def stamp_s(msg) -> float:
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


class Capability(CapabilityEngine):
    display_name = "Box to pick"
    perception_classes = []
    required_resources = []
    actions = [
        Action(
            "pick_by_box",
            "Tap two corners round an object to pick it",
            params_schema={
                "type": "object",
                "properties": {
                    "prompts": {"type": "array", "items": {"type": "string"}, "default": PROMPTS},
                    "camera_topic": {"type": "string", "default": "/wrist_camera/color/image_raw"},
                    "depth_topic": {
                        "type": "string",
                        "default": "/wrist_camera/aligned_depth_to_color/image_raw",
                    },
                    "score_threshold": {"type": "number", "default": 0.3},
                    "depth_band_m": {"type": "number", "default": 0.04},
                    "timeout_s": {"type": "number", "default": 300.0},
                },
            },
        )
    ]

    def __init__(self):
        super().__init__("box_pick_demo")
        self._sam3 = self.create_client(
            Detect, SAM3_SERVICE, callback_group=ReentrantCallbackGroup()
        )
        self._still_pub = self.create_publisher(Image, "~/box_image", qos_profile_sensor_data)

    def execute(self, action_id, params, ctx):
        log = self.get_logger()
        ui = RunUI(ctx, "Box to pick", cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=24.0, aspect=1.0, height=720, renderer=renderer, logger=log)
        st = {"latest": None, "frozen": False, "picker": None, "depths": deque(maxlen=30)}

        def on_image(msg):
            st["latest"] = msg
            if not st["frozen"]:
                feed.set_source(msg)

        def on_depth(msg):
            st["depths"].append(msg)

        qos = qos_profile_sensor_data
        color = params.get("camera_topic", "/wrist_camera/color/image_raw")
        depth_topic = params.get("depth_topic", "/wrist_camera/aligned_depth_to_color/image_raw")
        self.create_action_subscription(Image, color, on_image, qos)
        self.create_action_subscription(Image, depth_topic, on_depth, qos)

        def overlay(now):
            picker = st["picker"]
            if picker is None:
                return Overlay(
                    scanning=(now % SCAN_PERIOD_S) / SCAN_PERIOD_S,
                    scan_text="Finding objects",
                    message="Hold still",
                )
            return Overlay(
                title="Box an object", message=picker.message(), layers=picker.layers(now)
            )

        feed.set_overlay(overlay)
        hb.start()
        try:
            with ui.overlay_shown():
                feed.start()
                still, depth = self._wait_for_frames(st, ctx)
                dets = ui.motion(
                    "Finding objects. Hold still.", lambda: self._detect(still, params, ctx)
                )
                st["frozen"] = True
                feed.set_source(still)
                shape = (still.height, still.width)
                masks = masks_from_labels(plane_array(dets.label_image), dets.objects, shape=shape)
                # depth_cut takes uint16 mm or float32 m; aligned depth may be another size
                picker = st["picker"] = BoxPicker(
                    masks,
                    None if depth is None else plane_array(depth),
                    shape=shape,
                    band_m=float(params.get("depth_band_m", 0.04)),
                )
                if depth is None:
                    log.warning("no depth frame near the colour frame: SAM 3's masks only")
                return self._tap_loop(ui, hb, ctx, feed, picker, params)
        except EngineError as error:
            ui.error(f"Couldn't pick: {error}.")
            raise
        finally:
            feed.stop()
            renderer.close()
            hb.stop()

    def _wait_for_frames(self, st, ctx, timeout_s=3.0):
        """The newest colour frame and the depth frame nearest it (None if none within SYNC_S)."""
        deadline = time.monotonic() + timeout_s
        while st["latest"] is None:
            ctx.checkpoint()
            if time.monotonic() > deadline:
                raise EngineError("no camera image")
            time.sleep(POLL_S)
        still = st["latest"]
        time.sleep(SYNC_S)  # let the depth frame of the same instant arrive
        depths = list(st["depths"])
        best = min(depths, key=lambda d: abs(stamp_s(d) - stamp_s(still)), default=None)
        if best is None or abs(stamp_s(best) - stamp_s(still)) > SYNC_S:
            best = None
        return still, best

    def _detect(self, still, params, ctx):
        dets, why = detect_on_frame(
            self._sam3,
            self._still_pub,
            still,
            params.get("prompts") or PROMPTS,
            score_threshold=float(params.get("score_threshold", 0.3)),
            cancelled=ctx.cancelled,
        )
        ctx.checkpoint()
        if dets is None:
            raise EngineError(why)
        return dets

    def _tap_loop(self, ui, hb, ctx, feed, picker, params):
        log = self.get_logger()
        shown = None

        def panel():
            nonlocal shown
            buttons = ([CONFIRM] if picker.result is not None else []) + [CLEAR, STOP]
            content = (picker.message(), tuple(b["button_id"] for b in buttons))
            if content != shown:
                ui.send(picker.message(), buttons)
                shown = content

        panel()
        hb.progress("waiting", 0.0, "Waiting for taps")
        deadline = time.monotonic() + float(params.get("timeout_s", 300.0))
        while time.monotonic() < deadline:
            ctx.checkpoint()
            event = ctx.poll_ui_event() or {}
            if event.get("type") == "button":
                button = event.get("button_id")
                if button == STOP["button_id"]:
                    cancel_own_run(self)
                    ctx.checkpoint()
                if button == CONFIRM["button_id"] and picker.result is not None:
                    m = picker.result
                    log.info(f"box {picker.corners.box} -> {picker.how}: {m.label}, {m.area} px")
                    return {
                        "source": picker.how,  # "sam3" or "depth"
                        "instance_id": m.instance_id,
                        "perception_class": m.label,
                        "box": list(m.box),  # the mask's extent, camera px
                        "drawn_box": list(picker.corners.box),
                        "mask_px": m.area,
                    }
                if button == CLEAR["button_id"]:
                    picker.clear()
                shown = None  # a button press ends the panel's goal
            stream = event.get("stream_id", OVERLAY_STREAM_ID)
            tap = tap_of(event) if stream == OVERLAY_STREAM_ID else None
            if tap is not None:
                p = feed.to_source(*tap)  # a corner on a band or the letterbox is ignored
                if p is not None:
                    state = picker.tap(p, time.monotonic())  # resolves the box: a few ms
                    log.info(f"corner at ({p[0]:.0f}, {p[1]:.0f}): {state} {picker.how}")
            if not panel_open(ctx):
                shown = None
            panel()
            time.sleep(POLL_S)
        raise EngineError("no object confirmed in time")


def main():
    run(Capability)
