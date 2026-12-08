"""Example 00 in an engine: a reference sketch, NOT run by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy and sensor_msgs, a UI bridge and RammpUI. Image taps need capability_engine from `dev`
(ctx.poll_ui_event() returning {"type": "image_tapped", ...}); older engines drop them.

What it shows, in execute():
  - the overlay feed: the camera topic in, our frame out on ctx.publish_overlay_image, drawn in a
    worker process at 24 Hz;
  - the camera panel opened and closed on every exit path (RunUI.overlay_shown());
  - the side panel carrying the buttons (RunUI.send), its message and Stop;
  - the engine's own loop updating the overlay (set_overlay) and reading events: a tap on the
    feed mapped back to source pixels (feed.to_source), a button ending the loop;
  - Heartbeat, so a long wait for the user is not taken for a silent run (120 s);
  - everything stopped in a finally, the renderer's worker included.
"""

import time

from capability_engine import Action, CapabilityEngine, run
from capability_ui import STOP, RunUI, cancel_own_run

from ramms_ui_tools import Box, Overlay, make_renderer
from ramms_ui_tools.ros import Heartbeat, overlay_feed, subscribe_camera, tap_of

DONE = {"button_id": "done", "label": "Done"}
SCAN_PERIOD_S = 1.5


class Capability(CapabilityEngine):
    display_name = "Canvas demo"
    perception_classes = []
    required_resources = []  # nothing moves
    actions = [
        Action(
            "show_canvas",
            "Show the camera canvas",
            params_schema={
                "type": "object",
                "properties": {
                    "camera_topic": {"type": "string", "default": "/wrist/color/image_raw"},
                    "timeout_s": {"type": "number", "default": 300.0},
                },
            },
        )
    ]

    def __init__(self):
        super().__init__("canvas_demo")

    def execute(self, action_id, params, ctx):
        log = self.get_logger()
        ui = RunUI(ctx, "Canvas demo", cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)
        # one worker process per run here; an engine that runs often can keep one for its life
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=24.0, aspect=1.0, height=720, renderer=renderer, logger=log)
        subscribe_camera(self, feed, params.get("camera_topic", "/wrist/color/image_raw"))
        taps = []  # source pixels the user tapped

        def overlay(now):  # called on the feed's thread every tick: keep it cheap and pure
            if not taps:
                return Overlay(
                    scanning=(now % SCAN_PERIOD_S) / SCAN_PERIOD_S,
                    scan_text="Tap the picture",
                    message="Tap anywhere on the image",
                )
            x, y = taps[-1]
            mark = Box((x - 20, y - 20, x + 20, y + 20), f"tap {len(taps)}", selected=True)
            return Overlay(title="You tapped here", boxes=(mark,), message="Tap again, or Done")

        # The function runs here, on the feed's thread; only the Overlay it returns goes to the
        # worker process (pickled). So it may read engine state, but keep it fast.

        feed.set_overlay(overlay)
        hb.start()
        try:
            with ui.overlay_shown():
                feed.start()
                # A panel must be open for taps to arrive: RammpUI's taps go to the open
                # RequestUserInput goal. A button press ends that goal; send again to reopen.
                ui.send("Tap the camera image. Done when finished.", [DONE, STOP])
                hb.progress("waiting", 0.0, "Waiting for taps")
                deadline = time.monotonic() + float(params.get("timeout_s", 300.0))
                while time.monotonic() < deadline:
                    ctx.checkpoint()  # raises Cancelled on Stop / an orchestrator cancel
                    event = ctx.poll_ui_event()  # one slot: poll often or taps are lost
                    if event and event.get("type") == "button":
                        if event.get("button_id") == STOP["button_id"]:
                            cancel_own_run(self)
                            ctx.checkpoint()
                        if event.get("button_id") == DONE["button_id"]:
                            break
                    tap = tap_of(event)
                    if tap is not None:
                        p = feed.to_source(*tap)  # None: a band or the letterbox
                        if p is not None:
                            taps.append(p)
                            log.info(f"tap at source pixel ({p[0]:.0f}, {p[1]:.0f})")
                    time.sleep(0.05)
        finally:
            feed.stop()
            renderer.close()
            hb.stop()
        return {"taps": [list(p) for p in taps]}


def main():
    run(Capability)
