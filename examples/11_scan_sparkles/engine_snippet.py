"""Example 11 in an engine: the scan with gold sparkles on the edges the line passes. A reference
sketch, NOT run or imported by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy, sensor_msgs, rammp_perception_interfaces (SAM 3's Detect), a UI bridge and RammpUI. The
wrist camera is /wrist_camera/color/image_raw and SAM 3 is /perception/sam3/detect (names from the
repo on 2026-12-08; see example 06).

What it shows, in execute():
  - the effect turned on for the scanning phase only: `Overlay(scanning=phase,
    scan_sparkles=SPARKLES)`. Nothing else changes: the edges are found in the worker from the
    frame it is drawing, so no edge map, mask or point list travels with the Overlay;
  - three action parameters: `sparkles` (the off switch), `sparkle_density` (0 is the glow
    alone) and `reduced_motion` (a still gold glow on the outlines, no particles), set once per
    run into one frozen ScanSparkles;
  - the scan ending the moment there is something to choose: the Overlay that shows the boxes
    has no `scanning`, so no gold. render() also refuses the sparkles while a box is selected or
    a countdown runs, so a mistake can't put scan gold next to the selected item's yellow;
  - drawn in a worker process (make_renderer(process=True); a Feed's default too): the effect
    is ~3 ms a frame there on the Jetson, but drawn in the engine's own process next to a busy
    executor it costs hundreds of ms (docs/performance.md; README "Cost"). On the robot prefer
    feedproc.FeedProcess, which also moves the camera subscription and publishing out of the
    engine's process: Scanning(Overlay(..., scan_sparkles=fx), SCAN_S) replaces overlay() below
    (docs/api.md, "The feed process").
"""

import time
from concurrent.futures import ThreadPoolExecutor

from capability_engine import Action, CapabilityEngine, run
from capability_ui import STOP, RunUI, cancel_own_run

from ramms_ui_tools import Box, Overlay, make_renderer
from ramms_ui_tools.ros import Heartbeat, overlay_feed, subscribe_camera
from ramms_ui_tools.sparkles import ScanSparkles

SCAN_S = 1.5  # one sweep (the fridge feed's SCAN_PERIOD_S)
CAMERA = "/wrist_camera/color/image_raw"


class Capability(CapabilityEngine):
    display_name = "Look inside"
    perception_classes = ["food container", "bowl", "mug"]
    required_resources = []  # this sketch only looks; the arm's move is example 06's
    actions = [
        Action(
            "look_inside",
            "Look inside and find the items",
            params_schema={
                "type": "object",
                "properties": {
                    "sparkles": {"type": "boolean", "default": True},
                    "sparkle_density": {"type": "number", "default": 1.0},
                    "reduced_motion": {"type": "boolean", "default": False},
                },
            },
        )
    ]

    def __init__(self):
        super().__init__("look_inside")

    def execute(self, action_id, params, ctx):
        log = self.get_logger()
        ui = RunUI(ctx, "Look inside", cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)
        renderer = make_renderer(process=True)  # the effect belongs in the worker
        feed = overlay_feed(ctx, hz=24.0, aspect=1.0, height=720, renderer=renderer, logger=log)
        subscribe_camera(self, feed, CAMERA)

        # Built once: frozen and picklable; render() fills in the phase from Overlay.scanning.
        fx = params.get("sparkles", True) and ScanSparkles(
            seed=0,  # the same sites every run: the look is repeatable on a demo
            density=float(params.get("sparkle_density", 1.0)),
            reduced_motion=bool(params.get("reduced_motion", False)),
        )
        view = {"stage": "scan", "boxes": ()}

        def overlay(now):  # the feed's thread, every tick: cheap; only the Overlay is pickled
            if view["stage"] == "scan":
                return Overlay(
                    scanning=(now % SCAN_S) / SCAN_S,
                    scan_text="Looking inside",
                    scan_sparkles=fx,  # False: the plain scan line
                )
            # something to choose: no scan, no gold; the first box selected (yellow)
            return Overlay(title="Pick an item", boxes=view["boxes"], hints=("< > item",))

        feed.set_overlay(overlay)
        hb.start()
        pool = ThreadPoolExecutor(max_workers=1)
        try:
            with ui.overlay_shown():
                feed.start()
                ui.send("Looking inside. Hold still.", [STOP])
                hb.progress("scanning", 0.0, "Looking inside")
                found = pool.submit(self.detect)  # SAM 3 on the newest frame, off the loop
                while not found.done():
                    ctx.checkpoint()  # Stop / cancel: the feed keeps scanning meanwhile
                    time.sleep(0.05)
                boxes = found.result()
                view["boxes"] = tuple(
                    Box(xyxy, label, selected=(i == 0)) for i, (xyxy, label) in enumerate(boxes)
                )
                view["stage"] = "choose"  # the scan (and its sparkles) ends here
                # ... the choice, as in example 06
        finally:
            pool.shutdown(wait=False, cancel_futures=True)
            feed.stop()
            renderer.close()
            hb.stop()
        return {"found": len(view["boxes"])}

    def detect(self):
        """SAM 3 on the newest wrist frame: [(xyxy, label)]. Example 06 keeps the newest Image
        message from its own subscription and calls taps.detect_on_frame on it."""
        raise NotImplementedError


def main():
    run(Capability)
