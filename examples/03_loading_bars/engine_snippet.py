"""Example 03 in an engine: a reference sketch, NOT run by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy and sensor_msgs, a UI bridge and RammpUI. The four step bodies (_plan, _detect, _move,
_scan) are stubs: put the engine's own cuRobo plan, SAM 3 Detect call, driver move and scan there.

What it shows, in execute():
  - Steps with expected durations, and a StageTimer the loop moves along (begin(i), finish());
  - the side panel's native bar sent once per step (Steps.panel, an explicit scale), Stop always
    there, under RunUI.motion so Stop works while a step blocks;
  - ctx.progress through Heartbeat once per step: the orchestrator cancels a run silent for 120
    s, and one SAM 3 call or a long move blocks this loop;
  - the overlay feed as a function of time: the checklist, the band bar estimated from the timer,
    a wait pill counting seconds while nothing visible happens. The function runs on the feed's
    thread, so it keeps moving while execute() is blocked in a step;
  - the scan line during the scan (the "camera is looking" indicator), the bar beside it;
  - a failure marked on the checklist before the error notice; everything stopped in a finally.
"""

from capability_engine import Action, CapabilityEngine, EngineError, run
from capability_ui import STOP, RunUI, cancel_own_run

from ramms_ui_tools import Box, Overlay, make_renderer
from ramms_ui_tools.progress import (
    FRACTION,
    Checklist,
    ProgressBar,
    StageTimer,
    Steps,
    WaitPill,
    elapsed_label,
    panel_progress,
)
from ramms_ui_tools.ros import Heartbeat, overlay_feed, subscribe_camera

# Expected durations (s) from the logs, not hopes: they weight the bar and set its pace.
STEPS = Steps(("Planning", "Detecting", "Moving", "Scanning"), expected_s=(1.0, 2.0, 4.0, 8.0))
# The waits with nothing to watch get a pill counting seconds.
WAITING = {0: "Planning the move", 1: "Waiting for SAM 3"}
# The scale RammpUI's panel widget expects: FRACTION per the bridge schema (0-1). Check the widget
# you target; the fridge_ui_demo mock's widget takes PERCENT (0-100). Nothing rescales in between.
PANEL_SCALE = FRACTION
SCAN_PERIOD_S = 1.5


class Capability(CapabilityEngine):
    display_name = "Loading bars demo"
    perception_classes = []
    required_resources = ["arm"]
    actions = [
        Action(
            "fetch_with_progress",
            "Find and reach an item, showing progress",
            params_schema={
                "type": "object",
                "properties": {
                    "prompt": {"type": "string", "default": "can"},
                    "camera_topic": {"type": "string", "default": "/wrist/color/image_raw"},
                },
            },
        )
    ]

    def __init__(self):
        super().__init__("loading_bars_demo")

    def execute(self, action_id, params, ctx):
        log = self.get_logger()
        ui = RunUI(ctx, "Get the item", cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=24.0, aspect=1.0, height=720, renderer=renderer, logger=log)
        subscribe_camera(self, feed, params.get("camera_topic", "/wrist/color/image_raw"))
        timer = StageTimer(STEPS)
        # written by this loop, read by the feed thread: replace values, never mutate them
        shown = {"boxes": (), "failed": False}

        def overlay(now):  # the feed thread, every tick: cheap, and only reads
            i = timer.stage
            if timer.done:
                return Overlay(
                    title=ui.title,
                    boxes=shown["boxes"],
                    layers=(
                        Checklist(STEPS.names, i),
                        ProgressBar(1.0, "Done", elapsed_label(timer.total(now))),
                    ),
                )
            e = timer.elapsed(now)
            failed = shown["failed"]
            waiting = i in WAITING and not failed
            layers = [
                Checklist(STEPS.names, i, spin_s=e, failed=failed),
                ProgressBar(
                    timer.fraction(now),
                    "Stopped" if failed else STEPS.label(i, " · "),
                    "" if waiting else elapsed_label(timer.total(now)),
                ),
            ]
            if waiting:
                layers.append(WaitPill(WAITING[i], elapsed_s=e))
            scanning = STEPS.names[i] == "Scanning" and not failed
            return Overlay(
                title=ui.title,
                boxes=shown["boxes"],
                scanning=(e % SCAN_PERIOD_S) / SCAN_PERIOD_S if scanning else None,
                layers=tuple(layers),
            )

        def step(i):
            """Step i begins: the timer, the panel (one send per step), the orchestrator."""
            ctx.checkpoint()  # raises Cancelled on Stop / an orchestrator cancel
            timer.begin(i)
            ui.send(STEPS.label(i), [STOP], progress=STEPS.panel(i, scale=PANEL_SCALE))
            hb.progress(STEPS.names[i], STEPS.fraction(i), STEPS.label(i), pausable=False)

        def steps():
            step(0)
            plan = self._plan(params)  # cuRobo: 0.5-1 s
            step(1)
            found = self._detect(params.get("prompt", "can"))  # SAM 3: 0.3 s to a few s
            shown["boxes"] = tuple(
                Box(xyxy, label, i == 0) for i, (xyxy, label) in enumerate(found)
            )
            step(2)
            self._move(plan)  # seconds; the driver executes the planned trajectory
            step(3)
            self._scan()  # 5-10 s
            timer.finish()  # the only place the bar reaches 1
            done = panel_progress(1.0, scale=PANEL_SCALE, phase="done", message="Done")
            ui.send("Done", [STOP], progress=done)
            hb.progress("done", 1.0, "Done", pausable=False)
            return found

        feed.set_overlay(overlay)
        hb.start()
        try:
            with ui.overlay_shown():
                feed.start()
                try:
                    found = ui.motion(STEPS.label(0), steps)
                except EngineError as error:
                    shown["failed"] = True  # the checklist marks the step that failed
                    ui.error(f"{STEPS.names[timer.stage]} failed: {error}")
                    raise
        finally:
            feed.stop()
            renderer.close()
            hb.stop()
        return {"found": [label for _, label in found]}

    # ---------------------------------------------------------------- the steps (stubs)

    def _plan(self, params):
        """Plan the approach with cuRobo (self.arm.plan_to_*); raise EngineError when it fails."""
        raise NotImplementedError

    def _detect(self, prompt):
        """One SAM 3 Detect for `prompt`: [(xyxy in camera pixels, label), ...]; EngineError when
        nothing is found."""
        raise NotImplementedError

    def _move(self, plan):
        """Execute the plan (self.arm.execute_joint_trajectory)."""
        raise NotImplementedError

    def _scan(self):
        """The scan sweep."""
        raise NotImplementedError


def main():
    run(Capability)
