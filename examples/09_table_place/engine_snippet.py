"""Example 09 in an engine: where on the table the item goes. A reference sketch, NOT run or
imported by the tests.

It is written against place_container (rammp-kitchen-capability-engines, `dev`), whose
place_here already does the hard parts: the look at the table (table_view.fuse: the table's
plane, the top-view grids of the table and of what stands on it, the reach filter), the place
itself (carry, lower in impedance, let go, move back) and its panels (ui.py). This sketch keeps
all of that and replaces only the picker's picture, a point-cloud render resent at 1 Hz, with
the overlay feed: the scene camera's own image at 24 Hz, the free area and the footprint drawn
on it in perspective, every refusal in words, the stick's spots and nudges, and the place's
steps on the feed. It needs the RAMMP stack: capability_engine (image taps: `dev`),
capability_ui, place_container, rclpy, a UI bridge and RammpUI; the stick also needs the MIB and
fridge_peering_mode's base_shared.SharedBase (example 05).

Topics (place_container's parameters, rammp-deployments december_2026/sheppy-manifest.yaml):
  /scene_camera/color/image_raw       the feed's source (scene_color_topic)
  /scene_camera/depth/image_rect_raw  depth aligned to colour (scene_depth_topic): the look, and
                                      what a tap is on ("On the cup")
  /scene_camera/color/camera_info     K (scene_info_topic)
  /perception/object_detections_raw   the segmenter's masks: the table, and the named obstacles
  /perception/table_clear             odom3d's clear part of the table (table_clear_topic)
  tf arm_mount <- the scene camera's colour optical frame
  /rammp/joystick/xy_twist, /rammp/mib/status   the stick and the base (example 05)
"""

import time

import cv2
import numpy as np
from capability_engine import Cancelled, EngineError
from capability_ui import STOP, RunUI, cancel_own_run, panel_open
from place_container import plan, ui
from place_container.node import Capability as PlaceContainer
from place_container.node import _PanelContext
from rammp_peripheral_interfaces.msg import XYTwist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from ramms_ui_tools import Overlay, make_renderer
from ramms_ui_tools.gestures import DOWN, FreshStick
from ramms_ui_tools.guides import NO_BASE, GuideModel
from ramms_ui_tools.place import (
    PLACED,
    PLACING,
    Camera,
    Footprint,
    Obstacle,
    PlaceMap,
    PlacePicker,
    Plane,
)
from ramms_ui_tools.progress import Checklist
from ramms_ui_tools.ros import OVERLAY_STREAM_ID, Heartbeat, overlay_feed, tap_of

PLACE = ui.PLACE  # {"button_id": "place", "label": "Place here"}
CLEAR = {"button_id": "clear", "label": "Clear"}
LOOK = ui.LOOK  # Look again
SCENE_STREAM_ID = "camera/scene/color"  # a tap after the user switched the overlay to the camera
POLL_S = 0.033  # poll_ui_event() keeps only the latest event; the stick's rate
NAMED = ("plate", "bowl", "drink cup", "cup", "microwave", "food container")  # obstacles' names
STEPS = ("Carrying", "Lowering", "Letting go", "Moving back")
STEP_OF = {  # place_container's progress phases -> the checklist's steps
    "plan": 0,
    "carry": 0,
    "adjust": 0,
    "lift": 0,
    "transit": 0,
    "transit-reconfigure": 0,
    "lower": 1,
    "open": 2,
    "retreat": 3,
    "return": 3,
    "reset": 3,
}


class Capability(PlaceContainer):
    """place_container with the picker on the overlay feed."""

    def _place_here(self, params, ctx):
        log = self.get_logger()
        pctx = _PanelContext(ctx, "place_here", panel=self.orchestrated)
        run_ui = RunUI(
            pctx, ui.title("place_here"), cancel=lambda: cancel_own_run(self), logger=log
        )
        pctx.ui_run = run_ui
        if not self.mock and not self.cfg["allow_execute"]:
            run_ui.refuse(ui.REFUSED_OFF_UI)
            raise EngineError("refused", ui.REFUSED_OFF, recoverable=True)
        hb = Heartbeat(ctx, period_s=20.0)
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=24.0, aspect=1.0, height=720, renderer=renderer, logger=log)
        # the scene camera is on the chair, as arm_mount is: its pose doesn't change while the
        # chair stands still, so the live image keeps lining up with the grid from the look
        self.create_action_subscription(
            Image, self.cfg["scene_color_topic"], feed.set_source, qos_profile_sensor_data
        )
        st = {"picker": None, "look": 0.0, "step": None, "t_step": 0.0, "guide": None}
        stick = FreshStick(timeout_s=0.25)
        self.create_action_subscription(  # example 05: best effort, x right, y up
            XYTwist,
            "/rammp/joystick/xy_twist",
            lambda m: stick.put(m.x, m.y, time.monotonic()),
            qos_profile_sensor_data,
        )
        model = GuideModel("Place", panel_side=DOWN)

        def overlay(now):  # the feed's thread: cheap; only the Overlay goes to the worker
            pk = st["picker"]
            if pk is None:  # looking
                return Overlay(scanning=(now % 1.5) / 1.5, scan_text="Finding space")
            layers = pk.layers(now)
            if st["step"] is not None:
                spin = now - st["t_step"]
                layers += (Checklist(STEPS, st["step"], spin_s=spin),)
            title = {PLACING: "Placing", PLACED: "Placed"}.get(pk.state, "Choose a spot")
            ov = Overlay(title=title, message=pk.message(), layers=layers)
            g = st["guide"]
            return g.apply(ov) if g is not None else ov

        progress_was = pctx.progress

        def progress(phase, *a, **k):  # while placing, each phase also ticks the checklist
            pk = st["picker"]
            if pk is not None and pk.state == PLACING and phase in STEP_OF:
                st["step"], st["t_step"] = STEP_OF[phase], time.monotonic()
            return progress_was(phase, *a, **k)

        pctx.progress = progress
        feed.set_overlay(overlay)
        hb.start()
        try:
            with run_ui.overlay_shown():
                feed.start()
                note = ""
                while True:
                    if st["picker"] is None:
                        st["picker"] = self._look_picker(pctx, run_ui)
                    choice = self._choose(pctx, run_ui, st, feed, model, stick, note)
                    if choice == "look":
                        st["picker"], note = None, ""
                        continue
                    pk = st["picker"]
                    pk.set_state(PLACING)
                    st["step"], st["t_step"] = 0, time.monotonic()
                    try:
                        result = run_ui.motion(
                            ui.MOVING,
                            lambda choice=choice: self._place_here_run(pctx, choice),
                            stopped_note=lambda: ui.stopped_note(pctx.phase),
                        )
                    except Cancelled:
                        raise
                    except EngineError as e:
                        if run_ui.user_stopped:
                            raise
                        if e.recoverable and "STOPPED" not in str(e) and run_ui.connected:
                            # refused before anything moved: the same spot, refused in words
                            what, _ = ui.reason(str(e))
                            pk.set_state("choosing")
                            pk.refuse(what.rstrip("."))
                            st["step"], note = None, ui.retry_note(str(e))
                            continue
                        run_ui.error(ui.failure_message("place_here", str(e)))
                        raise
                    st["step"] = len(STEPS)
                    pk.set_state(PLACED)
                    run_ui.done(ui.placed_message(result.get("not_back")), mock=self.mock)
                    return result
        finally:
            feed.stop()
            renderer.close()
            hb.stop()

    def _look_picker(self, pctx, run_ui):
        """place_container's look (table_view.fuse of a few scene frames: plane, grids, reach
        filter) as a PlaceMap, the scene camera as a Camera, the named obstacles from the
        segmenter's masks."""
        run_ui.moving(ui.LOOKING)
        try:
            view = self._look(pctx, self._marked_spot(), run_ui.moving)
        finally:
            run_ui.quiet()
        if view.problem or getattr(view, "table", None) is None:
            raise EngineError("refused", view.problem or "no table", recoverable=True)
        named = []
        for cls in NAMED:  # (N, 2) x, y in arm_mount of that class's masks, or None
            pts = pctx.camera.object_points(cls) if pctx.camera is not None else None
            if pts is not None and len(pts) >= 3:
                hull = cv2.convexHull(np.asarray(pts, np.float32)).reshape(-1, 2)
                named.append(Obstacle(cls, tuple(map(tuple, hull.tolist())), 0.0))
        place_map = PlaceMap.from_grid(
            Plane(*view.plane),
            Footprint("food container", radius=plan.BOWL_RADIUS + plan.LIP_WIDTH),
            view.lo,
            view.cell,
            view.table,
            obstacles=tuple(named),
            blocked=view.obstacles,  # depth above the table, unnamed: "something"
            reach=tuple(float(v) for v in self.cfg["reach"]),
            edge_margin=float(self.cfg["spot_edge_margin"]),
            clearance=float(self.cfg["spot_clearance"]),
        )
        K, T, size = view.camera  # the newest look frame's K and arm_mount <- optical
        scene = pctx.camera.grab(float(self.cfg["scene_wait_s"]), pctx.checkpoint)
        pctx.depth = scene.depth_m  # aligned, metres: what a tap is on
        return PlacePicker(place_map, Camera(K, T, size))

    def _choose(self, pctx, run_ui, st, feed, model, stick, note):
        """Taps, the stick and the panel until Place here on a spot that fits (returns the
        place's {x, y, table_z}) or Look again ("look")."""
        pk, shown = st["picker"], None

        def panel():  # re-send only on a change: re-sending an open panel makes it flash
            nonlocal shown
            buttons = ([PLACE] if pk.choice else []) + [CLEAR, LOOK, STOP]
            text = f"{note}{pk.sentence()}"
            if (text, len(buttons)) != shown:
                run_ui.send(text, buttons)
                shown = (text, len(buttons))

        said = 0.0
        while True:
            pctx.checkpoint()
            now = time.monotonic()
            # the stick: on the chair pass the MIB's state and take the base SHARED first
            # (example 05's MibWatch and SharedBase); NO_BASE is a bench arm with a joystick
            phase = pk.phase(PLACE["label"])  # press while it fits, else select
            guide, ev = model.update(NO_BASE, phase, stick.get(now), now)
            st["guide"] = guide
            if ev is not None and ev.kind == "step":
                pk.step(ev.direction)
            elif ev is not None and ev.kind == "exit":  # R4: out by the stick alone; the arm
                raise EngineError("exit", "exit by the stick", recoverable=True)  # holds the item
            event = pctx.poll_ui_event() or {}
            if event.get("type") == "button":
                b = event.get("button_id")
                if b == STOP["button_id"]:
                    cancel_own_run(self)
                    pctx.checkpoint()
                if b == PLACE["button_id"] and pk.choice is not None:
                    v = pk.choice
                    z = v.z + float(self.cfg["table_z_bias"])
                    self.get_logger().info(f"place_here: ({v.x:.3f}, {v.y:.3f}) via {pk.mode}")
                    return dict(x=v.x, y=v.y, table_z=z)
                if b == LOOK["button_id"]:
                    return "look"
                if b == CLEAR["button_id"]:
                    pk.clear()
                shown = None  # a button press ends the panel's goal: send it again
            tap = tap_of(event)
            if tap is not None:
                stream = event.get("stream_id", OVERLAY_STREAM_ID)
                if stream == OVERLAY_STREAM_ID and feed.layout is not None:
                    uv = feed.to_source(*tap)  # our frame -> camera px; None on a band
                elif stream == SCENE_STREAM_ID:  # the camera's own image: px of its image_size
                    (x, y), size = tap
                    w, h = pk.camera.size
                    uv = (x * w / size[0], y * h / size[1]) if size else (x, y)
                else:
                    uv = None
                if uv is not None:
                    v = pk.tap(uv, now, depth=getattr(pctx, "depth", None))
                    self.get_logger().info(f"place_here: tap {uv}: {v.words}")
            if not panel_open(pctx):
                shown = None
            panel()
            if now - said > 5.0:
                pctx.progress("choosing", 0.0)
                said = now
            time.sleep(POLL_S)
