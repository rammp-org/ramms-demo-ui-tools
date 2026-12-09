"""Example 13 in an engine: a reference sketch, NOT run or imported by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy, tf2_ros, sensor_msgs, a UI bridge and RammpUI, and something that measures the
appliance's front a few times a second (the microwave line-up uses the open's own handle
detector, microwave.perception.HandleDetector; the fridge, fridge_peering_mode's front_measure).

What it shows, at the view pose, before the task moves the arm toward the appliance:
  - the region: the appliance's data file and the tasks this run will do; with no zone for all
    of them, the panel says which task is the problem and offers the rest ("Line up for the
    rest" / Stop), never a made-up target;
  - the measurement: each look's front (the handle in arm_mount and the door's normal) moved
    into odom with TF at the frame's stamp, the median of the last few as the appliance's
    parking.Face in odom; the chair: odom -> base_link from TF, latest, every loop;
  - one ParkModel(region=RegionSpot(...)) per measured face; the guide drawn by lineup on the
    wrist camera's feed; the panel's sentence re-sent when its key changes, at most every 1.5 s;
  - Open the door offered once lined up (Open anyway before); Stop ends the guide.

It never moves the arm or the chair: the arm waits at the view pose, required_resources has no
"base", and a Stop or a cancel just ends the guide.
"""

import math
import statistics
import time
from pathlib import Path

from capability_engine import Action, CapabilityEngine, EngineError
from capability_ui import STOP, RunUI, cancel_own_run

from ramms_ui_tools import make_renderer
from ramms_ui_tools.gestures import DOWN
from ramms_ui_tools.lineup import MICROWAVE, LineUp, lineup_overlay, sentence
from ramms_ui_tools.parking import NO_POSE, PARKED, Face, ParkModel, Pose2D
from ramms_ui_tools.place import Camera
from ramms_ui_tools.placement import (
    GEN15,
    ChairMount,
    PlacementData,
    PlacementRegion,
    RegionSpot,
    placement_from_front,
)
from ramms_ui_tools.ros import Heartbeat, overlay_feed, subscribe_camera

NAME = "Microwave"
TITLE = "Line up with the microwave"
CAMERA = "/wrist_camera/color/image_raw"
CAMERA_INFO = "/wrist_camera/color/camera_info"  # K and size, for wrist_camera()
W, BASE, MOUNT = "odom", "base_link", "arm_mount"
DATA = Path(__file__).resolve().parent / "data" / "microwave.json"  # ship it with the engine
TASKS = ("mw_open", "mw_grab", "mw_place", "mw_button")  # what this run will do
OPEN = {"button_id": "open", "label": "Open the door"}
ANYWAY = {"button_id": "open", "label": "Open anyway"}
REST = {"button_id": "rest", "label": "Line up for the rest"}
PANEL_SIDE = DOWN  # RammpUI portrait: the panel is under the camera
FACE_MEDIAN_N = 7
REMODEL_M, REMODEL_DEG = 0.015, 1.5  # a new ParkModel when the face moves this far
LOOP_S, MIN_SAY_S = 0.05, 1.5


def pose2d(T) -> Pose2D:
    return Pose2D(float(T[0, 3]), float(T[1, 3]), math.atan2(T[1, 0], T[0, 0]))


class Capability(CapabilityEngine):
    display_name = NAME
    required_resources = ["arm"]  # held still at the view pose; the chair is the person's
    actions = [Action("line_up", "Line up with the microwave", params_schema={"type": "object"})]

    def execute(self, action_id, params, ctx):
        log = self.get_logger()
        ui = RunUI(ctx, NAME, cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)  # the orchestrator cancels a run silent for 120 s
        hb.start()
        hb.progress("line_up", 0.0, "lining up the chair")
        data = PlacementData.load(DATA)
        T_base_mount = self.lookup(BASE, MOUNT)  # gen_1_5: (0.077, 0.344, 0.502)
        chair = GEN15 if T_base_mount is None else ChairMount(pose2d(T_base_mount))
        region = PlacementRegion(data, params.get("tasks", TASKS), chair=chair)
        if region.empty:  # say why, offer the rest: never a target the data doesn't back
            e = region.explain()
            if not e.partial:
                raise EngineError(e.sentence("microwave"))
            if ui.ask(e.sentence("microwave"), [REST, STOP]) != "rest":  # Stop raises
                hb.stop()
                return {"lined_up": False}
            region = region.with_tasks(e.partial)

        T_mount_cam, K, size = self.wrist_camera()  # at the view pose, from TF and camera_info
        lu = LineUp(
            MICROWAVE, Camera(K, T_mount_cam, size), region.chair, span_m=0.5, crop_on=region.robust
        )
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=15.0, aspect=1.0, height=720, renderer=renderer, logger=log)
        subscribe_camera(self, feed, CAMERA)
        faces, model, model_face, spot = [], None, None, None
        state = {"parking": None}

        def frame(_now):  # the feed's thread: the chair's pose is TF's latest at every frame
            p = state["parking"]
            if model is not None:
                p = model.update(self.chair(), time.monotonic())
                state["parking"] = p
            view = lu.view(p) if p is not None else lu.view(_no_pose())
            return lineup_overlay(
                view, "zone", title=TITLE, button=OPEN["label"], panel_side=PANEL_SIDE
            )

        feed.set_overlay(frame)
        feed.start()
        ui.show_overlay()
        said, said_at = None, 0.0
        try:
            while True:
                front = self.measure_front()  # (handle (3), normal (3), stamp) or None
                if front is not None:
                    handle, normal, stamp = front
                    T = self.lookup(W, MOUNT, stamp)  # arm_mount in odom when the frame was taken
                    x, y, yaw = placement_from_front(handle, normal)  # the reference in arm_mount
                    ref = pose2d(T) * Pose2D(x, y, math.radians(yaw))  # ... in odom
                    faces = (faces + [ref])[-FACE_MEDIAN_N:]
                    face = _median_face(faces)
                    if model is None or _moved(face, model_face):
                        # the reference IS the face's frame turned round: RegionSpot's default
                        spot = spot or RegionSpot(region)
                        model = ParkModel(
                            None,
                            face,
                            region.chair.footprint,
                            region=spot,
                            task="open the door",
                            settle_s=0.6,
                            aim_deg=12.0,
                            lead_min=0.15,
                            lead_max=0.4,
                            approach_m=0.3,
                        )
                        model_face = face
                p = state["parking"]
                if p is not None:
                    text, key = sentence(p, "microwave", OPEN["label"], ANYWAY["label"])
                    if key != said and time.monotonic() - said_at >= MIN_SAY_S:
                        ui.send(text, [OPEN if p.state == PARKED else ANYWAY, STOP])
                        said, said_at = key, time.monotonic()
                if ui._wait({"open"}, LOOP_S) == "open":  # as line_up.py; Stop raises
                    lined = p is not None and p.state == PARKED
                    log.info(f"line-up: Open pressed, lined up: {lined}")
                    return {"lined_up": lined}
        finally:
            hb.stop()
            feed.stop()
            renderer.close()
            ui.hide_overlay()

    # ------------------------------------------------------------ inputs (sketches)

    def chair(self) -> Pose2D | None:
        T = self.lookup(W, BASE)
        return None if T is None else pose2d(T)

    def lookup(self, target, source, stamp=None):
        """T_target_source (4 x 4) from TF at `stamp` (None: latest), or None (example 10)."""
        ...

    def wrist_camera(self):
        """(T_mount_cam optical 4 x 4, K 3 x 3, (w, h)) at the view pose."""
        ...

    def measure_front(self):
        """One look: the handle (bar front, mid height) and the door's normal in arm_mount, and
        the frame's stamp; None when the look found no handle."""
        ...


def _no_pose():
    from ramms_ui_tools.parking import Parking

    return Parking(NO_POSE, label="microwave")


def _median_face(refs) -> Face:
    """The median reference in odom as a parking.Face (x out of the door: the reference turned
    round, so RegionSpot's default anchor puts the reference back on it)."""
    y0 = refs[-1].yaw
    yaws = [y0 + math.atan2(math.sin(r.yaw - y0), math.cos(r.yaw - y0)) for r in refs]
    x, y = statistics.median(r.x for r in refs), statistics.median(r.y for r in refs)
    return Face(x, y, statistics.median(yaws) + math.pi, 0.33, 0.45, "microwave")


def _moved(a: Face, b: Face) -> bool:
    d = math.degrees(math.atan2(math.sin(a.yaw - b.yaw), math.cos(a.yaw - b.yaw)))
    return math.hypot(a.x - b.x, a.y - b.y) > REMODEL_M or abs(d) > REMODEL_DEG
