"""Example 13 in an engine: a reference sketch, NOT run or imported by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy, tf2_ros, sensor_msgs, a UI bridge and RammpUI; odom3d for the appliance from far; and,
for the wrist camera's last centimetres, something that measures the appliance's front a few
times a second (the microwave line-up uses the open's own handle detector,
microwave.perception.HandleDetector; the fridge, fridge_peering_mode's front_measure).

The flow (the floor box first; the wrist ghost only for a tight task):

  1. The region: the appliance's data file and the tasks this run will do. With no zone for all
     of them the panel says which task is the problem and offers the rest ("Line up for the
     rest" / Stop), never a made-up target.
  2. Far, on the SCENE camera (example 10's flow): the appliance's Face and handle in odom (from
     odom3d's box, or a measured front); RegionSpot(aim="box"); one ParkModel(region=...) at
     20 Hz on TF's odom -> base_link. Each scene frame draws the box (lineup.box_zone, projected
     with the camera's pose at THAT frame's stamp) and the map draws the same box
     (Parking.box). The words steer to the box's middle; parked means in the region (with its
     hysteresis), which is what Open the door waits for. gen_1_5's scene camera (0.88 m up,
     turned 19 deg left) sees the floor only from 0.9 to 1.5 m ahead of base_link, 0.3 to 0.9 m
     past the footrests: the last metre is the map's and the words'.
  3. Tight tasks only (lineup.is_tight: the box's slack under 3 cm or 2 deg on a side; the
     microwave's four tasks): once within HANDOFF_M (0.30 m) of the target, the band says "Stop
     here"; once the chair is still the arm moves to the view pose (self.arm.go_to_preset), and
     the WRIST camera's ghost (lineup.lineup_overlay, design "zone") finishes the line-up on the
     measured handle, with RegionSpot(aim="nearest") and the microwave line-up's tuning.
  4. Open the door offered once lined up / parked (Open anyway before); Stop ends the guide.

It never moves the chair: required_resources has "arm" only for the view pose, which is taken
with the chair still. A Stop or a cancel ends the guide; the arm stays where it is.
"""

import math
import statistics
import time
from pathlib import Path

from capability_engine import Action, CapabilityEngine, EngineError
from capability_ui import STOP, RunUI, cancel_own_run

from ramms_ui_tools import make_renderer
from ramms_ui_tools.gestures import DOWN
from ramms_ui_tools.lineup import (
    MICROWAVE,
    LineUp,
    box_sentence,
    box_zone,
    floorbox_overlay,
    hand_off_now,
    is_tight,
    lineup_overlay,
    sentence,
)
from ramms_ui_tools.parking import NO_POSE, PARKED, Face, Parking, ParkModel, Pose2D
from ramms_ui_tools.place import Camera
from ramms_ui_tools.placement import (
    GEN15,
    ChairMount,
    PlacementData,
    PlacementRegion,
    RegionSpot,
    anchor_for,
    placement_from_front,
)
from ramms_ui_tools.ros import Heartbeat, overlay_feed, subscribe_camera

NAME = "Microwave"
TITLE = "Line up with the microwave"
SCENE = "/scene_camera/color/image_raw"
WRIST = "/wrist_camera/color/image_raw"
W, BASE, MOUNT = "odom", "base_link", "arm_mount"
DATA = Path(__file__).resolve().parent / "data" / "microwave.json"  # ship it with the engine
TASKS = ("mw_open", "mw_grab", "mw_place", "mw_button")  # what this run will do
VIEW_PRESET = "microwave_view"  # the open's view pose (a driver preset)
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
    required_resources = ["arm"]  # only to take the view pose, with the chair still
    actions = [Action("line_up", "Line up with the microwave", params_schema={"type": "object"})]

    def execute(self, action_id, params, ctx):
        log = self.get_logger()
        ui = RunUI(ctx, NAME, cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)  # the orchestrator cancels a run silent for 120 s
        hb.start()
        try:
            hb.progress("line_up", 0.0, "lining up the chair")
            T_base_mount = self.lookup(BASE, MOUNT)  # gen_1_5: (0.0775, 0.344, 0.502)
            chair = GEN15 if T_base_mount is None else ChairMount(pose2d(T_base_mount))
            region = PlacementRegion(
                PlacementData.load(DATA), params.get("tasks", TASKS), chair=chair
            )
            if region.empty:  # say why, offer the rest: never a target the data doesn't back
                e = region.explain()
                if not e.partial:
                    raise EngineError(e.sentence("microwave"))
                if ui.ask(e.sentence("microwave"), [REST, STOP]) != "rest":  # Stop raises
                    return {"lined_up": False}
                region = region.with_tasks(e.partial)
            p = self._floor_box(ui, ctx, region)
            if p is not None and p.state == PARKED:
                return {"lined_up": True}
            if p is None:  # Open anyway pressed on the scene camera
                return {"lined_up": False}
            # a tight task, stopped within HANDOFF_M: the arm takes the view pose, the wrist
            # camera finishes (the chair is still: the band said "Stop here" until it was)
            hb.progress("line_up", 0.5, "the arm moves to look")
            ui.send("The arm is moving to look at the microwave.", [STOP])
            self.arm.go_to_preset(VIEW_PRESET)
            return {"lined_up": self._wrist_ghost(ui, ctx, region)}
        finally:
            hb.stop()

    # ------------------------------------------------------------ far: the floor box

    def _floor_box(self, ui, ctx, region) -> Parking | None:
        """The scene camera's box until parked, or (a tight task) until stopped within
        HANDOFF_M. None when Open anyway was pressed."""
        face, handle_W = self.find_appliance()  # odom3d's box / a measured front, in odom
        spot = RegionSpot(region, anchor_for(face, handle_W), aim="box")
        tight = is_tight(spot)
        model = ParkModel(None, face, region.chair.footprint, region=spot, task="open the door")
        box = spot.box(face)
        state = {"parking": None, "stop": False}
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=15.0, aspect=1.0, height=720, renderer=renderer)

        def frame(_now):  # the feed's thread; T_cam_W at the frame's stamp (example 10's decode)
            p = state["parking"]
            T_cam_W, K = self.scene_camera_at_frame()
            zone = None if T_cam_W is None else box_zone(box, T_cam_W, K)
            return floorbox_overlay(
                p,
                zone,
                appliance="microwave",
                button=OPEN["label"],
                panel_side=PANEL_SIDE,
                stop="Stop here" if state["stop"] else "",
            )

        subscribe_camera(self, feed, SCENE)
        feed.set_overlay(frame)
        feed.start()
        ui.show_overlay()
        said, said_at = None, 0.0
        try:
            while True:
                p = model.update(self.chair(), time.monotonic())
                state["parking"] = p
                if p.state == PARKED:
                    ui.send(box_sentence(p, "microwave", OPEN["label"])[0], [OPEN, STOP])
                    if ui._wait({"open"}, None) == "open":  # Stop raises
                        return p
                if tight and (state["stop"] or hand_off_now(p)):
                    state["stop"] = True
                    if p.stopped:  # still for ParkModel's stop_s: take the view pose
                        return p
                text, key = box_sentence(p, "microwave", OPEN["label"], ANYWAY["label"])
                if state["stop"]:
                    text, key = "Stop here. The arm will look to line up the last cm.", ("stop",)
                if key != said and time.monotonic() - said_at >= MIN_SAY_S:
                    ui.send(text, [ANYWAY, STOP])
                    said, said_at = key, time.monotonic()
                if ui._wait({"open"}, LOOP_S) == "open":
                    return None
        finally:
            feed.stop()
            renderer.close()
            ui.hide_overlay()

    # ------------------------------------------------------------ near: the wrist ghost

    def _wrist_ghost(self, ui, ctx, region) -> bool:
        """At the view pose: the measured handle, the ghost, until Open (lined up or anyway)."""
        T_mount_cam, K, size = self.wrist_camera()  # at the view pose, from TF and camera_info
        lu = LineUp(
            MICROWAVE, Camera(K, T_mount_cam, size), region.chair, span_m=0.5, crop_on=region.robust
        )
        renderer = make_renderer(process=True)
        feed = overlay_feed(ctx, hz=15.0, aspect=1.0, height=720, renderer=renderer)
        subscribe_camera(self, feed, WRIST)
        faces, model, model_face, spot = [], None, None, None
        state = {"parking": None}

        def frame(_now):  # the feed's thread: the chair's pose is TF's latest at every frame
            p = state["parking"]
            if model is not None:
                p = model.update(self.chair(), time.monotonic())
                state["parking"] = p
            view = lu.view(p if p is not None else Parking(NO_POSE, label="microwave"))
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
                    T = self.lookup(W, MOUNT, stamp)  # arm_mount in odom at the frame's stamp
                    x, y, yaw = placement_from_front(handle, normal)  # the reference in arm_mount
                    faces = (faces + [pose2d(T) * Pose2D(x, y, math.radians(yaw))])[-FACE_MEDIAN_N:]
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
                    return p is not None and p.state == PARKED
        finally:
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

    def find_appliance(self):
        """(parking.Face, the handle bar's front (x, y)) in odom, from far: odom3d's box
        (example 10's face_of) and where the handle is on that front (the microwave: its right
        edge, hinge on the left), or fridge_peering_mode's measured front."""
        ...

    def scene_camera_at_frame(self):
        """(T_cam_W 4 x 4 at the shown frame's stamp, K scaled to it), example 10's decode."""
        ...

    def wrist_camera(self):
        """(T_mount_cam optical 4 x 4, K 3 x 3, (w, h)) at the view pose."""
        ...

    def measure_front(self):
        """One look: the handle (bar front, mid height) and the door's normal in arm_mount, and
        the frame's stamp; None when the look found no handle."""
        ...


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
