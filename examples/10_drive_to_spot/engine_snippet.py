"""Example 10 in an engine: a reference sketch, NOT run or imported by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy, tf2_ros, sensor_msgs, rammp_perception_interfaces (ObjectDetections), rammp_base_interfaces
(MibStatus), a UI bridge, RammpUI, odom3d (object_tracker) and the MIB's odometry.

What it shows, at the start of a task's execute(), before anything moves:
  - the target: the object's 3D box from odom3d (/perception/object_detections, in the scene
    camera's optical frame at the message's stamp) moved into odom with TF at that stamp, and
    its side facing the chair as a Face. Refreshed while the chair is FAR, held once NEAR (a goal
    that moves while the driver lines up is worse than one a few cm off). A task with a measured
    front (fridge_peering_mode's front_measure) uses face_from_front instead: odom3d's fridge
    box counts an open door as fridge (biased 0.09 to 0.42 m toward the robot);
  - the chair: odom -> base_link from TF (the MIB's wheel odometry), latest, every loop;
  - the scene camera with the zone on the floor: the frame's own stamp looked up in TF
    (odom -> the optical frame) in the Feed's decode hook, the zone projected in the overlay
    function for THAT frame, so it stays on the floor while the chair turns;
  - one ParkModel per run in a 20 Hz loop; the panel's sentence re-sent only when Parking.say
    changes; the Start button offered only while parked;
  - the hand-off: Start pressed while still parked ends the guide and the task begins;
  - the chip: guides.guide_for with the MIB's state and Phase.driving() (Driving, or Nobody
    while the base is IDLE or e-stopped, with the reason in the band).

It never drives: required_resources has no "base", nothing here publishes /rammp/drive_command
or calls /base/acquire_control, and a Stop or cancel just ends the guide.
"""

import math
import time

import numpy as np
from capability_engine import Action, CapabilityEngine, EngineError, run
from capability_ui import STOP, RunUI, cancel_own_run

from ramms_ui_tools import Feed, Overlay, make_renderer
from ramms_ui_tools.boxes import scale_K
from ramms_ui_tools.gestures import DOWN
from ramms_ui_tools.guides import Phase, base_state, guide_for
from ramms_ui_tools.parking import (
    FAR,
    PARKED,
    ParkModel,
    Pose2D,
    Reason,
    Reasons,
    Spot,
    face_from_box,
    floor_zone,
)
from ramms_ui_tools.ros import Heartbeat, image_array, image_msg

NAME = "Fridge view"
W = "odom"  # fixed while the chair drives: the MIB publishes odom -> base_link
BASE = "base_link"
SCENE_IMAGE = "/scene_camera/color/image_raw"
SCENE_INFO = "/scene_camera/color/camera_info"
DETECTIONS = "/perception/object_detections"  # odom3d: has_pose boxes, camera optical frame
MIB_STATUS = "/rammp/mib/status"
START = {"button_id": "start", "label": "Look inside"}
PANEL_SIDE = DOWN  # RammpUI portrait: the button panel is below the camera panel
LOOP_S = 0.05
MIN_SAY_S = 1.5  # the panel's sentence at most this often, unless the state changed

# Where each task wants the chair. Stand-ins: measure them in the twin (gengar) for each task,
# the way shelf view found that a chair further right and back plans its views.
SPOTS = {
    "refrigerator": Spot(
        standoff=0.45,
        left=-0.20,  # a left-mounted arm reaches the middle from a spot to the right
        reasons=Reasons(
            far=Reason("Too far to reach", "Too far: the arm can't reach the top shelf."),
            close=Reason("Too close for the door", "Too close: the door can't swing open."),
            right=Reason("Too far right", "Too far right: the door will block the arm."),
        ),
    ),
}


def stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def tf_matrix(tf) -> np.ndarray:
    """A geometry_msgs/TransformStamped (or Pose with .position/.orientation) as 4 x 4."""
    t = getattr(tf, "transform", None)
    q = t.rotation if t is not None else tf.orientation
    p = t.translation if t is not None else tf.position
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    T[:3, 3] = (p.x, p.y, p.z)
    return T


class Capability(CapabilityEngine):
    display_name = NAME
    perception_classes = ["refrigerator"]
    required_resources = []  # the guide moves nothing; the task's own steps take the arm later
    actions = [
        Action(
            "look_inside",
            "Look inside the fridge",
            params_schema={"type": "object", "properties": {}},
        )
    ]

    def __init__(self):
        super().__init__("fridge_view")
        from rammp_base_interfaces.msg import MibStatus
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from tf2_ros import Buffer, TransformListener

        self.tf = Buffer()
        self._tf_listener = TransformListener(self.tf, self)
        self._mib = None  # (system_state, monotonic); subscribed once, for the node's life
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1
        )
        self.create_subscription(
            MibStatus,
            MIB_STATUS,
            lambda m: setattr(self, "_mib", (int(m.system_state), time.monotonic())),
            qos,
        )

    # ------------------------------------------------------------ inputs

    def base(self, now: float):
        last = self._mib
        return None if last is None or now - last[1] > 1.5 else base_state(last[0])

    def lookup(self, target: str, source: str, stamp: float | None = None):
        """T_target_source (4 x 4) at `stamp` (None: the latest), or None."""
        from rclpy.time import Time
        from tf2_ros import TransformException

        when = Time() if stamp is None else Time(nanoseconds=int(stamp * 1e9))
        try:
            return tf_matrix(self.tf.lookup_transform(target, source, when))
        except TransformException:
            return None

    def chair(self) -> Pose2D | None:
        T = self.lookup(W, BASE)
        return None if T is None else Pose2D.from_matrix(T)

    def face_of(self, msg, cls: str, chair: Pose2D | None):
        """The `cls` object's side facing the chair, in odom, from one ObjectDetections."""
        objs = [o for o in msg.objects if o.perception_class == cls and o.has_pose]
        if not objs or chair is None:
            return None
        o = max(objs, key=lambda o: o.score)
        T_W_cam = self.lookup(W, msg.header.frame_id, stamp_s(msg.header))
        if T_W_cam is None:
            return None
        T_W_obj = T_W_cam @ tf_matrix(o.pose)
        size = (o.size.x, o.size.y, o.size.z)
        return face_from_box(
            T_W_obj[:3, 3], size, T_W_obj[:3, :3], (chair.x, chair.y), label="fridge"
        )

    # ------------------------------------------------------------ the action

    def execute(self, action_id, params, ctx):
        from rammp_perception_interfaces.msg import ObjectDetections
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        log = self.get_logger()
        ui = RunUI(ctx, NAME, cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)
        spot = SPOTS["refrigerator"]
        state = {"info": None, "detections": None, "frame": None, "T_cam_W": None}
        shown = {"parking": None, "model": None}

        def decode(msg):  # the feed's thread: the frame, and the camera's pose at its stamp
            state["T_cam_W"] = self.lookup(msg.header.frame_id, W, stamp_s(msg.header))
            state["frame"] = msg
            return image_array(msg)

        def overlay(now):  # the feed's thread, right after decode: the zone for THAT frame
            p, model, info, msg = shown["parking"], shown["model"], state["info"], state["frame"]
            g = guide_for(self.base(now), Phase.driving(), None, now, engine=NAME)
            if p is None or model is None:
                return g.apply(Overlay(title="Finding the fridge", message="Looking for it"))
            zone = None
            if state["T_cam_W"] is not None and info is not None and msg is not None:
                K = scale_K(info.k, (msg.width, msg.height), (info.width, info.height))
                zone = floor_zone(model.goal, state["T_cam_W"], K, model.footprint)
            title = "Parked at the fridge" if p.parked else "Drive to the fridge"
            return g.apply(
                p.apply(Overlay(title=title), zone, button=START["label"], panel_side=PANEL_SIDE)
            )

        renderer = make_renderer(process=True)
        feed = Feed(
            ctx.publish_overlay_image,
            hz=24.0,
            aspect=1.0,
            height=720,
            renderer=renderer,
            decode=decode,
            encode=lambda frame, bgr, src: image_msg(frame, bgr, src.header),
            log=log.info,
            warn=log.warning,
        )
        feed.set_overlay(overlay)
        self.create_action_subscription(
            Image, SCENE_IMAGE, feed.set_source, qos_profile_sensor_data
        )
        self.create_action_subscription(
            CameraInfo, SCENE_INFO, lambda m: state.update(info=m), qos_profile_sensor_data
        )
        self.create_action_subscription(
            ObjectDetections, DETECTIONS, lambda m: state.update(detections=m), 10
        )
        hb.start()
        try:
            with ui.overlay_shown():
                feed.start()
                said, said_at, buttons = None, 0.0, None
                deadline = time.monotonic() + 10.0
                while True:
                    ctx.checkpoint()  # Stop / a cancel raises here: nothing to undo
                    now = time.monotonic()
                    chair = self.chair()
                    model, last = shown["model"], shown["parking"]
                    far = model is None or last is None or last.state == FAR
                    if far and state["detections"] is not None:  # held once NEAR
                        face = self.face_of(state["detections"], "refrigerator", chair)
                        if face is not None:
                            if (
                                model is None
                                or math.hypot(face.x - model.face.x, face.y - model.face.y) > 0.05
                            ):
                                model = shown["model"] = ParkModel(
                                    spot, face, task="look inside the fridge"
                                )
                    if model is None:
                        if now > deadline:
                            raise EngineError("no_target", "Can't see the fridge")
                        time.sleep(LOOP_S)
                        continue
                    p = model.update(chair, now)
                    shown["parking"] = p
                    want = [START, STOP] if p.state == PARKED else [STOP]
                    changed_state = said is None or said[0] != p.say[0]
                    if p.say != said and (changed_state or now - said_at > MIN_SAY_S):
                        ui.send(p.sentence, want)
                        hb.progress("drive_to_spot", 0.0, p.sentence)
                        said, said_at, buttons = p.say, now, want
                    elif want != buttons:
                        ui.send(p.sentence, want)
                        buttons = want
                    event = ctx.poll_ui_event()
                    if event and event.get("type") == "button":
                        b = event.get("button_id")
                        if b == STOP["button_id"]:
                            cancel_own_run(self)
                            ctx.checkpoint()
                        if b == START["button_id"] and p.parked:
                            break  # the hand-off: the task starts from here
                        ui.send(p.sentence, want)  # a button ends the panel's goal: reopen it
                    time.sleep(LOOP_S)
                return self.run_task(ctx, ui, hb, model.goal, chair)
        finally:
            feed.stop()
            renderer.close()
            hb.stop()

    def run_task(self, ctx, ui, hb, goal, chair):
        """The task itself, from the spot (elided): take the base to SHARED and the arm, as
        example 05 and fridge_peering_mode do. Log the offset it started from: it is what tunes
        the Spot and its tolerance."""
        ...


def main():
    run(Capability)
