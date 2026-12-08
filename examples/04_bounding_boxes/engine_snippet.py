"""Example 04 in an engine: a reference sketch, NOT run by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy, tf2_ros, sensor_msgs, a UI bridge and RammpUI. It follows fridge_peering_mode's shelf view
(ShelfFeed in shelf_io.py, branch feature/11-shelf-view-chair).

What it shows, in execute():
  - objects found once (your perception: SAM 3 masks + depth -> one 3D box each, in a frame S
    fixed to the objects while the mode runs), with the photo they were found in and its pose;
  - the overlay feed drawing the live wrist camera with those boxes reprojected EVERY frame with
    the camera's pose at THAT frame's stamp (TF), so they stay on the objects while the arm moves,
    with no detection per frame;
  - FramePicker: the newest frame TF has a pose for (TF lags the camera, so a few are kept); the
    photo when the live frame is over 1 s old or has no pose, live again after 2 fresh frames;
  - the frame chosen in the Feed's `decode` hook and its boxes made in the overlay function: both
    run on the feed's thread, one right after the other, so the boxes are always made for the
    frame being drawn (the overlay function alone gets only `now`, not the frame);
  - Boxes: labels that never overlap, the others dimmed, an edge arrow while the selected object
    is out of view; a Next button moving the selection.

Ages are measured on the node's clock (ROS time: sim time on a bag or the twin), the clock the
stamps are on, never time.monotonic().
"""

import time

import numpy as np
from capability_engine import Action, CapabilityEngine, run
from capability_ui import STOP, RunUI, cancel_own_run

from ramms_ui_tools import Feed, Overlay, make_renderer
from ramms_ui_tools.boxes import Boxes, BoxFollow, FramePicker, Item, reproject, scale_K
from ramms_ui_tools.ros import Heartbeat, image_array, image_msg

S_FRAME = "base_link"  # fixed to the objects while the mode runs: re-detect if the chair drives
NEXT = {"button_id": "next", "label": "Next"}
DONE = {"button_id": "done", "label": "Done"}


def stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def tf_matrix(tf) -> np.ndarray:
    """A geometry_msgs/TransformStamped as a 4 x 4 matrix."""
    q, t = tf.transform.rotation, tf.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    T[:3, 3] = (t.x, t.y, t.z)
    return T


class Capability(CapabilityEngine):
    display_name = "Boxes demo"
    perception_classes = ["food container", "can"]
    required_resources = []  # nothing here moves the arm
    actions = [
        Action(
            "show_boxes",
            "Show the objects found, boxed on the live camera",
            params_schema={
                "type": "object",
                "properties": {
                    "camera_topic": {"type": "string", "default": "/wrist/color/image_raw"},
                    "info_topic": {"type": "string", "default": "/wrist/color/camera_info"},
                    "max_age_s": {"type": "number", "default": 1.0},
                },
            },
        )
    ]

    def __init__(self):
        super().__init__("boxes_demo")
        from tf2_ros import Buffer, TransformListener

        self.tf = Buffer()
        self._tf_listener = TransformListener(self.tf, self)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def pose_at(self, frame_id: str, stamp: float):
        """T_cam_S at `stamp` exactly, or None: never Time() (the latest), which would put the
        boxes where the camera is now, not where it was when the frame was taken."""
        from rclpy.time import Time
        from tf2_ros import TransformException

        try:
            tf = self.tf.lookup_transform(frame_id, S_FRAME, Time(nanoseconds=int(stamp * 1e9)))
        except TransformException:
            return None
        return tf_matrix(tf)

    def detect(self, ctx):
        """(objects [Box3D in S_FRAME], the photo they were found in (an Image), its T_cam_S).
        Your perception goes here: SAM 3 masks on a wrist frame, their depth points in S, one box
        each (fridge_peering_mode: items.items_from_masks). Run it once; see the README for when
        to run it again."""
        raise NotImplementedError

    def execute(self, action_id, params, ctx):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        log = self.get_logger()
        ui = RunUI(ctx, "Boxes demo", cancel=lambda: cancel_own_run(self), logger=log)
        hb = Heartbeat(ctx, period_s=20.0)
        objects, photo, T_photo = self.detect(ctx)
        state = {"selected": 0, "info": None, "picked": None}

        picker = FramePicker(
            lambda stamp: self.pose_at(photo.header.frame_id, stamp),
            keep=4,
            max_age_s=float(params.get("max_age_s", 1.0)),
            resume_frames=2,
        )
        picker.set_still(photo, T_photo, stamp_s(photo.header))
        follow = BoxFollow(tau=0.04, deadband=1.5)  # about one frame: reprojected boxes don't lag

        def decode(_newest):  # the feed's thread, first in every tick: which frame to draw
            p = picker.pick(self.now_s())
            state["picked"] = p
            return (None, False) if p is None else image_array(p.image)

        def overlay(now):  # the feed's thread, right after decode: boxes for THAT frame
            p, info = state["picked"], state["info"]
            if p is None or info is None:
                return Overlay(title="Waiting for the camera")
            K = scale_K(info.k, (p.image.width, p.image.height), (info.width, info.height))
            boxes = follow.at(reproject(objects, p.T_cam_S, K), now)
            sel = objects[state["selected"]].key
            items = tuple(
                Item(boxes[o.key], o.label, o.key == sel, o.score, key=o.key)
                for o in objects
                if o.key in boxes
            )
            return Overlay(
                title=objects[state["selected"]].label.capitalize(),
                message="" if p.live else "Showing the photo: the live view is behind",
                layers=(Boxes(items, outline="auto"),),
            )

        def encode(frame, bgr, _newest):
            p = state["picked"]
            return image_msg(frame, bgr, None if p is None else p.image.header)

        def on_image(msg):  # the executor: store only, never block
            picker.add(stamp_s(msg.header), msg)
            feed.set_source(msg)

        def on_info(msg):
            state["info"] = msg

        renderer = make_renderer(process=True)
        feed = Feed(
            ctx.publish_overlay_image,
            hz=24.0,
            aspect=1.0,
            height=720,
            renderer=renderer,
            decode=decode,
            encode=encode,
            log=log.info,
            warn=log.warning,
        )
        feed.set_overlay(overlay)
        cam = params.get("camera_topic", "/wrist/color/image_raw")
        self.create_action_subscription(Image, cam, on_image, qos_profile_sensor_data)
        info_topic = params.get("info_topic", "/wrist/color/camera_info")
        self.create_action_subscription(CameraInfo, info_topic, on_info, qos_profile_sensor_data)
        hb.start()
        try:
            with ui.overlay_shown():
                feed.start()
                ui.send("Next moves the selection. Done when finished.", [NEXT, DONE, STOP])
                while True:
                    ctx.checkpoint()
                    event = ctx.poll_ui_event()
                    is_button = event and event.get("type") == "button"
                    button = event.get("button_id") if is_button else None
                    if button == STOP["button_id"]:
                        cancel_own_run(self)
                        ctx.checkpoint()
                    if button == DONE["button_id"]:
                        break
                    if button == NEXT["button_id"]:
                        state["selected"] = (state["selected"] + 1) % len(objects)
                        ui.send("Next moves the selection. Done when finished.", [NEXT, DONE, STOP])
                    time.sleep(0.05)
        finally:
            feed.stop()
            renderer.close()
            hb.stop()
        return {"selected": objects[state["selected"]].key}


def main():
    run(Capability)
