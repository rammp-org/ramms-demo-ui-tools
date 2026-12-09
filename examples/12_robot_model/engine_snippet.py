"""Example 12 in an engine: what the robot thinks, drawn over fridge_peering_mode's wrist view. A
reference sketch, NOT run or imported by the tests.

It needs the RAMMP stack: capability_engine and capability_ui (rammp-kitchen-capability-engines),
rclpy, tf2_ros, sensor_msgs, fridge_peering_mode's own modules (front_measure, obstacles, items;
branch feature/11-shelf-view, 47e10cc, and feature/11-shelf-view-grabsync for the chair layers), a
UI bridge and RammpUI. Names taken from that branch on 2026-12-09:

  - S is arm.frame, `arm_mount` (rammp_arm.FRAME); the wrist camera is /wrist_camera/color/
    image_raw with /wrist_camera/color/camera_info, its optical frame in the image's header;
  - the measured front: node._fpm_measure_front (front_measure.FrontMeasure on the scene camera,
    SAM 3 cross-checked by a depth plane), then arm_views._check_front (SAM 3 again on the
    look-at's wrist frame); both are front dicts (origin, R, normal, width, height, depth);
  - the model: obstacles.fridge_boxes(front, cfg), the list arm_views._push_world hands
    PlannerWorld.push (self.arm.set_obstacles' dict form), built on the front the run holds;
    with front_source "odom3d_unsafe" that is odom3d's box front, 85 to 417 mm toward the robot;
  - the items: items.Item (center in S, size along the held front's axes n, a, up);
  - the chair and the user: cuRobo's seat and person layers (fridge_peering_mode chair/, copied
    from rammp-deployments gen_1_5/curobo by `make sync-chair`);
  - the arm: its link frames in TF (arm_shoulder_link ... arm_end_effector_link).

What it shows:
  - RobotModel: the engine's world model in one place, filled where the engine already has each
    piece (the front measured, the boxes pushed to the planner, the items found, the selection),
    recomputing the gap whenever the front is measured again;
  - the feed: the frame's own stamp looked up in TF (arm_mount -> the optical frame) in the
    Feed's decode hook, the model projected for THAT frame, so it stays on the fridge while the
    arm moves (or the same in the feed process: FollowCamera, at the end);
  - the Top view button on the panel toggles the inset (off at the start of every run).

Display only. Nothing here calls the arm, holds it, or refuses a move: the gap is shown, never
acted on (Alex, 2026-12-09). `WARN_ABOVE_M` stays None until a threshold is chosen from tests;
then the pill turns DANGER with the word "off", and still nothing stops.
"""

import threading
import time

import numpy as np
from capability_ui import STOP

from ramms_ui_tools import Feed, Overlay, make_renderer
from ramms_ui_tools.boxes import scale_K
from ramms_ui_tools.ros import image_array, image_msg
from ramms_ui_tools.world import (
    FIXED,
    ITEM,
    SELECTED,
    Cuboid,
    FollowCamera,
    Front,
    Scene,
    Target,
    cuboids_from_obstacles,
    tf_matrix,
)

S = "arm_mount"  # rammp_arm.FRAME
WRIST_IMAGE = "/wrist_camera/color/image_raw"
WRIST_INFO = "/wrist_camera/color/camera_info"
ARM_LINKS = (  # base to the wrist camera's mount: the top view's arm
    "arm_base_link",
    "arm_shoulder_link",
    "arm_half_arm_2_link",
    "arm_forearm_link",
    "arm_spherical_wrist_2_link",
    "arm_end_effector_link",
)
PREFIX = "fridge_peering_"  # obstacles.PREFIX
WARN_ABOVE_M = None  # no tolerance yet: a distance, no verdict
TOP_ON = {"button_id": "top_view", "label": "Top view"}
TOP_OFF = {"button_id": "top_view", "label": "Hide top view"}


def stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class RobotModel:
    """The engine's world model for the overlay: thread-safe, cheap. The engine calls the setters
    where it already has each piece; the feed's thread calls scene() every frame."""

    def __init__(self, chair_layers, person_layers):
        self._lock = threading.Lock()
        self._boxes = ()  # what the planner holds (FIXED)
        self._items = ()  # ITEM / SELECTED
        self._model_front = None  # the front the boxes were built on
        self._measured = None  # the latest front the camera measured
        self._target = None
        self._chair = cuboids_from_obstacles(chair_layers)
        self._person = cuboids_from_obstacles(person_layers)
        self._arm = ()
        self.top_view = False  # off at the start of a run; the panel's button toggles it

    # ---- where the engine already has each piece

    def planned(self, boxes, front) -> None:
        """arm_views._push_world, after PlannerWorld.push(boxes) returned True: what cuRobo plans
        around, and the front it was built on."""
        with self._lock:
            self._boxes = cuboids_from_obstacles(boxes, kind=FIXED, prefix=PREFIX)
            self._model_front = Front.of(front)

    def measured(self, front) -> None:
        """node._fpm_measure_front's front, then arm_views._check_front's (the wrist camera's,
        as front_measure.front_dict(got.offset, got.lateral, ...)): every new measurement
        replaces the last, and the gap is recomputed from it."""
        with self._lock:
            self._measured = Front.of(front)

    def items(self, items, selected_id, front) -> None:
        """Shelf view's items (items.Item: center in S, size along the front's n, a, up) and the
        selection; the grab's target at the selected item's centre, approaching along n."""
        from fridge_peering_mode.items import front_basis  # the engine's own

        _, B = front_basis(front)
        R = tuple(map(tuple, B))
        out, target = [], None
        for it in items:
            chosen = it.item_id == selected_id
            out.append(Cuboid(it.item_id, it.center, it.size, R, SELECTED if chosen else ITEM))
            if chosen:
                target = Target(it.center, tuple(B[:, 0]))
        with self._lock:
            self._items, self._target = tuple(out), target

    def arm(self, points) -> None:
        with self._lock:
            self._arm = tuple(tuple(float(v) for v in p) for p in points)

    def scene(self) -> Scene | None:
        with self._lock:
            if not self._boxes:
                return None  # nothing sent to the planner yet: nothing to show
            return Scene(
                cuboids=self._boxes + self._items,
                model_front=self._model_front,
                measured_front=self._measured,
                chair=self._chair,
                keep_out=self._person,
                arm=self._arm,
                target=self._target,
            )


# ---------------------------------------------------------------- in fridge_peering_mode's run


def session_with_model(engine, ctx, ui, front, cfg):
    """The shape of node._fpm_session with the model on the feed. The shelf view's own steps are
    elided (...); the model's lines are the ones to add."""
    import yaml
    from fridge_peering_mode.body_layers import LAYER_DIR  # chair/ (make sync-chair)
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import TransformException

    log = engine.get_logger()
    tf = engine.create_action_tf_buffer()
    layers = {
        k: yaml.safe_load((LAYER_DIR / f"layer_mebot_{k}.yaml").read_text())
        for k in ("seat", "person")
    }
    model = RobotModel(layers["seat"], layers["person"])
    model.measured(front)  # the scene camera's front, measured before anything moved
    state = {"info": None, "T": None, "msg": None}

    def lookup(target, source, stamp=None):
        when = Time() if stamp is None else Time(nanoseconds=int(stamp * 1e9))
        try:
            return tf_matrix(tf.lookup_transform(target, source, when))
        except TransformException:
            return None

    def decode(msg):  # the feed's thread: the frame, and the camera's pose at ITS stamp
        T = lookup(msg.header.frame_id, S, stamp_s(msg.header))
        state["T"] = T if T is not None else lookup(msg.header.frame_id, S)  # the arm still
        state["msg"] = msg
        return image_array(msg)

    def overlay(now):  # the feed's thread, right after decode: the model for THAT frame
        base = Overlay(title="Top shelf", hints=("< > item", "hold at an end to exit"))
        scene, info, msg, T = model.scene(), state["info"], state["msg"], state["T"]
        if scene is None or info is None or msg is None or T is None:
            return base  # no pose, no model: never a model drawn at a guessed pose
        K = scale_K(info.k, (msg.width, msg.height), (info.width, info.height))
        extra = scene.layers(
            T, K, (msg.width, msg.height), top_view=model.top_view, warn_above_m=WARN_ABOVE_M
        )
        return Overlay(title=base.title, hints=base.hints, layers=(*base.layers, *extra))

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
    engine.create_action_subscription(Image, WRIST_IMAGE, feed.set_source, qos_profile_sensor_data)
    engine.create_action_subscription(
        CameraInfo, WRIST_INFO, lambda m: state.update(info=m), qos_profile_sensor_data
    )

    def panel(sentence, buttons):
        """Shelf view's panel (RosIo._send) with the toggle before Stop."""
        ui.send(sentence, [*buttons, TOP_OFF if model.top_view else TOP_ON, STOP])

    try:
        with ui.overlay_shown():
            feed.start()
            # ... the look-at, planned with the fridge's boxes (arm_views._push_world):
            #     boxes = fridge_boxes(front, cfg)
            #     if world.push(boxes, label):
            #         model.planned(boxes, front)  # what cuRobo now plans around
            # ... the wrist check (arm_views._check_front): got = scanner.front(...)
            #     model.measured(front_dict(got.offset, lateral, height, axes, w, h, depth))
            #     (the gap is recomputed from it; a check that refuses still ends the run as now)
            # ... the scan's items and each change of selection:
            #     model.items(items, selected.item_id, front)
            panel("Choose an item with the joystick, then press Grab.", [])  # shelf view's words
            while True:  # shelf view's loop (ShelfView.run), only the model's part shown
                ctx.checkpoint()
                model.arm(
                    [T[:3, 3] for T in (lookup(S, link) for link in ARM_LINKS) if T is not None]
                )
                event = ctx.poll_ui_event()
                if event and event.get("type") == "button":
                    if event.get("button_id") == TOP_ON["button_id"]:
                        model.top_view = not model.top_view  # display only
                        panel("Choose an item with the joystick, then press Grab.", [])
                    # ... Grab, Exit, Stop as shelf view handles them
                time.sleep(1 / 30)
    finally:
        feed.stop()
        renderer.close()


# ---------------------------------------------------------------- or in the feed process


def with_feed_process(fp, model: RobotModel, info, overlay: Overlay):
    """With feedproc.FeedProcess(RosTransport(WRIST_IMAGE, tf=True)): send a FollowCamera whenever
    the scene, the selection or the top view changes; the feed process looks the camera's pose up
    at each frame's stamp itself."""
    scene = model.scene()
    if scene is None:
        fp.set_overlay(overlay)
        return
    K = np.asarray(info.k, float).reshape(3, 3)  # the stream at camera_info's size (else scale_K)
    fp.set_overlay(
        FollowCamera(
            overlay,
            scene,
            tuple(map(tuple, np.asarray(K))),
            (info.width, info.height),
            frame=S,
            top_view=model.top_view,
            warn_above_m=WARN_ABOVE_M,
        )
    )
