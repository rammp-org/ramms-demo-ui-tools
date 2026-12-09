"""Example 13's offline run: a drawn appliance seen by the wrist camera at the view pose, a
simulated driver following the band's words, and the region's guide (ParkModel(region=...),
lineup.LineUp) for the fridge and the microwave. preview.py and abra_frames.py draw from it.

No ROS. Every colour here is the camera image's (a stand-in scene), not the UI's.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import render
from ramms_ui_tools.lineup import FRIDGE, MICROWAVE, LineUp, lineup_overlay
from ramms_ui_tools.lineup import sentence as panel_sentence
from ramms_ui_tools.parking import (
    BACK,
    FORWARD,
    NO_POSE,
    PARKED,
    TURN_LEFT,
    TURN_RIGHT,
    Face,
    Parking,
    ParkModel,
    Pose2D,
)
from ramms_ui_tools.place import Camera, look_at
from ramms_ui_tools.placement import PlacementData, PlacementRegion, RegionSpot

HERE = Path(__file__).resolve().parent
DATA = HERE / "data"
FPS = 4.0
SUB = 6
W_IMG, H_IMG = 640, 400

# ---------------------------------------------------------------- the cameras (arm_mount)

# The microwave line-up's wrist camera at the view pose (PR #173's test: the 06:28 look on
# gen_1_5) and its intrinsics, 640 x 400.
T_MOUNT_WRIST = np.array(
    [
        [-0.04709238, -0.41685027, 0.90775446, 0.09722399],
        [-0.99568431, -0.05316453, -0.0760677, -0.15141668],
        [0.07996918, -0.90741908, -0.41254763, 0.62310934],
        [0.0, 0.0, 0.0, 1.0],
    ]
)
K_WRIST = np.array([[398.443, 0.0, 337.992], [0.0, 398.350, 203.154], [0.0, 0.0, 1.0]])
MICROWAVE_CAM = Camera(K_WRIST, T_MOUNT_WRIST, (W_IMG, H_IMG))
# The fridge: a stand-in view pose, the wrist camera higher and further back, looking at the door
FRIDGE_CAM = Camera(K_WRIST, look_at((-0.12, -0.08, 0.95), (0.92, 0.02, 0.12)), (W_IMG, H_IMG))

# ---------------------------------------------------------------- the drawn scenes (object frame)
# Object frame O: origin the handle bar's front at mid-bar height (x, y) with z as arm_mount's;
# u into the appliance, v to the left seen from the chair (the hinge side).

WALL = (214, 206, 190)  # stand-in scene
TILE = (190, 182, 168)  # stand-in scene
COUNTER = (176, 170, 160)  # stand-in scene
COUNTER_EDGE = (120, 112, 100)  # stand-in scene
FLOOR = (150, 140, 126)  # stand-in scene
WHITE_BODY = (236, 236, 232)  # stand-in scene
DOOR = (226, 228, 226)  # stand-in scene
GLASS = (40, 42, 46)  # stand-in scene
HANDLE = (70, 72, 78)  # stand-in scene
KNOB = (90, 92, 98)  # stand-in scene
STEEL = (208, 212, 216)  # stand-in scene
CABINET = (150, 118, 86)  # stand-in scene


def quad(u, v0, v1, z0, z1, colour):
    """A face toward the chair (normal -u) at depth u."""
    P = np.array([[u, v0, z0], [u, v1, z0], [u, v1, z1], [u, v0, z1]], float)
    return (P, np.array([-1.0, 0, 0]), colour)


def top(z, u0, u1, v0, v1, colour):
    P = np.array([[u0, v0, z], [u1, v0, z], [u1, v1, z], [u0, v1, z]], float)
    return (P, np.array([0.0, 0, 1]), colour)


def box(u0, u1, v0, v1, z0, z1, front, side):
    sides = [
        (np.array([[u0, v0, z0], [u1, v0, z0], [u1, v0, z1], [u0, v0, z1]]), (0, -1, 0)),
        (np.array([[u0, v1, z0], [u1, v1, z0], [u1, v1, z1], [u0, v1, z1]]), (0, 1, 0)),
        (np.array([[u0, v0, z1], [u1, v0, z1], [u1, v1, z1], [u0, v1, z1]]), (0, 0, 1)),
    ]
    return [quad(u0, v0, v1, z0, z1, front)] + [(P, np.array(n, float), side) for P, n in sides]


def microwave_scene():
    """Back faces first: the wall, the counter, the microwave (MICROWAVE's door and handle)."""
    z_c = MICROWAVE.z[0] - 0.02
    items = [quad(0.45, -1.4, 1.4, z_c, 1.2, WALL)]
    for z in np.arange(z_c + 0.10, 1.2, 0.10):  # tile grout
        items.append(quad(0.449, -1.4, 1.4, z, z + 0.006, TILE))
    items += [
        top(z_c, -0.40, 0.45, -1.4, 1.4, COUNTER),
        quad(-0.40, -1.4, 1.4, z_c - 0.04, z_c, COUNTER_EDGE),
    ]
    items += box(0.02, 0.40, -0.17, 0.33, z_c, MICROWAVE.z[1] + 0.02, WHITE_BODY, STEEL)
    items.append(quad(0.018, -0.03, MICROWAVE.width, MICROWAVE.z[0], MICROWAVE.z[1], DOOR))
    items.append(
        quad(
            0.016,
            0.03,
            MICROWAVE.width - 0.03,
            MICROWAVE.z[0] + 0.035,
            MICROWAVE.z[1] - 0.035,
            GLASS,
        )
    )
    for k in range(3):
        zk = MICROWAVE.z[1] - 0.05 - 0.05 * k
        items.append(quad(0.016, -0.13, -0.06, zk - 0.015, zk + 0.015, KNOB))
    b = MICROWAVE.bar_z
    items += box(
        0.0, 0.018, -0.012, 0.004, b - MICROWAVE.bar_half, b + MICROWAVE.bar_half, HANDLE, HANDLE
    )
    return items


def fridge_scene():
    """The floor, the wall, a counter run to the right, the fridge (FRIDGE's door and bar)."""
    floor_z = -0.502
    items = [top(floor_z, -1.5, 0.70, -1.6, 1.6, FLOOR), quad(0.70, -1.6, 1.6, floor_z, 1.4, WALL)]
    items += box(0.06, 0.66, -1.6, -0.09, floor_z, 0.38, CABINET, CABINET)
    items.append(top(0.38, 0.04, 0.66, -1.6, -0.09, COUNTER))
    items += box(0.04, 0.66, -0.08, 0.42, floor_z, 0.92, STEEL, STEEL)
    items.append(quad(0.035, -FRIDGE.past, FRIDGE.width, FRIDGE.z[0], FRIDGE.z[1], WHITE_BODY))
    items.append(quad(0.035, -FRIDGE.past, FRIDGE.width, FRIDGE.z[1] + 0.02, 0.90, WHITE_BODY))
    b = FRIDGE.bar_z
    items += box(
        0.0, 0.035, -0.014, 0.006, b - FRIDGE.bar_half, b + FRIDGE.bar_half, HANDLE, HANDLE
    )
    return items


def draw_scene(items, camera: Camera, q) -> np.ndarray:
    """The camera's image (RGB) of `items` (object frame) for placement q (x, y, yaw deg)."""
    yaw = math.radians(q[2])
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    t = np.array([q[0], q[1], 0.0])
    T = np.linalg.inv(camera.T_S_cam)
    eye = camera.T_S_cam[:3, 3]
    img = np.empty((H_IMG, W_IMG, 3), np.uint8)
    img[:] = WALL
    faces = []
    for k, (P, n, colour) in enumerate(items):
        Pm = P @ R.T + t
        nm = R @ n
        if float(nm @ (Pm.mean(axis=0) - eye)) >= 0:
            continue
        Pc = Pm @ T[:3, :3].T + T[:3, 3]
        faces.append((k, Pc, nm, colour))
    light = np.array([-0.6, 0.3, 0.75])
    light /= np.linalg.norm(light)
    for _, Pc, nm, colour in faces:  # items are listed back to front
        uv = _clip_project(Pc, camera.K)
        if uv is None:
            continue
        shade = 0.80 + 0.20 * abs(float(nm @ light))
        pts = np.round(uv * 16).astype(np.int32).reshape(-1, 1, 2)
        cv2.fillPoly(img, [pts], tuple(int(min(255, v * shade)) for v in colour), cv2.LINE_8, 4)
    return img


def _clip_project(P, K, min_z=0.05):
    out = []
    n = len(P)
    for i in range(n):
        p, r = P[i], P[(i + 1) % n]
        if p[2] >= min_z:
            out.append(p)
        if (p[2] >= min_z) != (r[2] >= min_z):
            out.append(p + (min_z - p[2]) / (r[2] - p[2]) * (r - p))
    if len(out) < 3:
        return None
    C = np.array(out)
    return C[:, :2] / C[:, 2:3] * (K[0, 0], K[1, 1]) + (K[0, 2], K[1, 2])


# ---------------------------------------------------------------- the appliances


@dataclass(frozen=True)
class Appliance:
    name: str
    data: str
    tasks: tuple
    front: object
    camera: Camera
    scene: object
    span_m: float
    start: tuple  # the placement the run starts from (x, y, yaw deg)
    button: str = "Open the door"
    title: str = ""


FRIDGE_RUN = Appliance(
    "fridge",
    "fridge.json",
    ("fridge_open", "fridge_close", "fridge_peer", "fridge_grab"),
    FRIDGE,
    FRIDGE_CAM,
    fridge_scene,
    0.62,
    (1.12, -0.14, 9.0),
    title="Line up with the fridge",
)
MICROWAVE_RUN = Appliance(
    "microwave",
    "microwave.json",
    ("mw_open", "mw_close", "mw_grab", "mw_place", "mw_button"),
    MICROWAVE,
    MICROWAVE_CAM,
    microwave_scene,
    0.5,
    (0.95, -0.20, 8.0),
    title="Line up with the microwave",
)
APPLIANCES = {a.name: a for a in (FRIDGE_RUN, MICROWAVE_RUN)}

# The appliance stands at the origin of W, its front facing -x: a parking.Face there (the
# reference at its centre, RegionSpot's default anchor).
FACE = {name: Face(0.0, 0.0, math.pi, 0.4, 0.5, name) for name in APPLIANCES}


def region_for(app: Appliance, tasks=None) -> PlacementRegion:
    return PlacementRegion(PlacementData.load(DATA / app.data), tasks or app.tasks)


def model_for(region: PlacementRegion, app: Appliance):
    """ParkModel on the region, tuned as the microwave line-up tunes it (short moves)."""
    spot = RegionSpot(region)
    face = FACE[app.name]
    return spot, ParkModel(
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


# ---------------------------------------------------------------- the driver


class Driver:
    """Someone reading the band: the first move, steering a little when the second is a turn;
    slow, as lining up is (at most 0.12 m/s and 0.25 rad/s)."""

    def __call__(self, p: Parking) -> tuple[float, float]:
        if p.state not in ("far", "near") or not p.steps:
            return 0.0, 0.0
        s = p.steps[0]

        def turn(step, gain=1.5, lo=0.05, hi=0.25):
            sign = 1.0 if step.kind == TURN_LEFT else -1.0
            return sign * min(hi, max(lo, gain * step.amount))

        if s.kind in (TURN_LEFT, TURN_RIGHT):
            return 0.0, turn(s)
        if s.kind in (FORWARD, BACK):
            need = abs(p.offset.ahead) if p.offset is not None else s.amount
            v = min(0.12, max(0.02, 0.8 * min(need, s.amount)))
            w = 0.0
            if len(p.steps) > 1 and p.steps[1].kind in (TURN_LEFT, TURN_RIGHT):
                w = turn(p.steps[1], gain=0.6, lo=0.02, hi=0.08)
            return (v if s.kind == FORWARD else -v), w
        return 0.0, 0.0


def step_pose(pose: Pose2D, v, w, dt, centre) -> Pose2D:
    """Differential drive about the footprint's centre (the drive axle)."""
    ref = Pose2D(*centre)
    return pose * ref * Pose2D(v * dt, 0.0, w * dt) * ref.inverse()


# ---------------------------------------------------------------- a run


@dataclass(frozen=True)
class Frame:
    """One frame of a run: the time, the chair's placement, the view, the panel."""

    t: float
    q: tuple
    view: object
    panel: tuple  # (message, [buttons])
    state: str


def run(
    app: Appliance,
    *,
    look_s=0.75,
    hold_s=2.0,
    empty_s=2.5,
    max_s=60.0,
    tasks=None,
    start=None,
    t0=0.0,
) -> list[Frame]:
    """The whole run-through, one Frame per 1/FPS s: (the microwave: the five tasks have no
    zone, said for `empty_s`, then the rest), looking, lining up, lined up for `hold_s`.
    `tasks` and `start` (a placement) override the appliance's: the floor box's hand-off starts
    here with the four tasks, from where the chair stopped, at time t0."""
    frames: list[Frame] = []
    full = region_for(app, tasks)
    region = full
    lu = LineUp(app.front, app.camera, full.chair, span_m=app.span_m)
    face = FACE[app.name]
    start = app.start if start is None else tuple(start)
    t = t0
    dt = 1.0 / FPS
    if full.empty:
        e = full.explain()
        spot0 = RegionSpot(full.with_tasks(e.partial))
        pose = spot0.goal_for(start, face)
        q = tuple(spot0.placement(pose, face))
        view = lu.empty_view(e, q)
        panel = (e.sentence(app.name), ["Line up for the rest", "Stop"])
        for _ in range(int(empty_s * FPS)):
            frames.append(Frame(t, q, view, panel, "no_zone"))
            t += dt
        region = full.partial()
    spot, model = model_for(region, app)
    pose = spot.goal_for(start, face)
    lu = LineUp(app.front, app.camera, region.chair, span_m=app.span_m, crop_on=region.robust)
    driver = Driver()
    anyway = "Open anyway"
    centre = region.chair.footprint.centre
    for _ in range(int(look_s * FPS)):  # the first looks: no pose yet
        p = model.update(None, t)
        q = tuple(spot.placement(pose, face))
        text, _ = panel_sentence(p, app.name, app.button)
        frames.append(Frame(t, q, lu.view(p), (text, [anyway, "Stop"]), NO_POSE))
        t += dt
    parked_at = None
    while True:
        for _ in range(SUB):
            p = model.update(pose, t)
            v, w = driver(p)
            pose = step_pose(pose, v, w, dt / SUB, centre)
            t += dt / SUB
        p = model.update(pose, t)
        q = tuple(spot.placement(pose, face))
        text, _ = panel_sentence(p, app.name, app.button, anyway)
        buttons = [app.button, "Stop"] if p.state == PARKED else [anyway, "Stop"]
        frames.append(Frame(t, q, lu.view(p), (text, buttons), p.state))
        if p.state == PARKED and parked_at is None:
            parked_at = t
        if parked_at is not None and t - parked_at >= hold_s:
            break
        if t - t0 > max_s:
            raise RuntimeError(f"{app.name}: not lined up in {max_s} s, at {q}")
    return frames


def still(app: Appliance, q, *, tasks=None, settle=True):
    """The view for a chair standing still at placement q (a fresh model, settled)."""
    region = region_for(app, tasks)
    face = FACE[app.name]
    lu = LineUp(app.front, app.camera, region.chair, span_m=app.span_m, crop_on=region.robust)
    if region.empty:
        e = region.explain()
        spot = RegionSpot(region.with_tasks(e.partial))
        return lu.empty_view(e, tuple(spot.placement(spot.goal_for(q, face), face))), None
    spot, model = model_for(region, app)
    pose = spot.goal_for(q, face)
    p = model.update(pose, 0.0)
    if settle:
        for k in range(1, 9):
            p = model.update(pose, 0.25 * k)
    return lu.view(p), p


def frame_image(app: Appliance, f_view, q, design: str) -> np.ndarray:
    """The 720 x 720 frame (RGB) for a view and the chair's placement."""
    img = draw_scene(app.scene(), app.camera, q)
    ov = lineup_overlay(f_view, design, title=app.title, button=app.button)
    return render(img, ov, bgr=False, aspect=1.0, height=720)


__all__ = ["APPLIANCES", "FPS", "Frame", "frame_image", "region_for", "run", "still"]
