"""Example 13's floor box, offline: example 10's drawn kitchen (its fridge, and a microwave added
on the right-hand counter) seen by gen_1_5's scene camera, a simulated driver following the
band's words to the box the placement data gives, and, for a tight task (the microwave), the
hand-off to the wrist camera's ghost (sim.py) for the last centimetres.

Frames: W is odom (z up, the floor z = 0). The appliances' reference points (the handle bars'
fronts, where the placement data is measured from) are placed in W; RegionSpot turns the chair's
pose (base_link in W) into the data's placement and back.

No ROS. Every colour here is the camera image's (a stand-in scene), not the UI's.
"""

from __future__ import annotations

import importlib.util
import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import sim

from ramms_ui_tools import render
from ramms_ui_tools.guides import ARM, OwnerChip
from ramms_ui_tools.lineup import (
    box_sentence,
    box_zone,
    floorbox_overlay,
    hand_off_now,
    is_tight,
)
from ramms_ui_tools.parking import (
    NO_POSE,
    PARKED,
    Face,
    Parking,
    ParkModel,
    Pose2D,
    camera_from_world,
    optical,
    project_polygon,
)
from ramms_ui_tools.placement import PlacementRegion, RegionSpot, anchor_for
from ramms_ui_tools.render import Overlay

HERE = Path(__file__).resolve().parent


def _example10():
    """Example 10's preview module (its drawn kitchen, camera helpers and driver), loaded by
    path as tests/test_parking.py does."""
    path = HERE.parent / "10_drive_to_spot" / "preview.py"
    spec = importlib.util.spec_from_file_location("example10_preview", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


EX10 = _example10()
W_IMG, H_IMG = EX10.W_IMG, EX10.H_IMG
K = EX10.K  # example 10's stand-in intrinsics for the scene OAK's 640 x 400 colour stream

# gen_1_5 (rammp-deployments december_2026/config/robots/gen_1_5/transforms): base_link ->
# arm_mount (world.yaml, fitted 2026-12-08) and arm_mount -> scene_camera (cameras.yaml, fitted
# to the wrist camera 2026-12-09)
T_BASE_ARM = EX10.quat_matrix((0.0775, 0.3440, 0.5020), (0.0, 0.0, 0.0, 1.0))
T_ARM_SCENE = EX10.quat_matrix((0.1976, -0.6402, 0.3757), (0.0222, 0.0520, 0.1650, 0.9847))
T_BASE_OPT = optical(T_BASE_ARM @ T_ARM_SCENE)

# ---------------------------------------------------------------- the kitchen (W = odom)

MW_BODY = ((236, 236, 232), (206, 208, 210), (214, 216, 218))  # stand-in scene
MW_DOOR = (226, 228, 226)  # stand-in scene
MW_GLASS = (40, 42, 46)  # stand-in scene
MW_KNOB = (90, 92, 98)  # stand-in scene
MW_HANDLE = ((70, 72, 78),) * 3  # stand-in scene

# The microwave on the right-hand counter (top 0.92 m): its handle bar's front at (3.40, -1.0),
# the door hinged on the left (+y), 0.303 m wide, as the microwave line-up's start_placement.json
MW_HANDLE_W = (3.40, -1.00)
MW_FRONT = 3.42


def microwave_items():
    hx, hy = MW_HANDLE_W
    z0 = 0.92
    items = EX10.box(MW_FRONT, 3.80, hy - 0.17, hy + 0.33, z0, z0 + 0.30, MW_BODY)
    details = [
        EX10.quad_x(MW_FRONT - 0.002, hy - 0.03, hy + 0.303, z0 + 0.03, z0 + 0.27, MW_DOOR),
        EX10.quad_x(MW_FRONT - 0.004, hy + 0.0, hy + 0.27, z0 + 0.06, z0 + 0.24, MW_GLASS),
    ]
    for k in range(3):
        zk = z0 + 0.22 - 0.05 * k
        details.append(EX10.quad_x(MW_FRONT - 0.004, hy - 0.13, hy - 0.06, zk, zk + 0.03, MW_KNOB))
    bar = (hy - 0.012, hy + 0.004, z0 + 0.07, z0 + 0.23)
    details += EX10.box(hx, MW_FRONT - 0.004, *bar, MW_HANDLE)
    return items, details


_MW_ITEMS, _MW_DETAILS = microwave_items()
WALLS = EX10.WALLS
ITEMS = EX10.ITEMS + _MW_ITEMS
DETAILS = EX10.DETAILS + _MW_DETAILS


def _segment(a, b, T, min_z=0.05):
    P = np.array([a, b], float) @ T[:3, :3].T + T[:3, 3]
    if P[0, 2] < min_z and P[1, 2] < min_z:
        return None
    for i in (0, 1):
        if P[i, 2] < min_z:
            j = 1 - i
            s = (min_z - P[j, 2]) / (P[i, 2] - P[j, 2])
            P[i] = P[j] + s * (P[i] - P[j])
    return P[:, :2] / P[:, 2:3] * (K[0, 0], K[1, 1]) + (K[0, 2], K[1, 2])


def scene(pose: Pose2D) -> np.ndarray:
    """The scene camera's image (RGB) of the kitchen with base_link at `pose` (example 10's
    scene(), with gen_1_5's camera and the microwave)."""
    T = camera_from_world(pose, T_BASE_OPT)
    cam = np.linalg.inv(T)[:3, 3]
    img = np.empty((H_IMG, W_IMG, 3), np.uint8)
    img[:] = EX10.WALL
    floor = np.array([[-6, -8, 0], [3.95, -8, 0], [3.95, 2.1, 0], [-6, 2.1, 0]], float)
    uv = project_polygon(floor, T, K, min_z=0.05)
    if uv is not None:
        EX10.fill(img, uv, EX10.FLOOR)
    for k in np.arange(-6.0, 4.0, 0.6):  # 60 cm tiles
        for a, b in (((k, -8, 0), (k, 2.1, 0)), ((-6, k, 0), (3.95, k, 0))):
            if b[0] > 3.95 or a[1] > 2.1:
                continue
            s = _segment(a, b, T)
            if s is not None:
                p = np.round(s * 16).astype(np.int32)
                cv2.line(img, tuple(p[0]), tuple(p[1]), EX10.GROUT, 1, cv2.LINE_8, shift=4)
    faces = []
    for rank, group in enumerate((WALLS, ITEMS, DETAILS)):  # details (doors, handles) on top
        for P, n, c in group:
            if float(n @ (P.mean(axis=0) - cam)) >= 0:
                continue
            Pc = P @ T[:3, :3].T + T[:3, 3]
            faces.append((rank, float(Pc[:, 2].mean()), P, n, c))
    faces.sort(key=lambda f: (f[0], -f[1]))
    light = np.array([-0.5, 0.3, 0.8]) / np.linalg.norm([-0.5, 0.3, 0.8])
    for _, _, P, n, c in faces:
        uv = project_polygon(P, T, K, min_z=0.05)
        if uv is None or len(uv) < 3:
            continue
        shade = 0.82 + 0.18 * abs(float(n @ light))
        EX10.fill(img, uv, tuple(int(min(255, v * shade)) for v in c))
    return img


# ---------------------------------------------------------------- the appliances in W


@dataclass(frozen=True)
class Place:
    """An appliance in the kitchen: its Face (odom3d or a measured front would give it), the
    reference point the data is measured from, where the chair starts, the button."""

    name: str
    face: Face
    handle_W: tuple
    start: Pose2D
    tasks: tuple | None = None  # None: the appliance's (sim.Appliance) tasks
    button: str = "Open the door"


FRIDGE = Place(
    "fridge",
    EX10.FRIDGE,  # Face(3.2, 0.3, pi, 0.75, 0.7, "fridge")
    (3.19, 0.60),  # the lower handle bar's front (example 10's drawn handle)
    Pose2D(-0.40, 1.30, 0.10),
)
MICROWAVE = Place(
    "microwave",
    Face(MW_FRONT, MW_HANDLE_W[1] + 0.08, math.pi, 0.50, 0.38, "microwave"),
    MW_HANDLE_W,
    Pose2D(0.55, -0.70, -0.15),
)
PLACES = {p.name: p for p in (FRIDGE, MICROWAVE)}
FOUR = ("mw_open", "mw_grab", "mw_place", "mw_button")  # the microwave without the close


def spot_for(place: Place, region: PlacementRegion, aim: str = "box") -> RegionSpot:
    return RegionSpot(region, anchor_for(place.face, place.handle_W), aim=aim)


def model_for(place: Place, spot: RegionSpot) -> ParkModel:
    """ParkModel on the region with example 10's tuning (driving from metres away)."""
    return ParkModel(
        None, place.face, spot.region.chair.footprint, region=spot, task="open the door"
    )


# ---------------------------------------------------------------- a run


@dataclass(frozen=True)
class Shot:
    """One frame: the time, the panel (message, buttons), the state, and either the scene
    camera (base_link's pose and the overlay) or the wrist camera (a sim.Frame)."""

    t: float
    panel: tuple
    state: str
    pose: Pose2D | None = None
    overlay: Overlay | None = None
    wrist: object = None


def frame_image(place: Place, shot: Shot) -> np.ndarray:
    """The 720 x 720 frame (RGB)."""
    if shot.wrist is not None:
        app = sim.APPLIANCES[place.name]
        return sim.frame_image(app, shot.wrist.view, shot.wrist.q, "zone")
    return render(scene(shot.pose), shot.overlay, bgr=False, aspect=1.0, height=720)


def overlay_for(place: Place, spot: RegionSpot, p: Parking | None, pose: Pose2D, **kw):
    zone = None
    if p is not None and p.state != NO_POSE:
        zone = box_zone(spot.box(place.face), camera_from_world(pose, T_BASE_OPT), K)
    return floorbox_overlay(p, zone, appliance=place.name, button=place.button, **kw)


def run(
    place: Place, *, look_s=0.75, hold_s=2.0, empty_s=2.0, stop_s=1.0, arm_s=1.0, max_s=60.0
) -> list[Shot]:
    """The floor box run, one Shot per 1/FPS s. The microwave: no zone for all five tasks (said
    for `empty_s`), the box for the other four; it is tight, so within HANDOFF_M of the target
    the band says stop, the arm moves to the view pose (`arm_s`) and the wrist camera's ghost
    finishes the line-up (sim.run from where the chair stopped). The fridge parks in its box."""
    app = sim.APPLIANCES[place.name]
    full = sim.region_for(app, place.tasks)
    shots: list[Shot] = []
    t, dt = 0.0, 1.0 / sim.FPS
    pose = place.start
    anyway = "Open anyway"
    region = full
    if full.empty:
        e = full.explain()
        panel = (e.sentence(place.name), ["Line up for the rest", "Stop"])
        ov = floorbox_overlay(None, message=e.short(), appliance=place.name)
        for _ in range(int(empty_s * sim.FPS)):
            shots.append(Shot(t, panel, "no_zone", pose, ov))
            t += dt
        region = full.partial()
    spot = spot_for(place, region)
    model = model_for(place, spot)
    tight = is_tight(spot)
    for _ in range(int(look_s * sim.FPS)):
        p = model.update(None, t)
        panel = (box_sentence(p, place.name, place.button)[0], [anyway, "Stop"])
        shots.append(Shot(t, panel, NO_POSE, pose, overlay_for(place, spot, p, pose)))
        t += dt
    driver = EX10.Driver(pause_at=0.0, pause_s=0.0)
    centre = spot.footprint.centre
    parked_at = None
    stopping = None
    while True:
        for _ in range(sim.SUB):
            p = model.update(pose, t)
            v, w = (0.0, 0.0) if stopping is not None else driver(p, t)
            pose = sim.step_pose(pose, v, w, dt / sim.SUB, centre)
            t += dt / sim.SUB
        p = model.update(pose, t)
        if tight and stopping is None and hand_off_now(p):
            stopping = t
        if stopping is not None:
            panel = (
                f"Stop here. The arm will look at the {place.name} to line up the last "
                "centimetres.",
                [anyway, "Stop"],
            )
            ov = overlay_for(place, spot, p, pose, stop="Stop here")
            shots.append(Shot(t, panel, "handoff", pose, ov))
            if t - stopping >= stop_s:
                break
            continue
        text = box_sentence(p, place.name, place.button, anyway)[0]
        buttons = [place.button, "Stop"] if p.state == PARKED else [anyway, "Stop"]
        shots.append(Shot(t, (text, buttons), p.state, pose, overlay_for(place, spot, p, pose)))
        if p.state == PARKED and parked_at is None:
            parked_at = t
        if parked_at is not None and t - parked_at >= hold_s:
            return shots
        if t > max_s:
            raise RuntimeError(f"{place.name}: not parked in {max_s} s, at {pose}")
    # the hand-off: the arm to the view pose, then the wrist camera's ghost
    panel = (f"The arm is moving to look at the {place.name}.", ["Stop"])
    ov = Overlay(
        message="Arm moving to look",
        layers=(OwnerChip(ARM, place.name.capitalize(), title=f"Looking at the {place.name}"),),
    )
    for _ in range(int(arm_s * sim.FPS)):
        t += dt
        shots.append(Shot(t, panel, "arm", pose, ov))
    q = spot.placement(pose, place.face)
    for f in sim.run(app, tasks=region.tasks, start=q, look_s=0.25, hold_s=hold_s, t0=t + dt):
        shots.append(Shot(f.t, f.panel, f.state, wrist=f))
    return shots


def still(place: Place, rel: Pose2D, *, tasks=None, settle=True) -> Shot:
    """A Shot of the chair standing still at `rel` from the box's goal (base_link), settled."""
    app = sim.APPLIANCES[place.name]
    region = sim.region_for(app, tasks or place.tasks)
    if region.empty:
        e = region.explain()
        spot = spot_for(place, region.partial())
        pose = spot.box(place.face).goal * rel
        panel = (e.sentence(place.name), ["Line up for the rest", "Stop"])
        ov = floorbox_overlay(None, message=e.short(), appliance=place.name)
        return Shot(0.0, panel, "no_zone", pose, ov)
    spot = spot_for(place, region)
    model = model_for(place, spot)
    pose = spot.box(place.face).goal * rel
    p = model.update(pose, 0.0)
    if settle:
        for k in range(1, 12):
            p = model.update(pose, 0.25 * k)
    text = box_sentence(p, place.name, place.button)[0]
    return Shot(0.0, (text, []), p.state, pose, overlay_for(place, spot, p, pose))


__all__ = ["FOUR", "PLACES", "Shot", "frame_image", "run", "scene", "still"]
