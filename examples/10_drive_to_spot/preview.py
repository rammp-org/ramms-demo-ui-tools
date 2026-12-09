"""Example 10, offline: drive to a spot. A simulated driver follows the guide's words from 2.5 m
away to the parking spot in front of a fridge, seen through the chair's scene camera (a drawn
kitchen, flatbot's camera extrinsics), into examples/10_drive_to_spot/out/:

    drive.gif          the whole run, 4 fps, half size: aim (turn right), drive, the zone on the
                       floor, stop short (the limit shows), creep in, parked, Start, hand-off
    states.png         four states side by side (half size): aiming, approaching, stopped short,
                       parked
    drive_to_spot.png  one full-size (720 x 720) frame while approaching

    uv run --python 3.10 --with-editable . python examples/10_drive_to_spot/preview.py
        [--process] [--out DIR]

No ROS. The chair's pose is integrated from the simulated driver's (v, w): the driver reads only
the guide's first step, as a person reading the band would, and pauses once short of the spot.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Feed, Overlay, make_renderer
from ramms_ui_tools.gestures import DOWN
from ramms_ui_tools.guides import ENABLED, SHARED, Phase, guide_for
from ramms_ui_tools.parking import (
    BACK,
    FAR,
    FORWARD,
    NEAR,
    NO_POSE,
    PARKED,
    SETTLING,
    TURN_LEFT,
    TURN_RIGHT,
    Face,
    Parking,
    ParkModel,
    Pose2D,
    Reason,
    Reasons,
    Spot,
    camera_from_world,
    floor_zone,
    optical,
    project_polygon,
)
from ramms_ui_tools.preview import write_gif, write_png

OUT = Path(__file__).resolve().parent / "out"
FPS = 4.0
SUB = 6  # integration substeps per frame
ENGINE = "Fridge view"
BUTTON = "Look inside"
W_IMG, H_IMG = 640, 400

# ---------------------------------------------------------------- the robot (stand-ins)


def quat_matrix(xyz, q) -> np.ndarray:
    x, y, z, w = q
    T = np.eye(4)
    T[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    T[:3, 3] = xyz
    return T


# rammp-deployments december_2026/config/robots/flatbot/transforms: base_link -> arm_mount
# (world.yaml) and arm_mount -> scene_camera (cameras.yaml, the x-forward body frame)
T_BASE_ARM = quat_matrix((0.5193, 0.3080, 0.4958), (0.0, 0.0, 0.0, 1.0))
T_ARM_CAM = quat_matrix((0.3064, -0.5723, 0.4270), (-0.0197, 0.0578, 0.2050, 0.9769))
T_BASE_OPT = optical(T_BASE_ARM @ T_ARM_CAM)
# a stand-in K for a 640 x 400 colour stream, ~95 deg across (the scene OAK's colour lens)
K = np.array([[293.0, 0.0, 320.0], [0.0, 293.0, 200.0], [0.0, 0.0, 1.0]])

# ---------------------------------------------------------------- the task (stand-ins)

FRIDGE = Face(3.2, 0.3, math.pi, 0.75, 0.7, "fridge")  # in odom: its door faces -x
SPOT = Spot(
    standoff=0.45,  # the footrests 45 cm from the door
    left=-0.20,  # the chair 20 cm right of the fridge's middle: the arm (left) is centred
    reasons=Reasons(
        far=Reason("Too far to reach", "Too far: the arm can't reach the top shelf from here."),
        close=Reason("Too close for the door", "Too close: the door can't swing open."),
        left=Reason("Too far left", "Too far left: the arm can't see the right of the shelves."),
        right=Reason("Too far right", "Too far right: the door will block the arm."),
        turned=Reason("Turned away", "Turned away: the camera can't see in."),
    ),
)
START = Pose2D(-0.25, 1.15, 0.15)  # 2.1 m away, aimed past the fridge's left

# ---------------------------------------------------------------- the drawn kitchen (W = odom)


def box(x0, x1, y0, y1, z0, z1, colours):
    """A box's six faces: (polygon 4 x 3, outward normal, colour); colours (front -x, side, top)."""
    front, side, top = colours
    P = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
    faces = [
        ((0, 2, 3, 1), (-1, 0, 0), front),
        ((4, 5, 7, 6), (1, 0, 0), side),
        ((0, 1, 5, 4), (0, -1, 0), side),
        ((2, 6, 7, 3), (0, 1, 0), side),
        ((1, 3, 7, 5), (0, 0, 1), top),
        ((0, 4, 6, 2), (0, 0, -1), side),
    ]
    return [(P[list(i)], np.array(n, float), c) for i, n, c in faces]


def quad_x(x, y0, y1, z0, z1, colour):  # a quad facing -x at x
    return (
        np.array([[x, y0, z0], [x, y1, z0], [x, y1, z1], [x, y0, z1]]),
        np.array((-1.0, 0, 0)),
        colour,
    )


WALL = (222, 214, 196)  # stand-in scene
WALL_SIDE = (205, 197, 180)  # stand-in scene
FLOOR = (176, 168, 156)  # stand-in scene
GROUT = (150, 143, 132)  # stand-in scene
FRIDGE_C = ((232, 234, 236), (196, 199, 204), (215, 218, 222))
COUNTER = ((120, 96, 72), (98, 78, 58), (70, 70, 74))
UPPER = ((134, 108, 82), (110, 88, 66), (100, 80, 60))


def kitchen():
    walls = [
        quad_x(3.95, -6.0, 2.1, 0.0, 2.6, WALL),
        (
            np.array([[-3.0, 2.1, 0.0], [3.95, 2.1, 0.0], [3.95, 2.1, 2.6], [-3.0, 2.1, 2.6]]),
            np.array((0.0, -1.0, 0.0)),
            WALL_SIDE,
        ),
    ]
    items = []
    items += box(3.2, 3.9, -0.075, 0.675, 0.0, 1.8, FRIDGE_C)
    items += box(3.35, 3.95, -2.4, -0.12, 0.0, 0.88, COUNTER)
    items += box(3.33, 3.95, -2.42, -0.10, 0.88, 0.92, ((60, 60, 64),) * 3)  # stand-in scene
    items += box(3.6, 3.95, -2.4, -0.12, 1.45, 2.1, UPPER)
    items += box(3.35, 3.95, 0.8, 2.1, 0.0, 0.88, COUNTER)
    items += box(3.33, 3.95, 0.78, 2.1, 0.88, 0.92, ((60, 60, 64),) * 3)  # stand-in scene
    seam = (150, 153, 158)  # stand-in scene
    handle = (120, 124, 130)  # stand-in scene
    details = [
        quad_x(3.195, -0.07, 0.67, 1.19, 1.21, seam),  # the freezer door's edge
        quad_x(3.19, 0.58, 0.62, 1.30, 1.62, handle),
        quad_x(3.19, 0.58, 0.62, 0.55, 1.10, handle),
    ]
    return walls, items, details


WALLS, ITEMS, DETAILS = kitchen()


def segment(a, b, T, min_z=0.05):
    P = np.array([a, b], float) @ T[:3, :3].T + T[:3, 3]
    if P[0, 2] < min_z and P[1, 2] < min_z:
        return None
    for i in (0, 1):
        if P[i, 2] < min_z:
            j = 1 - i
            s = (min_z - P[j, 2]) / (P[i, 2] - P[j, 2])
            P[i] = P[j] + s * (P[i] - P[j])
    uv = P[:, :2] / P[:, 2:3] * (K[0, 0], K[1, 1]) + (K[0, 2], K[1, 2])
    return uv


def fill(img, uv, colour):
    pts = np.round(uv * 16).astype(np.int32).reshape(-1, 1, 2)
    cv2.fillPoly(img, [pts], colour, cv2.LINE_8, shift=4)  # no AA: a smaller GIF


def scene(pose: Pose2D) -> np.ndarray:
    """The scene camera's image of the kitchen with the chair at `pose` (RGB)."""
    T = camera_from_world(pose, T_BASE_OPT)
    cam = np.linalg.inv(T)[:3, 3]
    img = np.empty((H_IMG, W_IMG, 3), np.uint8)
    img[:] = WALL
    floor = np.array([[-6, -8, 0], [3.95, -8, 0], [3.95, 2.1, 0], [-6, 2.1, 0]], float)
    uv = project_polygon(floor, T, K, min_z=0.05)
    if uv is not None:
        fill(img, uv, FLOOR)
    for k in np.arange(-6.0, 4.0, 0.6):  # 60 cm tiles
        for a, b in (((k, -8, 0), (k, 2.1, 0)), ((-6, k, 0), (3.95, k, 0))):
            if b[0] > 3.95 or (a[1] > 2.1):
                continue
            s = segment(a, b, T)
            if s is not None:
                p = np.round(s * 16).astype(np.int32)
                cv2.line(img, tuple(p[0]), tuple(p[1]), GROUT, 1, cv2.LINE_8, shift=4)
    faces = []
    for P, n, c in WALLS + ITEMS + DETAILS:
        if float(n @ (P.mean(axis=0) - cam)) >= 0:
            continue  # facing away
        Pc = P @ T[:3, :3].T + T[:3, 3]
        faces.append((float(Pc[:, 2].mean()), P, n, c))
    walls = {id(w[0]) for w in WALLS}
    faces.sort(key=lambda f: (id(f[1]) not in walls, -f[0]))
    light = np.array([-0.5, 0.3, 0.8]) / np.linalg.norm([-0.5, 0.3, 0.8])
    for _, P, n, c in faces:
        uv = project_polygon(P, T, K, min_z=0.05)
        if uv is None or len(uv) < 3:
            continue
        shade = 0.82 + 0.18 * abs(float(n @ light))
        fill(img, uv, tuple(int(min(255, v * shade)) for v in c))
    return img


# ---------------------------------------------------------------- the driver


class Driver:
    """A person reading the band: the first step only. Turns on the spot while told to turn
    toward the spot, drives forward steering a little when the second step says to, slows near
    the spot. Pauses once, short of it, at `pause_at` m for `pause_s`."""

    def __init__(self, pause_at=0.40, pause_s=2.5):
        self.pause_at, self.pause_s = pause_at, pause_s
        self.paused = None  # when the pause began

    def __call__(self, p: Parking, t: float) -> tuple[float, float]:
        if p.state in (NO_POSE, SETTLING, PARKED) or not p.steps:
            return 0.0, 0.0
        if self.paused is None and p.state == NEAR and p.distance < self.pause_at:
            self.paused = t
        if self.paused is not None and t - self.paused < self.pause_s:
            return 0.0, 0.0
        s = p.steps[0]

        def turn(step, gain=1.8, lo=0.12, hi=0.8):
            sign = 1.0 if step.kind == TURN_LEFT else -1.0
            return sign * min(hi, max(lo, gain * step.amount))

        if s.kind in (TURN_LEFT, TURN_RIGHT):
            return 0.0, turn(s)
        if s.kind in (FORWARD, BACK):
            v = min(0.6, max(0.07, 0.7 * s.amount))
            w = 0.0
            if len(p.steps) > 1 and p.steps[1].kind in (TURN_LEFT, TURN_RIGHT):
                w = turn(p.steps[1], gain=0.8, lo=0.04, hi=0.2)
            return (v if s.kind == FORWARD else -v), w
        return 0.0, 0.0


def step_pose(pose: Pose2D, v: float, w: float, dt: float) -> Pose2D:
    """Differential drive about the drive axle (the footprint's centre)."""
    ref = Pose2D(*SPOT_FOOT.centre)
    p = pose * ref * Pose2D(v * dt, 0.0, w * dt)
    return p * ref.inverse()


SPOT_FOOT = ParkModel(SPOT, FRIDGE).footprint


# ---------------------------------------------------------------- the run


class Run:
    """The engine's side, offline: the chair's pose (from the driver), the ParkModel, and the
    overlay for each frame; after parking, the Start button and the hand-off to the task."""

    PARKED_HOLD_S = 1.25  # parked, waiting for the button
    HANDOFF_S = 0.75  # the task starts: the chip goes to the arm

    def __init__(self):
        self.model = ParkModel(SPOT, FRIDGE, task="look inside the fridge")
        self.driver = Driver()
        self.pose = START
        self.t = 0.0
        self.parked_at = None
        self.log = []
        self.last = None
        self.said = None

    def advance(self, t: float) -> None:
        dt = (t - self.t) / SUB
        for _ in range(SUB):
            self.t += dt
            p = self.model.update(self.pose, self.t)
            v, w = self.driver(p, self.t)
            self.pose = step_pose(self.pose, v, w, dt)
        self.last = self.model.update(self.pose, t)
        if self.last.say != self.said:
            self.said = self.last.say
            self.log.append((round(t, 2), self.last.sentence))
        if self.last.parked and self.parked_at is None:
            self.parked_at = t

    @property
    def done(self) -> bool:
        return self.parked_at is not None and self.t - self.parked_at > (
            self.PARKED_HOLD_S + self.HANDOFF_S
        )

    def overlay(self, t: float) -> Overlay:
        p = self.last
        if self.parked_at is not None and t - self.parked_at > self.PARKED_HOLD_S:
            g = guide_for(
                SHARED, Phase.hold_still("Starting: looking inside"), (0.0, 0.0), t, engine=ENGINE
            )
            return g.apply(Overlay(title="Look inside"))
        zone = floor_zone(self.model.goal, camera_from_world(self.pose, T_BASE_OPT), K)
        title = "Parked at the fridge" if p.parked else "Drive to the fridge"
        g = guide_for(ENABLED, Phase.driving(), None, t, engine=ENGINE)
        return g.apply(p.apply(Overlay(title=title), zone, button=BUTTON, panel_side=DOWN))

    def source(self):
        return scene(self.pose), False


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)

    run = Run()
    frames, states = [], []
    now = [0.0]
    with make_renderer(process=args.process) as renderer:
        feed = Feed(frames.append, aspect=1.0, height=720, renderer=renderer, clock=lambda: now[0])
        feed.set_overlay(run.overlay)
        i = 0
        while not run.done:
            now[0] = i / FPS
            run.advance(now[0])  # the chair moves, then the camera sees it from there
            feed.set_source(run.source())
            feed.tick()
            states.append((now[0], run.last.state, run.last.limit is not None, run.last.distance))
            i += 1
            if i > 60 * FPS:
                raise RuntimeError(f"the run did not park: {run.log}")

    def first(pred):
        return next(k for k, s in enumerate(states) if pred(s))

    picks = [
        first(lambda s: s[1] == FAR) + 2,  # aiming
        first(lambda s: s[1] == FAR and s[3] < 1.3),  # approaching, the zone on the floor
        first(lambda s: s[2]) + 1,  # stopped short: the limit
        first(lambda s: s[1] == PARKED) + 2,  # parked
    ]
    tiles = [cv2.resize(frames[k], (360, 360), interpolation=cv2.INTER_AREA) for k in picks]
    parked = first(lambda s: s[1] == PARKED) + 2
    made = [
        write_gif(frames, args.out / "drive.gif", fps=FPS, scale=0.5, palette=(picks[1], parked)),
        write_png(np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])]), args.out / "states.png"),
        write_png(frames[picks[1]], args.out / "drive_to_spot.png"),
    ]
    print(f"{len(frames)} frames ({len(frames) / FPS:.1f} s)")
    print("panel:\n" + "\n".join(f"  {t:5.2f}  {s}" for t, s in run.log))
    off = run.model.update(run.pose, run.t).offset
    print(
        f"parked {off.ahead * 100:+.1f} cm ahead, {off.left * 100:+.1f} cm left, "
        f"{math.degrees(off.yaw):+.1f} deg"
    )
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
