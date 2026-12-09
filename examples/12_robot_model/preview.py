"""Example 12, offline: what the robot thinks. The world model the arm plans around (the fridge's
collision boxes as fridge_peering_mode sends them to cuRobo, and the items) drawn over a drawn
wrist camera image, with the front the camera measured, the distance between the two, and the top
view a panel button opens. Into examples/12_robot_model/out/:

    robot_model.gif  the run, 4 fps, half size, RammpUI's panel sketched under the frame: the
                     camera settles on the fridge with the model on it (fits, 0.01 m); a run whose
                     model is 0.31 m toward the robot (the measured front stays put, the gap shows,
                     the pill reads it); Top view pressed: the inset; Hide top view: gone
    robot_model.png  the biased model with the top view open, 720 x 720

    uv run --python 3.10 --with-editable . python examples/12_robot_model/preview.py
        [--process] [--out DIR]

No ROS. The scene is 3D: the fridge and its cabinet are fridge_peering_mode's own obstacle boxes
(obstacles.fridge_boxes, copied below with its parameters) built on the measured front, the shelf
and items are boxes, and the image is those boxes rendered through the wrist camera (pinhole K,
z-buffered, flat shaded). The model is projected through the same camera, so where it fits it
lies exactly on the drawn edges.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Overlay, make_renderer
from ramms_ui_tools.boxes import box3d_corners
from ramms_ui_tools.canvas import Canvas
from ramms_ui_tools.place import look_at
from ramms_ui_tools.preview import write_gif, write_png
from ramms_ui_tools.style import (
    ACCENT_PRESSED,
    DANGER,
    ITEM_BLUE,
    PANEL_NAVY,
    ROLE_SELECTED,
    TEXT_LABEL,
    TEXT_SECONDARY,
    WHITE,
)
from ramms_ui_tools.world import (
    ITEM,
    SELECTED,
    Cuboid,
    Front,
    Scene,
    Target,
    cuboids_from_obstacles,
)

OUT = Path(__file__).resolve().parent / "out"
FPS = 4.0
W_IMG, H_IMG = 640, 400  # the wrist camera's colour stream (shelf_view.md: 77.5 x 53.3 deg)
K = np.array([[399.0, 0.0, 320.0], [0.0, 399.0, 200.0], [0.0, 0.0, 1.0]])
SQ = {"aspect": 1.0, "height": 720}
TITLE = "What the robot sees"
HINTS = ("< > item", "hold at an end to exit")  # the shelf view's, while choosing
BIAS_M = 0.31  # odom3d's front, toward the robot (12-08 chair runs: 0.29 to 0.42 m)
TOP_ON = {"button_id": "top_view", "label": "Top view"}
TOP_OFF = {"button_id": "top_view", "label": "Hide top view"}

# ---------------------------------------------------------------- the fridge (S = arm_mount)

# fridge_peering_mode node.py's defaults (demo-twin's ws11-fridge cabinet, the ARCTIC CHEF)
CFG = {
    "obstacle_body_depth_m": 0.3683,
    "obstacle_wall_m": 0.04,
    "obstacle_cabinet_gap_m": 0.0318,
    "obstacle_cabinet_wall_m": 0.0476,
    "obstacle_cabinet_top_m": 0.06,
    "obstacle_cabinet_front_m": 0.0545,
    "door_hinge_side": "left",
    "door_open_deg": 95.0,
    "door_width_m": 0.4477,
    "door_depth_m": 0.10668,
    "door_slab_m": 0.0445,
    "door_pin_behind_face_m": 0.019,
}
FRIDGE_W, FRIDGE_H = 0.4477, 0.8262  # fridge_width_m, fridge_height_m


def front_dict(origin, normal=(1.0, 0.0, 0.0)) -> dict:
    """A front as front_measure.front_dict gives it: R the plane detector's axes (x right, y down,
    z the normal), level."""
    n = np.asarray(normal, float)
    down = np.array([0.0, 0.0, -1.0])
    R = np.column_stack([np.cross(down, n), down, n])
    return {
        "origin": np.asarray(origin, float),
        "R": R,
        "normal": n,
        "width": FRIDGE_W,
        "height": FRIDGE_H,
    }


# ---- copied from fridge_peering_mode obstacles.py (feature/11-shelf-view-grabsync 185af02):
# the boxes the engine sends self.arm.set_obstacles, in its dict form


def rpy_deg(R):
    pitch = math.asin(max(-1.0, min(1.0, -float(R[2, 0]))))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(float(R[2, 1]), float(R[2, 2]))
        yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
    else:
        roll, yaw = 0.0, math.atan2(-float(R[0, 1]), float(R[1, 1]))
    return [round(math.degrees(a), 4) for a in (roll, pitch, yaw)]


def _box(name, centre, R, dims):
    return {
        "name": "fridge_peering_" + name,
        "position": [round(float(x), 5) for x in centre],
        "rpy_deg": rpy_deg(R),
        "dims": [round(float(d), 5) for d in dims],
    }


def front_axes(front):
    n = np.asarray(front["normal"], dtype=float)
    up = -np.asarray(front["R"], dtype=float)[:, 1]
    up = up - float(up @ n) * n
    up /= np.linalg.norm(up)
    return n, np.cross(up, n), up


def fridge_boxes(front, cfg) -> list:
    n, a, up = front_axes(front)
    o = np.asarray(front["origin"], dtype=float)
    hw, hh = float(front["width"]) / 2.0, float(front["height"]) / 2.0
    depth, wall = float(cfg["obstacle_body_depth_m"]), float(cfg["obstacle_wall_m"])
    gap, cw = float(cfg["obstacle_cabinet_gap_m"]), float(cfg["obstacle_cabinet_wall_m"])
    top, proud = float(cfg["obstacle_cabinet_top_m"]), float(cfg["obstacle_cabinet_front_m"])
    out_a = hw + gap + cw
    B = np.column_stack([n, a, up])

    def slab(name, n0, n1, a0, a1, z0, z1):
        centre = o + n * (n0 + n1) / 2 + a * (a0 + a1) / 2 + up * (z0 + z1) / 2
        return _box(name, centre, B, (n1 - n0, a1 - a0, z1 - z0))

    out = [
        slab("left_wall", 0.0, depth, hw - wall, hw, -hh, hh),
        slab("right_wall", 0.0, depth, -hw, -hw + wall, -hh, hh),
        slab("top", 0.0, depth, -hw, hw, hh - wall, hh),
        slab("bottom", 0.0, depth, -hw, hw, -hh, -hh + wall),
        slab("back", depth - wall, depth, -hw, hw, -hh, hh),
        slab("cabinet_left", -proud, depth, hw + gap, out_a, -hh - cw, hh + top + cw),
        slab("cabinet_right", -proud, depth, -out_a, -hw - gap, -hh - cw, hh + top + cw),
        slab("cabinet_top", -proud, depth, -out_a, out_a, hh + top, hh + top + cw),
        slab("cabinet_floor", -proud, depth, -out_a, out_a, -hh - cw, -hh),
    ]
    return out + door_boxes(front, cfg)


def door_boxes(front, cfg) -> list:
    n, a, up = front_axes(front)
    o = np.asarray(front["origin"], dtype=float)
    hw, hh = float(front["width"]) / 2.0, float(front["height"]) / 2.0
    s = 1.0 if cfg["door_hinge_side"] == "left" else -1.0
    width, thick = float(cfg["door_width_m"]), float(cfg["door_depth_m"])
    face = float(cfg["door_slab_m"]) - float(cfg["door_pin_behind_face_m"])
    pin = o + s * hw * a - face * n
    th = math.radians(float(cfg["door_open_deg"]))
    along = math.cos(th) * (-s * a) + math.sin(th) * (-n)
    inward = math.cos(th) * n + math.sin(th) * (-s * a)
    pin_in = float(cfg["door_pin_behind_face_m"])
    centre = pin + along * width / 2 + inward * (thick / 2 - pin_in)
    B = np.column_stack([inward, np.cross(up, inward), up])
    return [_box("door", centre, B, (thick, width, 2.0 * hh))]


# ---- the stand-in fridge: where it really is, its shelf and the items

FRONT = front_dict((0.80, 0.0, 0.05))  # the measured front: the truth in this scene
SHELF = Cuboid("shelf", (0.97, 0.0, 0.045), (0.33, 0.367, 0.012))
# key, centre, size (m, S): what the wrist camera measured (items.py: SAM 3 masks + depth)
ITEMS = (
    ("food container", (0.95, 0.085, 0.098), (0.11, 0.15, 0.094)),
    ("can", (0.93, -0.035, 0.112), (0.066, 0.066, 0.122)),
    ("cup", (1.0, -0.13, 0.096), (0.08, 0.08, 0.09)),
    ("bottle", (0.95, 0.02, -0.235), (0.09, 0.09, 0.2)),
)
CHOSEN = "can"

# what the camera image shows: a colour per box (camera colours, not the UI's)
WOOD = (176, 138, 92)  # stand-in scene
LINER = (226, 230, 234)  # stand-in scene
DOOR_C = (214, 219, 224)  # stand-in scene
GLASS = (172, 186, 194)  # stand-in scene
ROOM = (148, 140, 128)  # stand-in scene
FLOOR_C = (108, 100, 92)  # stand-in scene
ITEM_C = {
    "food container": (214, 112, 58),  # stand-in scene
    "can": (176, 36, 44),  # stand-in scene
    "cup": (70, 140, 200),  # stand-in scene
    "bottle": (96, 168, 92),  # stand-in scene
}

# the chair and its user: gen_1_5's cuRobo layers (rammp-deployments 727a51c, december_2026/
# config/robots/gen_1_5/curobo/layer_mebot_{seat,person}.yaml, as fridge_peering_mode's chair/),
# in arm_mount, unpadded
SEAT = {
    "obstacles": [
        {"name": "armrest", "position": [-0.327, -0.0075, 0.333], "dims": [0.3302, 0.0652, 0.0002]},
        {"name": "backrest", "position": [-0.5, -0.285, 0.27], "dims": [0.1402, 0.5302, 0.4402]},
        {"name": "scan_02", "position": [-0.125, -0.56, 0.255], "dims": [0.6102, 0.1002, 0.0702]},
        {"name": "scan_06", "position": [-0.015, -0.58, 0.32], "dims": [0.1502, 0.1202, 0.1202]},
        {"name": "scan_07", "position": [0.165, -0.58, 0.35], "dims": [0.0902, 0.1202, 0.1202]},
        {"name": "scan_09", "position": [0.195, -0.245, -0.43], "dims": [0.0502, 0.4102, 0.0402]},
        {
            "name": "under_0",
            "position": [-0.53635, -0.285, -0.225],
            "dims": [0.8675, 0.6502, 0.5702],
        },
        {
            "name": "under_1",
            "position": [-0.00625, -0.3726, -0.225],
            "dims": [0.1927, 0.475, 0.5702],
        },
        {
            "name": "under_2",
            "position": [-0.00625, -0.0475, -0.29445],
            "dims": [0.1927, 0.1752, 0.4313],
        },
    ]
}
PERSON = {
    "obstacles": [
        {"name": "hips", "position": [-0.319, -0.35075, 0.2774], "dims": [0.2318, 0.4827, 0.0804]},
        {"name": "lap", "position": [0.0127, -0.35075, 0.2774], "dims": [0.432, 0.3557, 0.0804]},
        {
            "name": "legs",
            "position": [-0.08725, -0.35075, -0.14175],
            "dims": [0.6953, 0.3557, 0.7581],
        },
        {
            "name": "torso",
            "position": [-0.319, -0.35075, 0.70485],
            "dims": [0.2318, 0.4827, 0.7749],
        },
    ]
}

# the wrist camera at the look-at (a stand-in pose: the arm up and back over its base, the camera
# looking down into the fridge from 0.9 m, so the whole front is in view) and its joints up to it
EYE = np.array([-0.08, 0.06, 0.33])
LOOK = np.array([0.95, 0.0, 0.05])
ARM = (
    (0.0, 0.0, 0.0),
    (0.0, 0.0, 0.24),
    (-0.02, 0.1, 0.5),
    (-0.12, 0.15, 0.44),
    (-0.1, 0.09, 0.37),
)


def camera(look=LOOK) -> np.ndarray:
    """T_cam_S of the wrist camera at EYE looking at `look`."""
    return np.linalg.inv(look_at(EYE, look))


# ---------------------------------------------------------------- the camera image

_FACES = (  # a box's faces by corner index (4i + 2j + k: the signs along its x, y, z), outward
    ((0, 1, 3, 2), 0, -1.0),
    ((4, 6, 7, 5), 0, 1.0),
    ((0, 4, 5, 1), 1, -1.0),
    ((2, 3, 7, 6), 1, 1.0),
    ((0, 2, 6, 4), 2, -1.0),
    ((1, 5, 7, 3), 2, 1.0),
)


def _clip(P, min_z=0.03):
    """A polygon (camera frame) cut at z = min_z (Sutherland-Hodgman)."""
    out = []
    for i in range(len(P)):
        p, q = P[i], P[(i + 1) % len(P)]
        if p[2] >= min_z:
            out.append(p)
        if (p[2] >= min_z) != (q[2] >= min_z):
            out.append(p + (min_z - p[2]) / (q[2] - p[2]) * (q - p))
    return np.array(out)


def scene_boxes(front):
    """(corners 8 x 3, R, colour) of everything the camera sees."""
    out = []
    for c in cuboids_from_obstacles(fridge_boxes(front, CFG), prefix="fridge_peering_"):
        colour = WOOD if c.key.startswith("cabinet") else DOOR_C if c.key == "door" else LINER
        out.append((c.corners(), np.asarray(c.R) if c.R else np.eye(3), colour))
    out.append((SHELF.corners(), np.eye(3), GLASS))
    for key, centre, size in ITEMS:
        out.append((box3d_corners(centre, size), np.eye(3), ITEM_C[key]))
    out.append((box3d_corners((0.6, 0.0, -0.53), (3.0, 3.0, 0.06)), np.eye(3), FLOOR_C))
    out.append((box3d_corners((1.45, 0.0, 0.4), (0.1, 3.0, 2.0)), np.eye(3), ROOM))
    return out


def render_scene(T_cam_S, front=FRONT) -> np.ndarray:
    """The wrist camera's image of the scene (RGB): every box face z-buffered, flat shaded by how
    squarely it faces the camera, the fridge's inside lit."""
    img = np.empty((H_IMG, W_IMG, 3), np.uint8)
    img[:] = ROOM
    zbuf = np.full((H_IMG, W_IMG), np.inf)
    R, t = T_cam_S[:3, :3], T_cam_S[:3, 3]
    eye = -R.T @ t
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    for C, Rb, colour in scene_boxes(front):
        for idx, axis, sign in _FACES:
            n_S = Rb[:, axis] * sign
            P = C[list(idx)]
            if float(n_S @ (P.mean(axis=0) - eye)) >= 0:
                continue  # facing away
            Pc = _clip(P @ R.T + t)
            if len(Pc) < 3:
                continue
            uv = np.column_stack([fx * Pc[:, 0] / Pc[:, 2] + cx, fy * Pc[:, 1] / Pc[:, 2] + cy])
            x0, y0 = np.floor(uv.min(axis=0)).astype(int)
            x1, y1 = np.ceil(uv.max(axis=0)).astype(int) + 1
            x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, W_IMG), min(y1, H_IMG)
            if x1 <= x0 or y1 <= y0:
                continue
            mask = np.zeros((y1 - y0, x1 - x0), np.uint8)
            pts = np.round((uv - (x0, y0)) * 16).astype(np.int32).reshape(-1, 1, 2)
            cv2.fillPoly(mask, [pts], 1, cv2.LINE_8, shift=4)
            n_c = R @ n_S
            d = float(n_c @ Pc[0])
            u, v = np.meshgrid(np.arange(x0, x1) + 0.5, np.arange(y0, y1) + 0.5)
            denom = n_c[0] * (u - cx) / fx + n_c[1] * (v - cy) / fy + n_c[2]
            with np.errstate(divide="ignore", invalid="ignore"):
                z = d / denom
            sub = zbuf[y0:y1, x0:x1]
            hit = (mask > 0) & (z > 0) & (z < sub)
            view = (eye - P.mean(axis=0)) / np.linalg.norm(eye - P.mean(axis=0))
            shade = 0.62 + 0.38 * abs(float(n_S @ view))
            if n_S[2] < -0.5:
                shade *= 0.9  # the undersides: a little darker
            sub[hit] = z[hit]
            img[y0:y1, x0:x1][hit] = np.clip(np.array(colour) * shade, 0, 255).astype(np.uint8)
    return img


# ---------------------------------------------------------------- the model

MEASURED = Front.of(FRONT)


def model(bias_m: float, slip=(0.0, 0.0)) -> Scene:
    """The scene as the engine knows it: the fridge's boxes built on a front `bias_m` toward the
    robot from the real one (and `slip` (along, left) m besides), the items where the wrist camera
    measured them, the measured front, the chair, the user, the arm, the grab."""
    n = np.asarray(MEASURED.normal)
    left = -np.asarray(MEASURED.right)
    shift = -n * (bias_m + slip[0]) + left * slip[1]
    f = dict(FRONT, origin=np.asarray(FRONT["origin"]) + shift)
    fixed = cuboids_from_obstacles(fridge_boxes(f, CFG), prefix="fridge_peering_")
    items = tuple(Cuboid(k, c, s, kind=SELECTED if k == CHOSEN else ITEM) for k, c, s in ITEMS)
    chosen = next(c for c in items if c.kind == SELECTED)
    return Scene(
        cuboids=fixed + items,
        model_front=Front.of(f),
        measured_front=MEASURED,
        chair=cuboids_from_obstacles(SEAT),
        keep_out=cuboids_from_obstacles(PERSON),
        arm=ARM + (tuple(EYE),),
        target=Target(chosen.center, (1.0, 0.0, 0.0)),
    )


# ---------------------------------------------------------------- RammpUI's panel (a sketch)

PANEL_H = 110


def panel(button: dict, pressed: bool) -> np.ndarray:
    """A sketch of RammpUI's button panel under the camera panel: the engine's toggle and Stop.
    Not drawn by the engine (RunUI.send puts the buttons there); here so the GIF shows the press."""
    img = np.empty((PANEL_H, 720, 3), np.uint8)
    img[:] = PANEL_NAVY
    c = Canvas(img, False)
    px = TEXT_LABEL + 4  # px at 720: the strip is 720 wide, so no scaling (c.px scales by height)
    for label, x, fill, wide in (
        (button["label"], 40, ACCENT_PRESSED if pressed else ITEM_BLUE, 360),
        ("Stop", 440, DANGER, 240),
    ):
        y0, y1 = 22, PANEL_H - 22
        c.round_rect(x, y0, x + wide, y1, 22, fill)
        if pressed and label == button["label"]:
            c.round_rect(x - 4, y0 - 4, x + wide + 4, y1 + 4, 26, WHITE, 3)
        tw, th = c.text_size(label, px)
        c.text(label, x + (wide - tw) / 2, (y0 + y1 - th) / 2, px, WHITE)
    return img


# ---------------------------------------------------------------- the run


def script():
    """(look target, bias, top view, panel button, pressed) per frame."""
    frames = []
    settle = [LOOK + np.array([0.0, 0.22, 0.12]) * (1.0 - s) ** 2 for s in np.linspace(0, 1, 6)]
    for look in settle:  # the look-at's last moments: the model stays on the fridge
        frames.append((look, 0.0, False, TOP_ON, False))
    frames += [(LOOK, 0.0, False, TOP_ON, False)] * 8  # fits
    frames += [(LOOK, BIAS_M, False, TOP_ON, False)] * 12  # another run: the model 0.31 m off
    frames += [(LOOK, BIAS_M, False, TOP_ON, True)] * 2  # Top view pressed
    frames += [(LOOK, BIAS_M, True, TOP_OFF, False)] * 14
    frames += [(LOOK, BIAS_M, True, TOP_OFF, True)] * 2  # Hide top view pressed
    frames += [(LOOK, BIAS_M, False, TOP_ON, False)] * 6
    return frames


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    args = ap.parse_args(argv)
    scenes = {0.0: model(0.0, slip=(0.008, 0.004)), BIAS_M: model(BIAS_M)}
    images = {}
    frames, png = [], None
    with make_renderer(process=args.process) as renderer:
        for look, bias, top, button, pressed in script():
            key = tuple(np.round(look, 4))
            T = camera(look)
            if key not in images:
                images[key] = render_scene(T)
            layers = scenes[bias].layers(T, K, (W_IMG, H_IMG), top_view=top)
            ov = Overlay(title=TITLE, hints=HINTS, layers=layers)
            frame = renderer.render(images[key], ov, bgr=False, **SQ)
            if top and bias and png is None:
                png = frame
            frames.append(np.vstack([frame, panel(button, pressed)]))
    gap = scenes[BIAS_M].gap()
    print(
        f"biased model: {gap.toward_robot:+.3f} m toward the robot, {gap.left:+.3f} m left, "
        f"{gap.up:+.3f} m up: {gap.distance:.2f} m"
    )
    print(f"fitted model: {scenes[0.0].gap().distance:.3f} m")
    i_off = next(k for k, f in enumerate(script()) if f[1] and f[2])
    made = [
        write_gif(
            frames,
            args.out / "robot_model.gif",
            fps=FPS,
            scale=0.5,
            palette=(6, i_off),
            keep=(ROLE_SELECTED, ITEM_BLUE, ACCENT_PRESSED, DANGER, WHITE, TEXT_SECONDARY),
        ),
        write_png(png, args.out / "robot_model.png"),
    ]
    print(f"{len(frames)} frames ({len(frames) / FPS:.1f} s)")
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
