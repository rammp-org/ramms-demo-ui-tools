"""Example 04, offline: bounding boxes on the overlay feed, rendered on preview.stand_in seen by a
synthetic moving camera, into examples/04_bounding_boxes/out/:

    moving.gif        5 s: the camera pans and approaches; every frame the boxes are reprojected
                      from fixed 3D boxes with the camera's pose at that frame's stamp; the
                      selection moves, the others dim, the selected one shows its 3D wireframe,
                      and an edge arrow points at it while it is out of view
    boxes.png         one full-size (720 x 720) frame of it
    latency.gif       a faster sweep, three ways: one detection held as 2D boxes / reprojected
                      with the latest pose / reprojected with the pose at the frame's stamp
    crowded.png       16 objects: render()'s old label placement (left) and boxes.Boxes (right)
    before_after.gif  example 00's frame, the old placement and the new, at 1 fps

    uv run --python 3.10 --with-editable . python examples/04_bounding_boxes/preview.py [--process]

The scene: the stand-in image (its objects painted out) is the back wall of a shelf 1 m in front
of the camera's start pose; the objects are shaded cuboids standing in front of it. S, the fixed
frame, is the camera's optical frame at the start (x right, y down, z forward). No ROS.
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Overlay, make_renderer, style
from ramms_ui_tools.boxes import (
    Box3D,
    Boxes,
    BoxFollow,
    Item,
    box3d_corners,
    cuboid_edges,
    draw_items,
    overlaps,
    reproject,
)
from ramms_ui_tools.canvas import Canvas
from ramms_ui_tools.pan import crop as pan_crop
from ramms_ui_tools.preview import stand_in, write_gif, write_png
from ramms_ui_tools.render import Z_BOXES, layout_for

OUT = Path(__file__).resolve().parent / "out"
W, H = 640, 360  # the camera image
FX = 420.0  # focal length, px: a 75 deg horizontal field of view, like a wrist camera
K = np.array([[FX, 0.0, W / 2], [0.0, FX, H / 2], [0.0, 0.0, 1.0]])
WALL_Z = 1.0  # the back wall's distance from the start pose, m
DEPTH = 0.14  # an object's depth, m
LATENCY_S = 0.15  # a frame's age when drawn (the twin's wrist frames: 158 ms median)
FPS = 6.0  # the previews' rate (the robot's feed runs at 24 Hz)
SQ = {"aspect": 1.0, "height": 720}
HINTS = ("< > item", "hold > to exit")
WALL_RGB = (70, 74, 82)  # stand_in's back wall
ROOM_RGB = (34, 36, 42)  # beyond the stand-in

# ---------------------------------------------------------------- the scene


@dataclass(frozen=True)
class Thing:
    box: Box3D
    rgb: tuple


def thing(key, label, xyxy, rgb, near=WALL_Z - DEPTH, depth=DEPTH) -> Thing:
    """An object whose near face covers `xyxy` (px of the start image) at `near` m."""
    x0, y0, x1, y1 = ((v - c) * near / FX for v, c in zip(xyxy, (W / 2, H / 2) * 2, strict=True))
    centre = ((x0 + x1) / 2, (y0 + y1) / 2, near + depth / 2)
    return Thing(Box3D(key, centre, (x1 - x0, y1 - y0, depth), label=label), rgb)


def shelf_things() -> list[Thing]:
    """stand_in's six objects, as boxes in 3D."""
    _, boxes = stand_in(W, H)
    rgbs = ((200, 90, 60), (60, 140, 200), (90, 180, 90), (220, 220, 220), (180, 120, 200))
    rgbs += ((230, 190, 80),)
    out = []
    for i, ((xyxy, label), rgb) in enumerate(zip(boxes, rgbs, strict=True)):
        out.append(thing(f"{label.replace(' ', '_')}_{i}", label, xyxy, rgb))
    return out


def crowded_things() -> list[Thing]:
    """The shelf's six and ten more, some in front of others: a full fridge."""
    near = WALL_Z - 0.32  # a front row
    more = [
        ("yoghurt", (168, 170, 205, 228), (240, 240, 210), near + 0.12),
        ("milk", (262, 96, 300, 228), (235, 235, 240), WALL_Z - DEPTH),
        ("butter", (412, 196, 446, 228), (250, 220, 120), near + 0.1),
        ("jam", (520, 168, 560, 228), (170, 40, 60), WALL_Z - DEPTH),
        ("egg box", (40, 296, 128, 340), (210, 190, 150), near),
        ("cheese", (236, 300, 300, 340), (245, 200, 70), near),
        ("ketchup", (300, 230, 330, 340), (200, 40, 40), near + 0.05),
        ("orange juice", (480, 250, 540, 340), (250, 150, 40), WALL_Z - DEPTH),
        ("apple", (350, 306, 384, 340), (120, 190, 60), near),
        ("lettuce", (548, 280, 612, 340), (110, 170, 90), near + 0.04),
    ]
    out = shelf_things()
    for i, (label, xyxy, rgb, z) in enumerate(more):
        out.append(thing(f"{label.replace(' ', '_')}_x{i}", label, xyxy, rgb, z, 0.1))
    return out


def backdrop() -> tuple[np.ndarray, np.ndarray]:
    """(the stand-in at 2x with its objects painted out, its 4 corners in S)."""
    tex, boxes = stand_in(2 * W, 2 * H)
    for (x0, y0, x1, y1), _ in boxes:
        cv2.rectangle(tex, (int(x0) - 5, int(y0) - 5), (int(x1) + 5, int(y1) + 5), WALL_RGB, -1)
    corners = np.array([(0, 0), (2 * W, 0), (2 * W, 2 * H), (0, 2 * H)], np.float64) / 2
    pts = np.column_stack([(corners - (W / 2, H / 2)) * WALL_Z / FX, np.full(4, WALL_Z)])
    return tex, pts


# a cuboid's faces (corner indices round each, as box3d_corners orders them) and their normals
FACES = (
    ((0, 1, 3, 2), (-1, 0, 0), 0.72),
    ((4, 5, 7, 6), (1, 0, 0), 0.72),
    ((0, 1, 5, 4), (0, -1, 0), 1.18),  # the top (y is down)
    ((2, 3, 7, 6), (0, 1, 0), 0.55),
    ((0, 2, 6, 4), (0, 0, -1), 1.0),  # the front
    ((1, 3, 7, 5), (0, 0, 1), 0.5),
)


def pose(t: float, period: float = 5.0) -> np.ndarray:
    """T_cam_S at time t: the wrist camera panning right then left (yaw +-13 deg, shifting
    +-0.12 m) while it moves in 0.22 m and back, like an arm turning to look along a shelf."""
    u = 2 * math.pi * t / period
    yaw = math.radians(13.0) * math.sin(u)
    pitch = math.radians(3.0) * math.sin(2 * u)
    p = np.array([0.12 * math.sin(u), -0.02 * math.sin(2 * u), 0.22 * (1 - math.cos(u)) / 2])
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    R = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @ np.array(
        [[1, 0, 0], [0, cp, -sp], [0, sp, cp]]
    )  # the camera's axes in S
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R.T, -R.T @ p
    return T


def camera_image(T: np.ndarray, things, tex, wall) -> tuple[np.ndarray, np.ndarray]:
    """(RGB image, object index per pixel or -1) of the scene seen with T_cam_S T."""
    Pw = wall @ T[:3, :3].T + T[:3, 3]
    dst = np.column_stack([FX * Pw[:, 0] / Pw[:, 2] + W / 2, FX * Pw[:, 1] / Pw[:, 2] + H / 2])
    src = np.array([(0, 0), (tex.shape[1], 0), (tex.shape[1], tex.shape[0]), (0, tex.shape[0])])
    Hm = cv2.getPerspectiveTransform(src.astype(np.float32), dst.astype(np.float32))
    img = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_LINEAR, borderValue=ROOM_RGB)
    ids = np.full((H, W), -1, np.int16)
    order = []
    for i, th in enumerate(things):
        P = box3d_corners(th.box.center, th.box.size) @ T[:3, :3].T + T[:3, 3]
        order.append((float(P[:, 2].mean()), i, P))
    for _, i, P in sorted(order, reverse=True):  # far first
        uv = np.column_stack([FX * P[:, 0] / P[:, 2] + W / 2, FX * P[:, 1] / P[:, 2] + H / 2])
        faces = []
        for idx, n, shade in FACES:
            n_cam = T[:3, :3] @ np.asarray(n, np.float64)
            if float(n_cam @ P[list(idx)].mean(axis=0)) < 0:  # facing the camera
                faces.append((float(P[list(idx), 2].mean()), idx, shade))
        for _, idx, shade in sorted(faces, reverse=True):
            poly = np.round(uv[list(idx)] * 16).astype(np.int32)  # 4 bits of subpixel
            rgb = tuple(int(min(255, c * shade)) for c in things[i].rgb)
            cv2.fillConvexPoly(img, poly, rgb, cv2.LINE_AA, shift=4)
            cv2.polylines(img, [poly], True, tuple(int(c * 0.5) for c in rgb), 1, cv2.LINE_AA, 4)
            cv2.fillConvexPoly(ids, poly, int(i), cv2.LINE_8, shift=4)
    return img, ids


# ---------------------------------------------------------------- the old placement


@dataclass(frozen=True)
class OldBoxes:
    """A layer: boxes drawn one by one with Canvas.box, as render() drew them before boxes.py
    (each label above its box or inside its top, whatever is already there)."""

    boxes: tuple = ()  # ((xyxy, label, selected), ...)
    z: float = Z_BOXES

    def draw(self, canvas, layout) -> None:
        for xyxy, label, sel in sorted(self.boxes, key=lambda b: b[2]):
            canvas.box(layout.box_to_frame(xyxy), label, sel, layout)


def old_pills(boxes, layout) -> list:
    """The label pills OldBoxes draws, recorded (to count its overlaps)."""
    c = Canvas(np.zeros((layout.height, layout.width, 3), np.uint8), False)
    got = []
    real = c.pill
    c.pill = lambda *a, **kw: got.append(real(*a, **kw)) or got[-1]
    OldBoxes(boxes).draw(c, layout)
    return got


def new_pills(items, layout, **kw) -> list:
    c = Canvas(np.zeros((layout.height, layout.width, 3), np.uint8), False)
    return draw_items(c, layout, items, **kw)


# ---------------------------------------------------------------- the previews


def selected_at(t: float, keys) -> str:
    """The selection through moving.gif: the food container on the left while the camera turns
    right (it goes out of view: the edge arrow), then the cup on the right, then the bowl."""
    return keys[0] if t < 2.4 else keys[3] if t < 3.8 else keys[4]


def items_on(things, T, selected, follow=None, now=0.0, wire=True) -> tuple[Item, ...]:
    """The Items for a frame taken with T_cam_S T: every 3D box reprojected (then smoothed)."""
    boxes = reproject([th.box for th in things], T, K)
    if follow is not None:
        boxes = follow.at(boxes, now)
    out = []
    for th in things:
        b = boxes.get(th.box.key)
        if b is None:
            continue
        sel = th.box.key == selected
        edges = cuboid_edges(th.box.center, th.box.size, th.box.R, T, K) if sel and wire else ()
        out.append(Item(b, th.box.label, sel, wire=edges, key=th.box.key))
    return tuple(out)


def moving(renderer, things, tex, wall, seconds=5.0):
    """The frames of moving.gif: reprojected boxes on the moving camera."""
    keys = [th.box.key for th in things]
    follow = BoxFollow(tau=0.04, deadband=1.0)
    frames, still = [], None
    for i in range(int(seconds * FPS)):
        t = i / FPS
        stamp = t - LATENCY_S  # the frame drawn now was taken this long ago
        T = pose(stamp)  # the pose at ITS stamp
        img, _ = camera_image(T, things, tex, wall)
        sel = selected_at(t, keys)
        items = items_on(things, T, sel, follow, t)
        ov = Overlay(title="Pick an item", hints=HINTS, layers=(Boxes(items),))
        frames.append(renderer.render(img, ov, bgr=False, **SQ))
        if abs(t - 4.5) < 0.5 / FPS:
            still = frames[-1]
    return frames, still


def latency(renderer, things, tex, wall, period=2.5):
    """The frames of latency.gif: three panels side by side, each a 720 px frame scaled down. The
    camera sweeps twice as fast as in moving.gif: the error grows with the camera's speed."""
    T0 = pose(-LATENCY_S, period)
    held = items_on(things, T0, None, wire=False)  # one detection on the first frame, held
    frames, err = [], {"Detected once": 0.0, "Latest pose": 0.0}
    for i in range(int(period * FPS)):
        t = i / FPS
        T_frame = pose(t - LATENCY_S, period)  # the pose the frame drawn now was taken at
        img, _ = camera_image(T_frame, things, tex, wall)
        right = items_on(things, T_frame, None, wire=False)
        panels = []
        for title, items in (
            ("Detected once", held),
            ("Latest pose", items_on(things, pose(t, period), None, wire=False)),
            ("Pose at stamp", right),
        ):
            if title in err:  # the worst box centre's distance from where it should be, px
                for a, b in zip(items, right, strict=True):
                    d = np.subtract(a.xyxy, b.xyxy)
                    err[title] = max(err[title], float(np.hypot(d[0] + d[2], d[1] + d[3]) / 2))
            ov = Overlay(title=title, info_band=0, layers=(Boxes(items),))
            panels.append(renderer.render(img, ov, bgr=False, **SQ))
        frames.append(np.hstack(panels))
    return frames, err


def crowded(renderer, tex, wall):
    """crowded.png: the old placement and boxes.Boxes on 16 objects, one selected (with its
    mask outline from the visible pixels, as SAM 3 would give it), and the overlap counts."""
    things = crowded_things()
    T = pose(0.0)
    img, ids = camera_image(T, things, tex, wall)
    sel = next(th.box.key for th in things if th.box.label == "can")
    items = list(items_on(things, T, sel, wire=False))
    for k, it in enumerate(items):
        if it.selected:
            i = next(j for j, th in enumerate(things) if th.box.key == it.key)
            items[k] = Item(it.xyxy, it.label, True, 0.93, ids == i, key=it.key)
        else:
            score = 0.55 + 0.4 * ((k * 37) % 10) / 10
            items[k] = Item(it.xyxy, it.label, False, score, key=it.key)
    items = tuple(items)
    old = tuple((it.xyxy, it.label, it.selected) for it in items)
    before = Overlay(title="Before: one by one", hints=HINTS, layers=(OldBoxes(old),))
    after = Overlay(
        title="After: placed together",
        hints=HINTS,
        layers=(Boxes(items, outline="auto", scores=True),),
    )
    a = renderer.render(img, before, bgr=False, **SQ)
    b = renderer.render(img, after, bgr=False, **SQ)
    lay = layout_for(img.shape, after, **SQ)
    olds = old_pills(old, lay)
    news = new_pills(items, lay, outline="auto", scores=True)
    stats = (len(overlaps(olds)), len(overlaps(news)), sum(p is None for p in news), len(items))
    return np.hstack([a, b]), stats


def before_after(renderer):
    """before_after.gif's two frames: example 00's still (the top shelf in a pan on the can),
    old placement then new."""
    img, boxes = stand_in(W, H)
    top = boxes[:4]
    xyxys = [b for b, _ in top]
    crop = pan_crop(xyxys, xyxys[1], W, H, max_zoom=2.0, margin=0.04)
    old = tuple((b, label, i == 1) for i, (b, label) in enumerate(top))
    items = tuple(Item(b, label, i == 1) for i, (b, label) in enumerate(top))
    frames = []
    for title, layer in (
        ("Before: labels overlap", OldBoxes(old)),
        ("After: placed together", Boxes(items, dim=False)),
    ):
        ov = Overlay(title=title, hints=HINTS, crop=crop, layers=(layer,))
        frames.append(renderer.render(img, ov, bgr=False, **SQ))
    return frames


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)
    tex, wall = backdrop()
    things = shelf_things()
    with make_renderer(process=args.process) as renderer:
        frames, still = moving(renderer, things, tex, wall)
        lat, err = latency(renderer, things, tex, wall)
        crowd, (n_old, n_new, hidden, n) = crowded(renderer, tex, wall)
        ba = before_after(renderer)
    made = [
        write_gif(frames, args.out / "moving.gif", fps=FPS, scale=0.45),
        write_png(still, args.out / "boxes.png"),
        write_gif(lat, args.out / "latency.gif", fps=FPS, scale=1 / 3),
        write_png(
            cv2.resize(crowd, None, fx=0.75, fy=0.75, interpolation=cv2.INTER_AREA),
            args.out / "crowded.png",
        ),  # fmt: skip
        write_gif(ba, args.out / "before_after.gif", fps=1.0, scale=0.5),
    ]
    print(
        f"crowded: {n} objects; label pairs overlapping: {n_old} before, {n_new} after "
        f"({hidden} labels left off); font {style.font_name()}"
    )
    print(
        "latency.gif, worst box centre error on the 640 x 360 image: "
        + ", ".join(f"{k} {v:.0f} px" for k, v in err.items())
        + ", pose at stamp 0 px"
    )
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
