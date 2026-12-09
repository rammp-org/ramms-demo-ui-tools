"""Example 09, offline: where on the table the item in the hand goes, on a ray-cast stand-in of
a table seen by the chair's scene camera, through the same Feed, PlacePicker and GuideModel an
engine uses, into examples/09_table_place/out/:

    tap.gif          the tap path, 7 fps, half size: finding free space; the suggestion; taps on
                     the plate, beside the cup and past the reach (each refused in words); a tap
                     that fits; two flicks nudge it right; Place here; the place with its
                     progress; on the table
    stick.gif        the joystick-only path, 7 fps, half size: flicks step through the offered
                     spots, then Place here
    states.png       four states side by side (half size): the suggestion, "On the plate",
                     "Too close to the cup", the place in progress
    table_place.png  one full-size (720 x 720) frame: a tapped spot that fits

    uv run --python 3.10 --with-editable . python examples/09_table_place/preview.py
        [--process] [--out DIR]

Every tap goes the engine's way: a frame point becomes a RammpUI event dict, ros.tap_of() reads
it, feed.to_source() maps it to camera pixels, PlacePicker.tap() checks the spot. The stick goes
through GuideModel (base SHARED). The place itself is scripted (the item moves in the stand-in).
No ROS.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Feed, Overlay, font_name, make_renderer
from ramms_ui_tools.gestures import DOWN
from ramms_ui_tools.guides import SHARED, GuideModel, Phase
from ramms_ui_tools.place import (
    PLACED,
    PLACING,
    Camera,
    Footprint,
    Obstacle,
    PlaceMap,
    PlacePicker,
    Plane,
    look_at,
)
from ramms_ui_tools.preview import write_gif, write_png
from ramms_ui_tools.progress import Checklist, Steps
from ramms_ui_tools.ros import OVERLAY_STREAM_ID, tap_of
from ramms_ui_tools.taps import Finger

OUT = Path(__file__).resolve().parent / "out"
FPS = 7.0
ENGINE = "Place"
TITLE = "Choose a spot"

# ------------------------------------------------------------------ the stand-in (S = arm_mount)

W, H, F = 640, 400, 420.0  # the scene camera's image and focal length (px)
EYE, TARGET = (0.15, -0.55, 0.50), (0.85, -0.05, -0.05)
TABLE_Z = -0.05
TABLE = ((0.40, -0.70), (1.30, -0.70), (1.30, 0.55), (0.40, 0.55))  # its top, x-y in S
PLATE = ((0.78, 0.22), 0.12, 0.02)  # (x, y), radius, height
CUP = ((0.66, -0.30), 0.045, 0.11)
BOX = ((1.00, -0.50), (1.09, -0.28), 0.30)  # cereal box: x-y corners, height
CONTAINER = Footprint("food container", radius=0.087)  # place_container's BOWL_RADIUS + LIP_WIDTH
ITEM_H = 0.07
REACH = (0.50, 1.05)

WOOD, WOOD_DARK = (176, 128, 86), (150, 104, 66)  # stand-in scene
FLOOR, WALL = (70, 72, 78), (112, 116, 124)  # stand-in scene
PLATE_RGB, CUP_RGB, BOX_RGB = (236, 236, 232), (70, 140, 200), (214, 150, 40)  # stand-in scene
ITEM_RGB, GRIPPER_RGB = (205, 90, 70), (120, 124, 132)  # stand-in scene


def camera() -> Camera:
    K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.0]])
    return Camera(K, look_at(EYE, TARGET), (W, H))


def place_map() -> PlaceMap:
    plane = Plane(0.0, 0.0, TABLE_Z)
    (bx0, by0), (bx1, by1), bh = BOX
    obstacles = (
        Obstacle.circle("plate", PLATE[0], PLATE[1], PLATE[2]),
        Obstacle.circle("cup", CUP[0], CUP[1], CUP[2]),
        Obstacle("cereal box", ((bx0, by0), (bx1, by0), (bx1, by1), (bx0, by1)), bh),
    )
    return PlaceMap.from_polygon(
        plane, CONTAINER, TABLE, obstacles=obstacles, reach=REACH, cell=0.01
    )


class Raycaster:
    """The scene's colour image by ray casting: a floor, a back wall, the table (top and front),
    the plate, the cup, the box; and per frame the item and the gripper, composited by depth."""

    def __init__(self, cam: Camera):
        self.cam = cam
        v, u = np.mgrid[0:H, 0:W].astype(np.float64)
        d = np.stack([(u + 0.5 - W / 2) / F, (v + 0.5 - H / 2) / F, np.ones_like(u)], -1)
        self.dirs = np.einsum("nk,jk->nj", d.reshape(-1, 3), cam.T_S_cam[:3, :3])  # per camera z
        self.eye = cam.eye
        self.light = np.array([-0.3, 0.4, 0.86])
        self.light /= np.linalg.norm(self.light)
        self.base, self.depth = self._static()

    def _shade(self, rgb, n, extra=0.0):
        k = 0.55 + 0.45 * np.clip(np.einsum("nk,k->n", n, self.light), 0, 1) + extra
        return np.clip(np.asarray(rgb, float)[None] * k[:, None], 0, 255)

    def _plane_z(self, z0, xr, yr):
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (z0 - self.eye[2]) / self.dirs[:, 2]
        p = self.eye + t[:, None] * self.dirs
        hit = (t > 0) & (p[:, 0] >= xr[0]) & (p[:, 0] <= xr[1])
        hit &= (p[:, 1] >= yr[0]) & (p[:, 1] <= yr[1])
        return np.where(hit, t, np.inf), p

    def _plane_x(self, x0, yr, zr):
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (x0 - self.eye[0]) / self.dirs[:, 0]
        p = self.eye + t[:, None] * self.dirs
        hit = (t > 0) & (p[:, 1] >= yr[0]) & (p[:, 1] <= yr[1])
        hit &= (p[:, 2] >= zr[0]) & (p[:, 2] <= zr[1])
        return np.where(hit, t, np.inf), p

    def _cylinder(self, xy, r, z0, z1):
        """(t, normal) of a vertical cylinder with a top disc."""
        o, d = self.eye, self.dirs
        ox, oy = o[0] - xy[0], o[1] - xy[1]
        a = d[:, 0] ** 2 + d[:, 1] ** 2
        b = 2 * (ox * d[:, 0] + oy * d[:, 1])
        c = ox**2 + oy**2 - r * r
        disc = b * b - 4 * a * c
        with np.errstate(invalid="ignore", divide="ignore"):
            ts = (-b - np.sqrt(disc)) / (2 * a)
        p = o + ts[:, None] * d
        side = (disc > 0) & (ts > 0) & (p[:, 2] >= z0) & (p[:, 2] <= z1)
        t = np.where(side, ts, np.inf)
        n = np.zeros_like(d)
        n[:, 0], n[:, 1] = (p[:, 0] - xy[0]) / r, (p[:, 1] - xy[1]) / r
        tt, pt = self._plane_z(z1, (xy[0] - r, xy[0] + r), (xy[1] - r, xy[1] + r))
        top = np.isfinite(tt) & (np.hypot(pt[:, 0] - xy[0], pt[:, 1] - xy[1]) <= r) & (tt < t)
        t = np.where(top, tt, t)
        n[top] = (0, 0, 1)
        return t, n

    def _box(self, lo, hi):
        o, d = self.eye, self.dirs
        with np.errstate(divide="ignore", invalid="ignore"):
            t1, t2 = (np.asarray(lo) - o) / d, (np.asarray(hi) - o) / d
        tmin = np.nanmax(np.minimum(t1, t2), axis=1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=1)
        hit = (tmax >= tmin) & (tmin > 0)
        axis = np.argmax(np.minimum(t1, t2), axis=1)
        n = np.zeros_like(d)
        n[np.arange(len(d)), axis] = -np.sign(d[np.arange(len(d)), axis])
        return np.where(hit, tmin, np.inf), n

    def _static(self):
        n_px = W * H
        img = np.zeros((n_px, 3))
        depth = np.full(n_px, np.inf)

        def put(t, rgb):
            nonlocal img
            closer = t < depth
            depth[closer] = t[closer]
            img[closer] = rgb[closer] if np.ndim(rgb) == 2 else rgb

        up = np.tile([0.0, 0.0, 1.0], (n_px, 1))
        t, _ = self._plane_z(-0.75, (-5, 5), (-5, 5))
        put(t, self._shade(FLOOR, up))
        t, _ = self._plane_x(1.75, (-20, 20), (-0.75, 20))
        put(t, self._shade(WALL, np.tile([-1.0, 0, 0], (n_px, 1)), -0.1))
        (x0, y0), (x1, _), (_, y1) = TABLE[0], TABLE[1], TABLE[2]
        t, p = self._plane_z(TABLE_Z, (x0, x1), (y0, y1))
        grain = 0.5 + 0.5 * np.sin(p[:, 1] * 90 + 3 * np.sin(p[:, 0] * 11))
        wood = np.asarray(WOOD, float)[None] * (1 - grain[:, None] * 0.12)
        put(t, np.clip(wood * (0.95 + 0.05 * (p[:, 0] - x0))[:, None], 0, 255))
        t, _ = self._plane_x(x0, (y0, y1), (TABLE_Z - 0.04, TABLE_Z))
        put(t, self._shade(WOOD_DARK, np.tile([-1.0, 0, 0], (n_px, 1)), -0.15))
        t, n = self._cylinder(PLATE[0], PLATE[1], TABLE_Z, TABLE_Z + PLATE[2])
        rim = np.zeros(n_px)
        _, pp = self._plane_z(TABLE_Z + PLATE[2], (-5, 5), (-5, 5))
        rr = np.hypot(pp[:, 0] - PLATE[0][0], pp[:, 1] - PLATE[0][1])
        rim = ((rr > PLATE[1] * 0.72) & (rr < PLATE[1] * 0.78)) * -0.12
        put(t, self._shade(PLATE_RGB, n, rim))
        t, n = self._cylinder(CUP[0], CUP[1], TABLE_Z, TABLE_Z + CUP[2])
        put(t, self._shade(CUP_RGB, n))
        (bx0, by0), (bx1, by1), bh = BOX
        t, n = self._box((bx0, by0, TABLE_Z), (bx1, by1, TABLE_Z + bh))
        put(t, self._shade(BOX_RGB, n))
        img[~np.isfinite(depth)] = np.asarray(WALL, float) * 0.8
        return img, depth

    def frame(self, item=None, grip=None, open_k=0.0) -> np.ndarray:
        """The scene with the item at `item` (x, y, z of its bottom, or None) and the gripper at
        `grip` (x, y, z of the item's top it holds, or None; `open_k` 0 closed .. 1 open)."""
        img, depth = self.base.copy(), self.depth.copy()
        parts = []
        if item is not None:
            x, y, z = item
            parts.append(self._cylinder((x, y), CONTAINER.radius, z, z + ITEM_H) + (ITEM_RGB,))
        if grip is not None:
            x, y, top = grip
            gap = CONTAINER.radius - 0.012 + 0.04 * open_k
            for s in (-1, 1):
                lo = (x - 0.015, y + s * gap - 0.012, top - 0.03)
                hi = (x + 0.015, y + s * gap + 0.012, top + 0.08)
                parts.append(self._box(lo, hi) + (GRIPPER_RGB,))
            lo = (x - 0.04, y - gap - 0.02, top + 0.08)
            hi = (x + 0.04, y + gap + 0.02, top + 0.15)
            parts.append(self._box(lo, hi) + (GRIPPER_RGB,))
            parts.append(self._cylinder((x, y), 0.045, top + 0.15, top + 0.9) + (GRIPPER_RGB,))
        for t, n, rgb in parts:
            closer = t < depth
            depth[closer] = t[closer]
            img[closer] = self._shade(rgb, n[closer])
        return img.reshape(H, W, 3).astype(np.uint8)

    def depth_image(self) -> np.ndarray:
        """The static scene's depth in m (camera z), aligned to the colour image (0: none)."""
        d = self.depth.reshape(H, W).copy()
        d[~np.isfinite(d)] = 0.0
        return d.astype(np.float32)


# ------------------------------------------------------------------ the session


def ease(k: float) -> float:
    k = min(max(k, 0.0), 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * k)


HOLD = (0.85, -0.80, TABLE_Z + 0.30)  # the item in the hand, by the chair, out of view (bottom)
LOOK_S = 1.2  # finding free space
PLACE_STEPS = Steps(("Carrying", "Lowering", "Letting go", "Moving back"), (1.6, 1.3, 0.7, 1.3))
RAMP_S = 0.08


def stick_at(pushes, t: float):
    """The simulated stick at t from (start, end, x, y) pushes, eased; a small tremor."""
    x, y = 0.012 * math.sin(7.1 * t), 0.01 * math.cos(5.3 * t)
    for t0, t1, px, py in pushes:
        if t0 <= t <= t1:
            k = min(1.0, (t - t0) / RAMP_S, (t1 - t) / RAMP_S)
            return x + px * k, y + py * k
    return x, y


def finger_at(taps, t: float):
    """The preview's fingertip near a tap at t (source px), or None."""
    for t_tap, uv in taps:
        if t_tap - 0.4 <= t < t_tap + 0.5:
            if t < t_tap:
                k = (t_tap - t) / 0.4
                return Finger((uv[0] + 30 * k, uv[1] + 50 * k), False, 1.0 - 0.6 * k)
            if t < t_tap + 0.2:
                return Finger(uv, True)
            k = (t - t_tap - 0.2) / 0.3
            return Finger((uv[0] + 12 * k, uv[1] + 20 * k), False, 1.0 - k)
    return None


class Session:
    """The engine's side, offline: looking, choosing (taps and the stick through GuideModel), the
    place (scripted motion and progress), placed. Called once per frame in time order; returns
    (source image, Overlay)."""

    def __init__(self, rc, cam, pm, *, taps=(), pushes=(), place_at=99.0, end=99.0):
        self.rc, self.cam, self.pm = rc, cam, pm
        self.taps = list(taps)  # (t, source px)
        self.pushes = pushes
        self.place_at, self.end = place_at, end
        self.picker = None
        self.model = GuideModel(ENGINE, panel_side=DOWN)  # RammpUI portrait: panel below
        self.log = []
        self.taps_left = list(taps)
        self.feed = None  # set by run(): taps go through its layout

    def _tap(self, t, uv):
        lay = self.feed.layout
        fx, fy = lay.to_frame(uv)  # the finger lands on our frame; RammpUI sends frame px
        event = {
            "type": "image_tapped",
            "stream_id": OVERLAY_STREAM_ID,
            "tap_point": [fx, fy],
            "image_size": [lay.width, lay.height],
        }
        p = self.feed.to_source(*tap_of(event))
        v = self.picker.tap(p, t)
        self.log.append(f"t {t:4.1f}  tap ({p[0]:.0f}, {p[1]:.0f}) px: {v.words}")

    def __call__(self, t: float):
        stick = stick_at(self.pushes, t)
        if t < LOOK_S:
            guide, _ = self.model.update(
                SHARED, Phase.hold_still("Hold still: looking at the table"), stick, t
            )
            ov = Overlay(scanning=(t % 1.5) / 1.5, scan_text="Finding space")
            return self.rc.frame(HOLD, (HOLD[0], HOLD[1], HOLD[2] + ITEM_H)), guide.apply(ov)
        if self.picker is None:
            self.picker = PlacePicker(self.pm, self.cam)
        pk = self.picker
        if t < self.place_at:
            while self.taps_left and self.taps_left[0][0] <= t:
                self._tap(t, self.taps_left.pop(0)[1])
            phase = pk.phase("Place here")
            guide, event = self.model.update(SHARED, phase, stick, t)
            if event and event.kind == "step":
                v = pk.step(event.direction)
                self.log.append(f"t {t:4.1f}  flick {event.direction}: {v.words}")
            f = finger_at(self.taps, t)
            layers = pk.layers(t) + ((f,) if f else ())
            ov = Overlay(title=TITLE, message=pk.message(), layers=layers)
            img = self.rc.frame(HOLD, (HOLD[0], HOLD[1], HOLD[2] + ITEM_H))
            return img, guide.apply(ov)
        return self._placing(t - self.place_at)

    def _placing(self, s: float):
        pk = self.picker
        if pk.choice is None:  # the engine offers Place here only for a spot that fits
            raise RuntimeError(f"the script pressed Place here on: {pk.verdict.words}")
        if pk.state not in (PLACING, PLACED):
            pk.set_state(PLACING)
            self.log.append(f"Place here at ({pk.verdict.x:.3f}, {pk.verdict.y:.3f}) m")
        x, y = pk.verdict.x, pk.verdict.y
        above = (x, y, TABLE_Z + 0.10)
        d = PLACE_STEPS.expected_s
        ends = np.cumsum(d)
        i = int(np.searchsorted(ends, s, side="right"))
        within = (s - (ends[i - 1] if i else 0.0)) / d[i] if i < len(d) else 1.0
        open_k = 0.0
        if i == 0:  # carry
            k = ease(within)
            item = tuple(HOLD[n] + (above[n] - HOLD[n]) * k for n in range(3))
            grip = (item[0], item[1], item[2] + ITEM_H)
        elif i == 1:  # lower
            item = (x, y, above[2] + (TABLE_Z - above[2]) * ease(within))
            grip = (x, y, item[2] + ITEM_H)
        elif i == 2:  # open
            item, open_k = (x, y, TABLE_Z), ease(within)
            grip = (x, y, TABLE_Z + ITEM_H)
        else:  # move back
            item, open_k = (x, y, TABLE_Z), 1.0
            k = ease(within)
            start = (x, y, TABLE_Z + ITEM_H)
            end = (HOLD[0], HOLD[1], HOLD[2] + ITEM_H + 0.05)
            grip = tuple(start[n] + (end[n] - start[n]) * k for n in range(3)) if k < 1 else None
        img = self.rc.frame(item, grip, open_k)
        t = self.place_at + s
        if i < len(d):
            phase = Phase.hold_still("Hold still: placing", exits=())
            guide, _ = self.model.update(SHARED, phase, stick_at(self.pushes, t), t)
            steps = Checklist(PLACE_STEPS.names, i, spin_s=within * d[i])
            ov = Overlay(title="Placing", layers=pk.layers(t) + (steps,))
            return img, guide.apply(ov)
        if pk.state != PLACED:
            pk.set_state(PLACED)
        guide, _ = self.model.update(SHARED, Phase.driving(), None, t)
        steps = Checklist(PLACE_STEPS.names, len(PLACE_STEPS.names))
        ov = Overlay(title="Placed", message=pk.message(), layers=pk.layers(t) + (steps,))
        return img, guide.apply(ov)


def run(session, end_s: float, renderer, stills=()):
    """Every frame of `session` through a Feed with a fake clock; and the frames at `stills`."""
    frames, now, got = [], [0.0], {}
    feed = Feed(frames.append, aspect=1.0, height=720, renderer=renderer, clock=lambda: now[0])
    session.feed = feed
    cur = {}

    def overlay(t):
        return cur["ov"]

    feed.set_overlay(overlay)
    for k in range(int(end_s * FPS)):
        now[0] = t = k / FPS
        if feed.layout is None:  # the first frame: a layout to map taps through
            img, cur["ov"] = session.rc.frame(), Overlay()
            feed.set_source((img, False))
            feed.tick()
            frames.clear()
        img, cur["ov"] = session(t)
        feed.set_source((img, False))
        feed.tick()
        for s in stills:
            if s not in got and t >= s:
                got[s] = frames[-1]
    return frames, got


def tap_px(cam, xyz):
    (uv,), _ = cam.project(np.array([xyz], float))
    return float(uv[0]), float(uv[1])


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--process", action="store_true", help="draw in a worker process")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)
    cam = camera()
    rc = Raycaster(cam)
    pm = place_map()
    taps = (
        (2.4, tap_px(cam, (*PLATE[0], TABLE_Z + PLATE[2]))),  # on the plate
        (3.7, tap_px(cam, (CUP[0][0] - 0.02, CUP[0][1] + 0.13, TABLE_Z))),  # beside the cup
        (5.0, tap_px(cam, (1.16, 0.30, TABLE_Z))),  # past the reach
        (6.3, tap_px(cam, (0.60, 0.05, TABLE_Z))),  # fits
    )
    pushes = ((7.4, 7.65, 0.9, 0.04), (8.1, 8.35, 0.92, -0.05))  # two flicks right: nudges
    place_at = 9.3
    end = place_at + sum(PLACE_STEPS.expected_s) + 1.6
    with make_renderer(process=args.process) as renderer:
        tap_s = Session(rc, cam, pm, taps=taps, pushes=pushes, place_at=place_at)
        stills = (1.9, 2.75, 4.05, 8.9, place_at + 2.4)
        frames, got = run(tap_s, end, renderer, stills)
        stick_pushes = (
            (2.0, 2.25, 0.9, 0.03),
            (2.9, 3.15, -0.9, -0.04),
            (3.8, 4.05, -0.92, 0.05),
            (4.7, 4.95, -0.9, 0.0),
        )
        stick_s = Session(rc, cam, pm, pushes=stick_pushes, place_at=6.2)
        stick_frames, _ = run(stick_s, 8.2, renderer)
        mode = "this process" if renderer.in_process else "a worker process"

    def half(f):
        return cv2.resize(f, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)

    states = np.concatenate(
        [
            np.concatenate([half(got[1.9]), half(got[2.75])], 1),
            np.concatenate([half(got[4.05]), half(got[place_at + 2.4])], 1),
        ],
        0,
    )
    n_tap = int(6.3 * FPS) + 1
    made = [
        write_gif(frames, args.out / "tap.gif", fps=FPS, scale=0.5, palette=(0, n_tap, -1)),
        write_gif(stick_frames, args.out / "stick.gif", fps=FPS, scale=0.5, palette=(0, 20)),
        write_png(states, args.out / "states.png"),
        write_png(got[8.9], args.out / "table_place.png"),
    ]
    for line in tap_s.log + ["-- stick"] + stick_s.log:
        print(line)
    print(f"{len(frames)} + {len(stick_frames)} frames, font {font_name()}, drawn in {mode}")
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
