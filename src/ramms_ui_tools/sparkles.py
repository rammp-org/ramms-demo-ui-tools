"""Scan sparkles: while the scan line sweeps, the object outlines it has just passed light up gold
and shed a few sparkles that twinkle and fade behind it, so the scan reads as "the robot is
seeing the shapes".

    Overlay(scanning=phase, scan_sparkles=True)                      # the defaults
    Overlay(scanning=phase, scan_sparkles=ScanSparkles(density=0.6))  # knobs; phase filled in

or as a layer, with its own phase: `Overlay(scanning=phase, layers=(ScanSparkles(phase),))`.
Through the Overlay field it is drawn only while scanning and never while a box is selected or
a countdown runs: the gold is ROLE_SCAN, which the style guide allows only while nothing is
selectable (docs/STYLE_GUIDE.md, "Yellow means one thing").

How it is drawn, every frame, from the image already in the frame (z between the image and the
scan line, so no extra data travels with the Overlay):

  edges     the shown image shrunk to `quality` px wide (160 / 200 / 240) and smoothed; Canny on
            its colour channels with thresholds from the frame's own gradients (the strongest
            KEEP_PCT % of pixels, never under FLOOR), so a flat wall has no edges, texture
            stays dark and a red box on a grey wall of the same brightness still has an outline
  glow      the edges at the line lit gold with a white core (upright edges fully, flat ones,
            which light along their whole length at once, less), fading over TRAIL behind it
  sparkles  the image cut into CELL_PX cells (frame px, fixed on the screen); a cell crossed by
            enough edge (MIN_RUN: an outline, not a speck) is a site when a hash of (its cell,
            `seed`) says so. A site's sparkle sits at the gradient-weighted centroid of the edge
            in its cell, so it rides the edge as the camera moves and holds still (well under a
            pixel) under sensor noise; it is born just after the line passes, twinkles in place
            with its own phase and lives LIFE of a sweep. At most MAX_SPARKLES x density at
            once, each a four-ray glint stamped with one np.bincount for all of them

Everything is a function of the fields and the image: no clock, no random state, so a worker
process draws the same frame. Ages are in "phase units" (one sweep = 1.0), so the look keeps its
proportions whatever the scan period; at the fridge feed's 1.5 s, LIFE is 0.12 to 0.3 s.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .style import ROLE_SCAN, WHITE

Z_SPARKLES = 5.0  # over the image (render.Z_IMAGE 0), under the scan line (render.Z_SCAN 10)

QUALITY = {"low": 160, "medium": 200, "high": 240}  # the edge image's width, px

# edges
KEEP_PCT = 10.0  # at most this % of the image's pixels (the strongest gradients) are edges
FLOOR = 60.0  # ... and none weaker than this (Sobel |gx| + |gy| of a 0..255 channel): flat walls
MIN_RUN = 0.7  # a cell's edge must be this many cell widths long: specks of texture are not
RUN_FADE = (0.8, 1.3)  # ... sparkles fade in from 0.8 to 1.3 x MIN_RUN

# the glow (fractions of the image height; the line crosses it once per sweep)
GLOW_W = 0.012  # the edge under the line: the glow's half width
GLOW_GAIN = 0.95
FLAT = 0.3  # ... a flat (horizontal) edge's share of it
CORE_W = 0.005  # ... its white core
CORE_GAIN = 0.45
TRAIL = 0.1  # the lit edge behind the line fades over this
TRAIL_GAIN = 0.85
STATIC_GAIN = 0.4  # reduced motion: every strong edge, still

# sparkles
CELL_PX = 20.0  # sites are picked per cell of this many px at 720
SELECT = 0.4  # at density 1, the chance a cell with an edge in it is a site
LIFE = (0.1, 0.26)  # a sparkle's life, in sweeps
DELAY = 0.05  # up to this long after the line passes: one edge's sparkles don't all start at once
ATTACK = 0.12  # of its life spent brightening
TWINKLE = 2.2  # twinkles per sweep (1.5 Hz at a 1.5 s sweep: well under 3 per second)
MAX_SPARKLES = 160  # at density 1
MAX_ANY = 300  # whatever the density
RAY_PX = 10.0  # a glint's ray length (1/e), px at 720
HALO_PX = 2.4  # its soft halo (sigma)
HALO_GAIN = 0.8
CORE_PX = 1.3  # its white core (sigma)
SPARK_GAIN = 1.9


@dataclass(frozen=True)
class ScanSparkles:
    """Gold edge glow and sparkles behind the scan line (a layer). `phase`: the scan line's phase
    (Overlay.scanning; the Overlay field fills it in). `seed`: which cells are sites. `density`:
    sparkle count, 0 (the glow alone) to 2. `quality`: "low", "medium" or "high" (the edge
    image's width). `reduced_motion`: a still gold glow on the strong edges, no line glow, no
    particles. `enabled`: False draws nothing."""

    phase: float = 0.0
    seed: int = 0
    density: float = 1.0
    quality: str = "medium"
    reduced_motion: bool = False
    enabled: bool = True
    z: float = Z_SPARKLES

    def draw(self, canvas, layout) -> None:
        if not self.enabled:
            return
        x0, y0, x1, y1 = layout.shown
        sw, sh = x1 - x0, y1 - y0
        if sw < 16 or sh < 16:
            return
        roi = canvas.img[y0:y1, x0:x1]
        strength, upright, pull = edge_maps(roi, canvas.bgr, QUALITY.get(self.quality, 200))
        if not strength.any():
            return
        glow = _soft_upscale(strength, sw, sh)
        # under the line, an upright edge glows fully and a flat one (lit along its whole length
        # at once, doubling the line) only a little
        glow_near = cv2.addWeighted(glow, FLAT, _soft_upscale(upright, sw, sh), 1.0 - FLAT, 0.0)
        gold = np.array(canvas.c(ROLE_SCAN), np.float32)
        white = np.array(canvas.c(WHITE), np.float32)
        if self.reduced_motion:
            _add_light(roi, 0, sh, glow * STATIC_GAIN, None, gold, white)
            return
        line = (self.phase % 1.0) * (sh - 1)
        spark = sparkle_sites(
            strength, sw, sh, self.phase, self.seed, self.density, layout.s, pull=pull
        )
        stamp = _stamp(layout.s)
        for a, b in _lit_rows(line, sh, stamp.reach):
            rows = (np.arange(a, b, dtype=np.float32) - line) / sh
            dd = (rows + 0.5) % 1.0 - 0.5  # signed: < 0 above the line (passed)
            age = (-rows) % 1.0  # how long ago the line passed the row, in sweeps
            near = np.exp(-((dd / GLOW_W) ** 2))
            trail = TRAIL_GAIN * np.exp(-age / TRAIL) * (age < 0.5)
            lg = glow_near[a:b] * (GLOW_GAIN * near)[:, None]
            np.maximum(lg, glow[a:b] * (GLOW_GAIN * trail)[:, None], out=lg)
            lw = glow_near[a:b] * (CORE_GAIN * np.exp(-((dd / CORE_W) ** 2)))[:, None]
            if spark is not None:
                stamp.add(spark, a, lg, lw)
            _add_light(roi, a, b, lg, lw, gold, white)


def edge_strength(img: np.ndarray, *, bgr: bool, width: int = 200) -> np.ndarray:
    """The strong edges of `img` (H x W x 3 uint8) on a grid `width` px wide (float32, 0 off an
    edge, 0.5 to 1 on one, by its gradient): Canny on the shrunk, smoothed colour image with
    thresholds from its own gradients (the strongest KEEP_PCT %, at least FLOOR)."""
    return edge_maps(img, bgr, width)[0]


def edge_maps(img: np.ndarray, bgr: bool, width: int = 200):
    """(strength, upright, pull): edge_strength; the same weighted by how upright each edge is
    (1 vertical, 0 flat); and the gradient above Canny's low threshold, 0..1, everywhere (where
    in a cell the edge is: smooth, so steady under sensor noise, unlike the pixels Canny keeps).
    `bgr` does not change the result (every channel counts the same); it is kept for symmetry."""
    h, w = img.shape[:2]
    ww = int(min(width, w))
    wh = max(2, int(round(h * ww / float(w))))
    # twice the size, then a Gaussian halving: smooth like INTER_AREA plus a blur, 5x cheaper
    small = cv2.pyrDown(cv2.resize(img, (2 * ww, 2 * wh), interpolation=cv2.INTER_LINEAR))
    # per pixel, the channel that changes most (a red box on a grey wall of the same brightness
    # still has an edge), as Canny does on a colour image
    ax = cv2.Sobel(small, cv2.CV_32F, 1, 0, ksize=3)
    ay = cv2.Sobel(small, cv2.CV_32F, 0, 1, ksize=3)
    ax, ay = np.abs(ax, out=ax), np.abs(ay, out=ay)
    mag = _channel_max(cv2.add(ax, ay))
    ax = _channel_max(ax)
    flat = mag.ravel()
    q = int((1.0 - KEEP_PCT / 100.0) * (flat.size - 1))
    hi = max(FLOOR, float(np.partition(flat, q)[q]))
    edges = cv2.Canny(small, 0.4 * hi, hi)
    out = np.zeros((wh, ww), np.float32)
    upright = np.zeros((wh, ww), np.float32)
    on = edges > 0
    out[on] = np.minimum(mag[on] / (2.0 * hi), 1.0) * 0.5 + 0.5
    upright[on] = out[on] * np.minimum(ax[on] / (mag[on] + 1.0), 1.0)
    pull = np.clip((mag - 0.4 * hi) * (1.0 / (0.6 * hi)), 0.0, 1.0)
    return out, upright, pull * pull


@dataclass(frozen=True)
class Sparkles:
    """The sparkles alive in one frame: positions in shown-image px, brightness 0..1, and the
    cell each sits in (its identity from frame to frame)."""

    x: np.ndarray
    y: np.ndarray
    a: np.ndarray
    cell: np.ndarray


def sparkle_sites(
    strength, sw, sh, phase, seed=0, density=1.0, s=1.0, *, pull=None
) -> Sparkles | None:
    """The sparkles alive at `phase` on an edge map (edge_strength) of an image shown sw x sh px
    in a frame of size scale `s` (frame height / 720). `pull`: where in its cell each sparkle
    sits (a smooth gradient map the edge map's size; default the edge map). Deterministic in
    (edges, phase, seed)."""
    density = float(min(max(density, 0.0), 2.0))
    if density <= 0.0:
        return None
    wh, ww = strength.shape
    kx, ky = sw / float(ww), sh / float(wh)
    cell = CELL_PX * s
    ncx = int(np.ceil(sw / cell)) + 1
    n = ncx * (int(np.ceil(sh / cell)) + 1)

    def cells(m):
        ys, xs = np.nonzero(m)
        fx, fy = (xs + 0.5) * kx, (ys + 0.5) * ky
        return (fy // cell).astype(np.int64) * ncx + (fx // cell).astype(np.int64), fx, fy, ys, xs

    cid, fx, fy, ys, xs = cells(strength)
    if len(cid) == 0:
        return None
    cnt = np.bincount(cid, minlength=n)
    total = np.bincount(cid, strength[ys, xs].astype(np.float64), n)
    run = cnt * kx / (MIN_RUN * cell)  # how long the edge in the cell is, in MIN_RUN cells
    # a site needs an edge long enough (a whole outline crossing it, not a speck of texture);
    # whether it is picked doesn't depend on how strong: a strength wobbling with sensor noise
    # must not switch a sparkle on and off
    used = np.flatnonzero(run >= RUN_FADE[0])
    if len(used) == 0:
        return None
    power = total[used] / cnt[used]
    # ... and one whose edge is about that long fades in with its length, so sensor noise
    # moving it across the bar dims a sparkle rather than switching it
    fade = np.clip((run[used] - RUN_FADE[0]) / (RUN_FADE[1] - RUN_FADE[0]), 0.0, 1.0)
    if pull is not None:
        cid, fx, fy, ys, xs = cells(pull > 0)
        wt = pull[ys, xs].astype(np.float64)
    else:
        wt = strength[ys, xs].astype(np.float64)
    sw_ = np.bincount(cid, wt, n)[used] + 1e-9
    cx = np.bincount(cid, wt * fx, n)[used] / sw_
    cy = np.bincount(cid, wt * fy, n)[used] / sw_
    u1, u2, u3, u4, u5 = (_hash(used % ncx, used // ncx, seed, k) for k in range(5))
    pick = u1 < SELECT * density
    life = LIFE[0] + (LIFE[1] - LIFE[0]) * u2
    line = (phase % 1.0) * (sh - 1)
    age = ((line - cy) / sh) % 1.0 - DELAY * u5  # born a little after the line passes
    alive = pick & (age >= 0.0) & (age < life)
    if not alive.any():
        return None
    idx = np.flatnonzero(alive)
    cap = int(min(MAX_ANY, round(MAX_SPARKLES * density)))
    if len(idx) > cap:
        idx = idx[np.argsort(u1[idx], kind="stable")[:cap]]
    k = age[idx] / life[idx]
    env = np.minimum(k / ATTACK, 1.0) * (1.0 - k) ** 1.5
    twinkle = 0.62 + 0.38 * np.cos(2.0 * np.pi * (age[idx] * TWINKLE + u3[idx]))
    a = env * twinkle * (0.55 + 0.45 * u4[idx]) * (0.5 + 0.5 * power[idx]) * fade[idx]
    return Sparkles(cx[idx], cy[idx], a, used[idx])


# ---------------------------------------------------------------- internals


def _hash(a, b, seed: int, salt: int) -> np.ndarray:
    """A uniform [0, 1) per (a, b) integer pair, fixed by (seed, salt): splitmix64."""
    with np.errstate(over="ignore"):
        x = a.astype(np.uint64) * np.uint64(0x9E3779B97F4A7C15)
        x ^= b.astype(np.uint64) * np.uint64(0xC2B2AE3D27D4EB4F)
        x ^= np.uint64((int(seed) * 0x165667B19E3779F9 + int(salt) * 0x27D4EB2F165667C5) % 2**64)
        x ^= x >> np.uint64(30)
        x *= np.uint64(0xBF58476D1CE4E5B9)
        x ^= x >> np.uint64(27)
        x *= np.uint64(0x94D049BB133111EB)
        x ^= x >> np.uint64(31)
    return (x >> np.uint64(11)).astype(np.float64) * (1.0 / 2**53)


def _channel_max(img: np.ndarray) -> np.ndarray:
    """The largest of a 3-channel image's channels (cv2: 5x quicker than numpy's max(axis=2))."""
    a, b, c = cv2.split(img)
    return cv2.max(cv2.max(a, b), c)


def _soft_upscale(strength: np.ndarray, sw: int, sh: int) -> np.ndarray:
    """The edge map blurred and scaled to the shown image: soft, smooth lines ~5 px wide at 720."""
    soft = cv2.GaussianBlur(strength, (5, 5), 0.9)
    np.minimum(soft * 2.2, 1.0, out=soft)  # a 1 px line's peak back to its strength
    big = cv2.resize(soft, (sw, sh), interpolation=cv2.INTER_CUBIC)
    return np.maximum(big, 0.0, out=big)  # cubic rings below 0 beside a line: light only adds


def _lit_rows(line: float, sh: int, reach: int) -> list[tuple[int, int]]:
    """The row ranges that can carry light: from the oldest sparkle behind the line to just past
    it, wrapped round the image (at most two ranges)."""
    back = int(np.ceil(max(LIFE[1], 4.0 * TRAIL) * sh)) + reach
    fwd = int(np.ceil(3.0 * GLOW_W * sh)) + reach
    a, b = int(line) - back, int(line) + fwd + 1
    if b - a >= sh:
        return [(0, sh)]
    out = []
    if a < 0:
        out.append((sh + a, sh))
    if b > sh:
        out.append((0, b - sh))
    out.append((max(a, 0), min(b, sh)))
    return [(p, q) for p, q in out if q > p]


class _Stamp:
    """A glint's light as sparse taps (row and column offsets, weights): four thin rays fading
    out and a soft halo in gold, a small core in white. Stamped with one bincount per colour,
    whatever the number of sparkles."""

    def __init__(self, s: float):
        ray_l = max(RAY_PX * s, 1.5)
        r = int(np.ceil(3.0 * ray_l))
        taps: dict = {}

        def put(dy, dx, w):
            taps[(dy, dx)] = taps.get((dy, dx), 0.0) + w

        for t in range(-r, r + 1):  # the rays: 1 px wide, a fading taper
            w = float(np.exp(-abs(t) / ray_l) * (1.0 - (abs(t) / (r + 1.0)) ** 2))
            if t:
                put(0, t, w)
                put(t, 0, w)
        hs = max(HALO_PX * s, 0.8)
        hr = int(np.ceil(2.5 * hs))
        for dy in range(-hr, hr + 1):
            for dx in range(-hr, hr + 1):
                put(dy, dx, HALO_GAIN * float(np.exp(-(dx * dx + dy * dy) / (2 * hs * hs))))
        put(0, 0, 1.0)
        keys = [k for k, w in taps.items() if w > 0.02]
        self.gy = np.array([k[0] for k in keys], np.int64)
        self.gx = np.array([k[1] for k in keys], np.int64)
        self.gw = np.array([taps[k] for k in keys], np.float64)
        cs = max(CORE_PX * s, 0.5)
        cr = int(np.ceil(2.0 * cs))
        wy, wx = np.mgrid[-cr : cr + 1, -cr : cr + 1]
        self.wy, self.wx = wy.ravel().astype(np.int64), wx.ravel().astype(np.int64)
        self.ww = np.exp(-(self.wx**2 + self.wy**2) / (2 * cs * cs)).astype(np.float64)
        self.reach = r + 1

    def add(self, sp: Sparkles, a: int, lg: np.ndarray, lw: np.ndarray) -> None:
        """The sparkles' light added onto lg (gold) and lw (white), rows a.. of the image."""
        h, w = lg.shape
        sel = (sp.y >= a - self.reach) & (sp.y < a + h + self.reach)
        if not sel.any():
            return
        py = np.floor(sp.y[sel]).astype(np.int64) - a
        px = np.floor(sp.x[sel]).astype(np.int64)
        amp = SPARK_GAIN * sp.a[sel]
        for oy, ox, ow, out in ((self.gy, self.gx, self.gw, lg), (self.wy, self.wx, self.ww, lw)):
            yy = py[:, None] + oy[None, :]
            xx = px[:, None] + ox[None, :]
            ok = (yy >= 0) & (yy < h) & (xx >= 0) & (xx < w)
            idx = (yy * w + xx)[ok]
            val = (amp[:, None] * ow[None, :])[ok]
            out += np.bincount(idx, val, h * w).reshape(h, w).astype(np.float32)


_STAMPS: dict = {}


def _stamp(s: float) -> _Stamp:
    key = round(float(s), 3)
    if key not in _STAMPS:
        _STAMPS[key] = _Stamp(key)
    return _STAMPS[key]


def _add_light(roi, a, b, lg, lw, gold, white) -> None:
    """Gold light `lg` and white light `lw` (0..~1, rows [a, b) of roi) added, saturating."""
    if lw is None:
        chans = [cv2.multiply(lg, float(g)) for g in gold]
    else:
        chans = [
            cv2.addWeighted(lg, float(g), lw, float(c), 0.0)
            for g, c in zip(gold, white, strict=True)
        ]
    light = cv2.merge(chans)
    roi[a:b] = cv2.add(roi[a:b], light, dtype=cv2.CV_8U)
