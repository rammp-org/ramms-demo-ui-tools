"""Scan sparkles (sparkles.py, Overlay.scan_sparkles, example 11): strong edges only, sites fixed
by a hash and steady under sensor noise, light only behind the line, drawn only while nothing is
selectable, the same in a worker, cheap."""

import pickle
import subprocess
import sys
import time
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

from ramms_ui_tools import Box, Countdown, Overlay, ProcessRenderer, layout_for, render
from ramms_ui_tools import sparkles as S
from ramms_ui_tools.canvas import Canvas
from ramms_ui_tools.preview import stand_in
from ramms_ui_tools.sparkles import ScanSparkles, edge_maps, edge_strength, sparkle_sites

ROOT = Path(__file__).resolve().parents[1]
SQ = {"bgr": False, "aspect": 1.0, "height": 720}


def shelf():
    return stand_in()[0]


def noisy(img, k, sigma=2.5):
    rng = np.random.default_rng(k)
    n = rng.normal(0.0, sigma, img.shape[:2])[..., None]
    return np.clip(img.astype(np.float32) + n, 0, 255).astype(np.uint8)


def shown(img, height=720):
    """The frame's shown image (drawn, no overlay) and its size."""
    lay = layout_for(img.shape, Overlay(), aspect=1.0, height=height)
    x0, y0, x1, y1 = lay.shown
    return render(img, Overlay(), bgr=False, aspect=1.0, height=height)[y0:y1, x0:x1], lay


# ---------------------------------------------------------------- edges


def test_a_flat_or_faintly_textured_image_has_no_edges():
    flat = np.full((360, 640, 3), 90, np.uint8)
    assert not edge_strength(flat, bgr=False).any()
    assert not edge_strength(noisy(flat, 0, sigma=4.0), bgr=False).any()


def test_edges_follow_object_outlines_including_colour_only_ones():
    img = np.full((360, 640, 3), (90, 90, 90), np.uint8)  # stand-in scene
    cv2.rectangle(img, (200, 100), (400, 260), (200, 50, 40), -1)  # stand-in scene
    grey = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    assert abs(int(grey[150, 300]) - int(grey[50, 50])) < 12  # nearly the wall's brightness
    e = edge_strength(img, bgr=False, width=200)
    ys, xs = np.nonzero(e)
    k = 200 / 640.0
    assert len(xs) > 100
    near = (np.abs(xs - 200 * k) < 3) | (np.abs(xs - 400 * k) < 3)
    near |= (np.abs(ys - 100 * k) < 3) | (np.abs(ys - 260 * k) < 3)
    assert near.mean() > 0.95  # on the outline, nowhere else
    assert e.max() <= 1.0 and e[e > 0].min() >= 0.5


def test_quality_sets_the_edge_image_width():
    img, _ = shown(shelf())
    for q, w in S.QUALITY.items():
        assert edge_maps(img, False, w)[0].shape[1] == w, q


# ---------------------------------------------------------------- sites


def sites(img, phase, **kw):
    s, _, pull = edge_maps(img, False, 200)
    return sparkle_sites(s, img.shape[1], img.shape[0], phase, pull=pull, **kw)


def test_sites_are_deterministic_and_the_seed_moves_them():
    img, _ = shown(shelf())
    a, b = sites(img, 0.55), sites(img, 0.55)
    assert a is not None and len(a.x) > 3
    assert np.array_equal(a.x, b.x) and np.array_equal(a.a, b.a)
    other = sites(img, 0.55, seed=7)
    assert set(a.cell.tolist()) != set(other.cell.tolist())


def test_sparkles_live_just_behind_the_line():
    img, lay = shown(shelf())
    sh = img.shape[0]
    alive = 0
    for phase in (0.3, 0.5, 0.65, 0.8):
        sp = sites(img, phase)
        if sp is None:  # nothing behind the line right now
            continue
        alive += len(sp.x)
        line = phase * (sh - 1)
        age = ((line - sp.y) / sh) % 1.0
        assert (age <= S.LIFE[1] + S.DELAY + 1e-6).all(), phase
        assert (sp.a >= 0).all() and (sp.a <= 1.0).all()
    assert alive > 5


def test_density_caps_the_count_and_zero_is_the_glow_alone():
    img, _ = shown(shelf())
    assert sites(img, 0.5, density=0.0) is None
    for d in (0.5, 1.0, 2.0, 5.0):
        sp = sites(img, 0.5, density=d)
        n = 0 if sp is None else len(sp.x)
        assert n <= min(S.MAX_ANY, round(S.MAX_SPARKLES * min(d, 2.0)))
    lo, hi = sites(img, 0.5, density=0.5), sites(img, 0.5, density=2.0)
    assert len(hi.x) > len(lo.x)


def test_sparkles_hold_still_on_a_still_camera_with_sensor_noise(monkeypatch):
    """Every site alive at once (a life of a whole sweep): from frame to frame of a still
    camera with noise, a sparkle moves well under a pixel, and few appear or vanish."""
    monkeypatch.setattr(S, "LIFE", (0.99, 0.99))
    monkeypatch.setattr(S, "DELAY", 0.0)
    base = shelf()
    moves, flips, seen, prev = [], 0, 0, None
    for k in range(8):
        img, _ = shown(noisy(base, k))
        sp = sites(img, 0.999)
        now = dict(zip(sp.cell.tolist(), zip(sp.x, sp.y, strict=True), strict=True))
        if prev is not None:
            moves += [
                np.hypot(x - prev[c][0], y - prev[c][1]) for c, (x, y) in now.items() if c in prev
            ]
            flips += len(set(now) ^ set(prev))
            seen += len(now)
        prev = now
    assert np.median(moves) < 0.3 and np.percentile(moves, 95) < 1.0 and max(moves) < 3.0
    assert flips / seen < 0.1


def test_sparkles_follow_the_edges_when_the_camera_moves():
    """The scene moved 6 px: the sparkles sit on the moved edges, and those on upright edges
    moved with them (a flat edge's sparkle may slide along it instead)."""
    base = shelf()
    a_img, _ = shown(base)
    b_img, _ = shown(np.roll(base, 6, axis=1))  # 6 source px: 6.75 frame px
    a, b = sites(a_img, 0.6, density=2.0), sites(b_img, 0.6, density=2.0)
    e = edge_strength(b_img, bgr=False)
    k = b_img.shape[1] / float(e.shape[1])
    dist = cv2.distanceTransform((e == 0).astype(np.uint8), cv2.DIST_L2, 3) * k
    on = dist[(b.y / k).astype(int), (b.x / k).astype(int)]
    assert np.percentile(on, 90) < 4.0
    ia = {c: i for i, c in enumerate(a.cell.tolist())}
    dx = [b.x[i] - a.x[ia[c]] for i, c in enumerate(b.cell.tolist()) if c in ia]
    assert len(dx) > 5
    assert np.percentile(dx, 75) > 5.5 and max(dx) < 8.0


# ---------------------------------------------------------------- the layer and the Overlay field


def test_the_layer_pickles_and_draws_at_480_and_720():
    fx = ScanSparkles(0.4, seed=3, density=0.7, quality="low")
    assert pickle.loads(pickle.dumps(fx)) == fx
    for h in (480, 720):
        plain = render(shelf(), Overlay(scanning=0.4), bgr=False, aspect=1.0, height=h)
        lit = render(shelf(), Overlay(scanning=0.4, layers=(fx,)), bgr=False, aspect=1.0, height=h)
        assert lit.shape == (h, h, 3)
        assert (lit >= plain).all()  # light, added
        assert (lit.astype(int) - plain).sum() > 1000


def test_the_overlay_field_draws_it_only_while_scanning_and_nothing_is_selected():
    img = shelf()
    base = render(img, Overlay(scanning=0.45), **SQ)
    on = render(img, Overlay(scanning=0.45, scan_sparkles=True), **SQ)
    assert not np.array_equal(base, on)
    layer = render(img, Overlay(scanning=0.45, layers=(ScanSparkles(0.45),)), **SQ)
    assert np.array_equal(on, layer)  # the field = the layer at the scan's phase
    knobs = render(img, Overlay(scanning=0.45, scan_sparkles=ScanSparkles(0.9, seed=1)), **SQ)
    assert np.array_equal(
        knobs, render(img, Overlay(scanning=0.45, layers=(ScanSparkles(0.45, seed=1),)), **SQ)
    )
    assert np.array_equal(
        render(img, Overlay(scan_sparkles=True), **SQ), render(img, Overlay(), **SQ)
    )
    off = ScanSparkles(enabled=False)
    assert np.array_equal(render(img, Overlay(scanning=0.45, scan_sparkles=off), **SQ), base)
    sel = (Box((70, 120, 160, 228), "food container", True),)
    for ov in (
        Overlay(scanning=0.45, boxes=sel),
        Overlay(scanning=0.45, countdown=Countdown(0.5)),
    ):
        lit = render(img, replace(ov, scan_sparkles=True), **SQ)
        assert np.array_equal(lit, render(img, ov, **SQ))


def test_reduced_motion_is_still_and_has_no_particles():
    img = shelf()
    frames = []
    for phase in (0.1, 0.6):
        out = render(img, Overlay(), **SQ)
        lay = layout_for(img.shape, Overlay(), aspect=1.0, height=720)
        ScanSparkles(phase, reduced_motion=True).draw(Canvas(out, False), lay)
        frames.append(out)
    assert np.array_equal(*frames)
    plain = render(img, Overlay(), **SQ)
    assert (frames[0] >= plain).all() and not np.array_equal(frames[0], plain)


def test_bgr_frames_get_the_same_light():
    img = shelf()
    rgb = render(img, Overlay(scanning=0.5, scan_sparkles=True), **SQ)
    bgr = render(
        img[..., ::-1].copy(),
        Overlay(scanning=0.5, scan_sparkles=True),
        bgr=True,
        aspect=1.0,
        height=720,
    )
    assert np.abs(rgb.astype(int) - bgr[..., ::-1]).max() <= 1


def test_the_worker_draws_the_same_pixels():
    ov = Overlay(scanning=0.52, scan_sparkles=ScanSparkles(seed=2))
    with ProcessRenderer(timeout_s=10.0) as r:
        assert r.alive, r.fallback_reason
        out = r.render(shelf(), ov, **SQ)
    assert np.array_equal(out, render(shelf(), ov, **SQ))


def test_the_effect_is_cheap():
    """Loose (CI machines vary): the laptop measures ~2 ms; under 15 ms median here."""
    img = shelf()
    ts = []
    for k in range(25):
        ov = Overlay(scanning=(k / 25) % 1.0, scan_sparkles=True)
        t = time.perf_counter()
        render(img, ov, **SQ)
        ts.append(time.perf_counter() - t)
    assert np.median(ts[5:]) < 0.015


# ---------------------------------------------------------------- example 11


def test_example_11_preview_renders(tmp_path):
    script = ROOT / "examples" / "11_scan_sparkles" / "preview.py"
    out = subprocess.run(
        [sys.executable, str(script), "--out", str(tmp_path)],
        check=True,
        timeout=240,
        capture_output=True,
        text=True,
    )
    assert "jitter" in out.stdout
    for name in ("sweep.gif", "microwave.gif", "moving.gif", "states.png", "scan_sparkles.png"):
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 300_000, (name, size)
