# 11: Scan sparkles

![Two sweeps over example 06's microwave: the outlines the line passes glow gold and shed glints that fade behind it](out/microwave.gif)

While the golden scan line sweeps down the image, the object outlines it has just passed light
up gold and shed a few small glints that twinkle and fade behind it. It reads as "the robot is
seeing the shapes", and it says the scan is doing something in a phase where the user only
waits. It is an option on the scan line, off by default:

```python
Overlay(scanning=phase, scan_text="Looking inside", scan_sparkles=True)
```

![The same frame four ways: the scan line alone, with sparkles, fewer at low quality, reduced motion](out/states.png)

## What the user sees, phase by phase

The effect only exists in the scanning phase. It ends with the scan.

| Phase | The frame | The engine is doing | It needs from the user |
| --- | --- | --- | --- |
| Scanning (moving to look, or detecting) | the scan line sweeps once per 1.5 s; the edges under it glow gold with a white core, the edges it passed in the last ~0.1 sweep keep a fading gold glow, and 10 to 40 glints twinkle on the strongest outlines just behind it | a planned move to the look pose, then SAM 3 on a pool thread (example 06) | nothing; Stop is on the panel |
| Choosing | no scan line, no gold: boxes, the one selected yellow | waiting for a choice | a flick, a tap, Grab |

Gold is `ROLE_SCAN`, which the style guide allows only while nothing is selectable. The rule is
kept in code: `render()` draws `scan_sparkles` only while `scanning` is set, and drops it when a
box is selected or a countdown runs, so scan gold never sits next to the selected item's yellow.

![Two sweeps over the drawn shelf](out/sweep.gif)

## How it works

All of it happens inside `render()`, from the image already drawn in the frame, so nothing extra
travels with the `Overlay` to the worker. It is drawn just after the image (and after
`exposure.Lift`, so it sees the lifted image) and before the scan line, boxes and bands.

1. **Edges.** The shown image is shrunk to 200 px wide (`quality`: 160 / 200 / 240): halved by
   averaging 2 x 2 blocks, a 5 x 5 Gaussian, then a bilinear resize to the width. Sobel runs on
   its colour channels (the largest channel's gradient per pixel), and Canny runs on those same
   gradients, with thresholds from the frame's own: the strongest 10 % of pixels (`KEEP_PCT`),
   never weaker than `FLOOR` (50). A flat wall has no edges, faint texture and sensor noise stay
   dark, and a red box on a grey wall of the same brightness still has an outline. Only the edge
   pixels get the float work after that. A frame identical to the last one (a still overlay on a
   still camera) reuses its edges.
2. **Glow.** The edge map, blurred, is lit by a profile around the line: a narrow gold glow
   with a white core at the line, and a gold trail that fades over 0.1 of the image height behind
   it. The trail is lit at the edge image's size and scaled up; the rows near the line are lit at
   full height, so the glow stays sharp. Only the rows the light reaches are touched. Upright edges glow fully under the line; flat ones, which the line lights
   along their whole length at once, get 30 %, or the line looks doubled.
3. **Sparkle sites.** The image is cut into 20 px cells (at 720), fixed on the screen. A cell
   crossed by enough edge (0.7 of a cell or more: an outline, not a speck) is a site when a hash
   of (cell, `seed`) says so, 40 % of them at density 1. Whether a site is picked never depends on
   the edge's strength, so sensor noise can't switch a sparkle on and off. Edges near the length
   limit fade in with their length instead.
4. **Where the sparkle sits.** It sits at the gradient-weighted centroid of the edge in its cell.
   On a still camera it holds still, and when the camera moves it rides the edge. A sparkle on an
   upright edge moves with it; one on a flat edge slides along it.
5. **When.** A sparkle is born just after the line passes its cell (a hashed delay up to 0.05
   sweep, so one edge's sparkles don't all start together), brightens over 12 % of its life,
   twinkles in place at its own phase (2.2 twinkles per sweep, about 1.5 Hz) and fades out. It
   lives 0.1 to 0.26 sweep (0.15 to 0.4 s at 1.5 s). Ages are in sweeps, so a faster or slower
   scan keeps the look.
6. **Drawing.** Each glint is a four-ray star (thin rays fading over 10 px, a soft gold halo, a
   white core): an 8-bit sprite, made once per brightness step (96 of them) and added where the
   glint sits. The glow is converted to 8 bits per colour and added the same way. Everything is
   added saturating (`cv2.add`), so it only ever brightens, and overlapping glints add up.

Everything is a function of the fields and the image: no clock, no random state. A worker
process draws the same pixels (tested).

## API added

| Name | What it is |
| --- | --- |
| `Overlay.scan_sparkles` | `False` (default), `True`, or a `ScanSparkles` with knobs (its `phase` is replaced by `scanning`). Drawn only while scanning and nothing is selected |
| `sparkles.ScanSparkles(phase, seed, density, quality, reduced_motion, enabled)` | the layer (frozen, picklable, z 5: over the image and the lift, under the scan line). Use it directly in `layers` with your own phase, or through the field. `density` 0 to 2 (0: the glow alone), `quality` "low" / "medium" / "high", `reduced_motion`: a still glow on the outlines, no particles, `enabled=False`: nothing |
| `sparkles.edge_strength(img, bgr=, width=)` | the edge map used (0 off an edge, 0.5 to 1 on one) |
| `sparkles.edge_maps(img, bgr, width)` | `(strength, upright, pull)`: the edge map, the same weighted by how upright each edge is, and the smooth gradient map that places each sparkle |
| `sparkles.sparkle_sites(strength, sw, sh, phase, seed, density, s, pull=)` | the sparkles alive at `phase`: `Sparkles(x, y, a, cell)` in shown-image px |
| `sparkles.Z_SPARKLES`, `QUALITY` and the look's constants | `LIFE`, `TRAIL`, `CELL_PX`, `MAX_SPARKLES` ... at the top of `sparkles.py` |

**Core change** (small, additive): `render.py` gained the `Overlay.scan_sparkles` field
(default `False`, so every existing frame is unchanged) and three lines in its scan step that
draw `ScanSparkles` before the line. Example 06 turns it on while it detects at the look-in pose
(`preview.py`, `engine_snippet.py`; its `session.gif` and `exit.gif` re-rendered). It stays off
during 06's arm move only to keep `session.gif` under 300 kB: in an engine, turn it on for the
whole scan.

## In an engine

```python
from ramms_ui_tools.feedproc import Scanning
from ramms_ui_tools.sparkles import ScanSparkles

fx = params.get("sparkles", True) and ScanSparkles(
    density=float(params.get("sparkle_density", 1.0)),
    reduced_motion=bool(params.get("reduced_motion", False)),
)


# with the feed process (feedproc.FeedProcess): the scan line moves in the feed process
fp.set_overlay(Scanning(Overlay(scan_text="Looking inside", scan_sparkles=fx), 1.5))
...
fp.set_overlay(Overlay(title="Pick an item", boxes=boxes))  # the scan ends: no gold


# or with a Feed in the engine: a function of the time, called on the feed's thread
def overlay(now):
    if stage == "scan":
        return Overlay(scanning=(now % 1.5) / 1.5, scan_text="Looking inside", scan_sparkles=fx)
    return Overlay(title="Pick an item", boxes=boxes)
```

`engine_snippet.py` has the whole `execute()` with a `Feed` in the engine, with the three
parameters and SAM 3 running while the scan sparkles. `docs/api.md` ("The feed process") has the
feed process's lifecycle (`begin(token)` / `end()` per run).

## Cost

Measured on abra (Jetson Orin, Python 3.10.12, OpenCV 4.11.0), 12-09: a 720 x 720 frame from a
640 x 480 source (the microwave), a new camera frame every time (eight frames of fresh sensor
noise in turn), 120 frames each, `preview.py --bench`, host load average 6 to 7 from other users.
The budget at 24 Hz is 41.7 ms a frame.

| Renderer | Load | Scan line alone (median / p95 / max ms) | With sparkles | The effect (median) |
| --- | --- | --- | --- | --- |
| in-process | idle | 1.38 / 1.42 / 1.54 | 4.64 / 5.61 / 6.06 | +3.3 ms |
| worker (`ProcessRenderer`) | idle | 2.04 / 2.10 / 2.26 | 5.37 / 5.63 / 5.81 | +3.3 ms |
| worker | a busy Python thread | 30.8 / 31.0 / 31.7 | 31.7 / 32.0 / 32.3 | +0.9 ms |
| in-process | a busy Python thread | 88 / 93 / 93 | 685 / 781 / 829 | +597 ms |

The first version cost 13.3 ms on abra idle in-process (+12.4 ms over the scan line), 8.5 ms with
malloc tuned. Its edge step, glow and stamping were rewritten for the Jetson's OpenCV, where every
call costs 3 to 50 us and some (a 3-channel bilinear resize, LUT, scaled multiply) cost 0.35 to
0.6 ms however small the image. The same frame drawn twice (a still camera) costs +1.8 ms, as
its edges are reused.

**Drawn in the engine's own process next to a busy thread, it costs hundreds of ms**: the effect
is a few dozen short cv2 calls, and each waits up to 5 ms for the GIL
([docs/performance.md](../../docs/performance.md)). On the robot, draw it in the feed process
(`feedproc.FeedProcess`): over ROS 2 on abra, with a busy engine thread, the scan with sparkles
kept 24.0 Hz, 7.8 ms a frame (decode to publish), 29 ms from the camera's stamp to the UI's
subscriber.

Stability: on a still camera with sensor noise (sigma 2.5 grey levels), a sparkle moves median
0.13 px, p95 0.55 px, max 3.0 px from frame to frame at 720 (`preview.py` prints it; the first
version: 0.10 / 0.64 / 2.7), and 2 to 5 % of the sparkle brightness appears or vanishes between
frames (example 06's scenes). The rewrite is tested against the first version
(`tests/sparkles_reference.py`): the glow within 16 grey levels everywhere with the old edge
image, and the whole frame within 1 % of pixels.
`moving.gif` is example 06's look-in move with the scan on:

![Example 06's look-in move: the sparkles ride the edges as the camera comes in](out/moving.gif)

## Pitfalls

- **Use the feed process, or at least the worker.** In-process with a busy executor the frame goes
  from a few ms to over half a second (above).
- **Gold is the scan's.** Don't add the layer yourself next to a selection: the `Overlay` field
  refuses that, but a `ScanSparkles` in `layers` can't see the boxes, so it is drawn anyway.
  Prefer the field.
- **Busy scenes.** Thresholds adapt per frame (the strongest 10 %), so a cluttered shelf gets
  many outlines and the cap (160 at density 1) matters. `density=0.5` halves it.
- **Glare and specular highlights** have strong edges and will sparkle. That is honest (the
  camera does see them) but can look busy on a shiny fridge door.
- **Flat edges along the line** (a shelf lip) light along their whole length at once. Their
  glow is cut to 30 %, but they still flash a gold line as the scan passes them.
- **Reduced motion** keeps the scan line sweeping: it is the scan's own indicator. A still scan
  indicator would be a change to the scan line itself, not done here.
- **The first sweep** shows trail sparkles at the bottom before the line has been there: the
  layer knows only the phase, not how many sweeps have run.

## What isn't verified

- Nothing ran on the robot or on a real camera: the scenes are drawn (the package's shelf and
  example 06's microwave). Real images have texture, compression artefacts, glare and motion
  blur. The thresholds (`KEEP_PCT`, `FLOOR`, `MIN_RUN`) are tuned on the drawn scenes only.
- The cost in a real engine on the robot: measured on abra in a ROS container with a fake camera
  and a busy thread standing in for the engine (docs/performance.md), not with the arm, SAM 3 and
  the rest of the stack running.
- Whether users find it helpful or distracting, and whether it reads on the touchscreen at its
  real size. The glints are thin: at half size (the GIFs, drawn at 360) they are still visible,
  but smaller panels were not checked.
- The sensor-noise stability was measured with Gaussian noise, not a real sensor's.

## Prior art, and why not the existing code

- The scan line (`Canvas.scan_line`, `_scan_sprite`) is a fixed gold sprite added on the rows it
  covers. It says "scanning" but knows nothing about the image, and no setting makes it follow
  the shapes. It is kept as is; the sparkles are drawn under it and share its gold.
- `progress.Shimmer` is an indeterminate bar, not an image effect. `exposure.Lift` reads the
  drawn image in a layer, the same pattern used here.
- No edge detector existed in this package. The perception stack's detectors (SAM 3, odom3d) give
  masks and boxes after detection, but the scan runs before there are any, and the sparkles must
  not wait for a service. So this is `cv2.Canny` on the frame, with nothing new from perception.
- The particles are new code: the package had no particle or glint drawing.

## Files

- `preview.py`: renders into `out/`: `sweep.gif` (two sweeps on the shelf, 10 fps, drawn at 360),
  `microwave.gif` (two sweeps into example 06's microwave), `moving.gif` (06's look-in move, the
  camera easing in), `states.png` (four ways, 360 each), `scan_sparkles.png` (720 x 720). It
  prints the jitter under sensor noise. `--process` draws in a worker; `--bench` prints the cost
  table.
- `engine_snippet.py`: a reference `execute()` with the three parameters, the scan during SAM 3
  and the scan ending when there is something to choose. It needs the RAMMP stack and is not
  imported by the tests.
- The package: `ramms_ui_tools.sparkles` (new), `render.Overlay.scan_sparkles` (the core change
  above). Tests: `tests/test_sparkles.py`.

```bash
uv run --python 3.10 --with-editable . python examples/11_scan_sparkles/preview.py [--process] [--bench]
```

The GIFs are 28 to 30 frames at 10 fps, and keep `ROLE_SCAN`, white and the gold between
them in their palette (`keep=`), so the glow and the glints survive quantisation.
