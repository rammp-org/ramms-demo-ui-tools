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

1. **Edges.** The shown image is shrunk to 200 px wide (`quality`: 160 / 200 / 240) with a
   resize to twice that and a `pyrDown`. Canny runs on its colour channels, with thresholds from
   the frame's own gradients: the strongest 10 % of pixels, never weaker than a fixed floor. A
   flat wall has no edges, faint texture and sensor noise stay dark, and a red box on a grey wall
   of the same brightness still has an outline.
2. **Glow.** The edge map, blurred and scaled up, is lit by a profile around the line: a narrow
   gold glow with a white core at the line, and a gold trail that fades over 0.1 of the image
   height behind it. Upright edges glow fully under the line; flat ones, which the line lights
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
   white core). All of them are stamped with one `np.bincount` per colour. The light is added
   saturating (`cv2.add`), so it only ever brightens.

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
from ramms_ui_tools.sparkles import ScanSparkles

fx = params.get("sparkles", True) and ScanSparkles(
    density=float(params.get("sparkle_density", 1.0)),
    reduced_motion=bool(params.get("reduced_motion", False)),
)


def overlay(now):  # the feed's thread
    if stage == "scan":
        return Overlay(scanning=(now % 1.5) / 1.5, scan_text="Looking inside", scan_sparkles=fx)
    return Overlay(title="Pick an item", boxes=boxes)  # the scan ends: no gold
```

`engine_snippet.py` has the whole `execute()`, with the three parameters and SAM 3 running while
the scan sparkles.

## Cost

720 x 720 frame, 640 x 480 source (the microwave), Apple M4 Pro, Python 3.10, OpenCV 5.1, 120
frames each, `preview.py --bench`. The budget at 24 Hz is 41.7 ms a frame.

| Renderer | Load | Scan line alone (median / p95 / max ms) | With sparkles | The effect (median) |
| --- | --- | --- | --- | --- |
| in-process | idle | 0.44 / 0.52 / 0.54 | 2.54 / 2.83 / 3.18 | +2.1 ms |
| worker (`ProcessRenderer`) | idle | 0.56 / 0.60 / 0.65 | 2.65 / 2.94 / 3.09 | +2.1 ms |
| worker | a busy Python thread | 19.2 / 25.4 / 25.8 | 21.7 / 28.1 / 31.5 | +2.5 ms |
| in-process | a busy Python thread | 74 / 82 / 86 | 625 / 761 / 829 | +550 ms |

About 2 ms a frame, the same in the worker, and the worker under load stays inside the budget.
**Drawn in the engine's own process next to a busy thread, it costs hundreds of ms**: the effect
is ~100 short numpy and cv2 calls, and each waits up to 5 ms for the GIL
([docs/performance.md](../../docs/performance.md)). So turn it on only with
`make_renderer(process=True)`, which every engine should use anyway. Not measured on abra (the
Jetson draws about 3x slower idle: expect ~6 ms in the worker).

Stability: on a still camera with sensor noise (sigma 2.5 grey
levels), a sparkle moves median 0.10 px, p95 0.64 px, max 2.7 px from frame to frame at 720 (`preview.py` prints it), and
2 to 5 % of the sparkle brightness appears or vanishes between frames (example 06's scenes).
`moving.gif` is example 06's look-in move with the scan on:

![Example 06's look-in move: the sparkles ride the edges as the camera comes in](out/moving.gif)

## Pitfalls

- **Use the worker.** In-process with a busy executor the frame goes from tens of ms to over half
  a second (above).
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
- The cost on abra (Jetson Orin) and in an engine with rclpy running.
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
