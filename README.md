# ramms-demo-ui-tools

Example touchscreen UIs for RAMMP capability engines, and the style guide every team follows when
an engine draws its own frame on RammpUI's camera overlay.

![One still from each example, 00 to 05](docs/img/showcase.png)

Contents: [The idea](#the-idea) · [Examples](#examples) · [Style guide](#style-guide) ·
[Performance](#performance) · [Quick start](#quick-start) ·
[Using it in an engine](#using-it-in-an-engine) · [Font](#font) ·
[What's not verified yet](#whats-not-verified-yet)

## The idea

RammpUI shows whatever image an engine streams as its engine overlay camera. That image does not
have to be the raw camera: the engine draws its own square frame (a title band, the camera image
with boxes and labels, an info band) 24 times a second and publishes it with
`ctx.publish_overlay_image()`. RammpUI's panel beside the feed carries the buttons
(`capability_ui.RunUI.send`). A tap on the feed comes back to the engine as pixels of the frame
it drew, which `feed.to_source()` maps to camera pixels.

```mermaid
flowchart LR
    cam[Wrist camera topic] --> feed["Feed (24 Hz thread)"]
    eng[Engine loop: Overlay] --> feed
    feed --> render["render() in a worker process"]
    render --> pub["ctx.publish_overlay_image()"]
    pub --> ui["RammpUI: engine overlay camera"]
    ui -- tap --> bridge[UI bridge]
    bridge -- "image_tapped {tap_point, image_size}" --> poll["ctx.poll_ui_event()"]
    poll --> map["feed.to_source(): camera px"]
    map --> eng
```

The package is `ramms_ui_tools` (`src/`): numpy, OpenCV and PIL, no ROS at import.
[docs/api.md](docs/api.md) has the API.

## Examples

Each example has a pure module in the package, a `preview.py` that renders it offline on a drawn
stand-in camera image, an `engine_snippet.py` showing the wiring in a `CapabilityEngine`, and a
README.

### 00 The feed as a canvas

The frame itself: bands, boxes, a scan line, a pan, hints, a hold-to-exit countdown.

![A scan, a pan following the selection, a hold-to-exit countdown](examples/00_canvas/out/canvas.gif)

- `Overlay` says what a frame shows; `render()` draws it; layers add anything else.
- `Feed` draws on its own thread, only when something changed or the overlay is animated.
- A small layer (`CameraTag`) is the hook every other example builds on.

[examples/00_canvas](examples/00_canvas/README.md)

### 01 Tap to pick a mask

One SAM 3 Detect on a frozen frame; a tap on the feed picks the mask under the finger.

![Taps on the feed pick masks; a miss keeps the pick; a tap just beside the bowl still picks it](examples/01_tap_pick_mask/out/tap_pick.gif)

- A tap maps from frame pixels to camera pixels through the frame's layout (letterbox, crop).
- The smallest mask containing the tap wins, else the nearest within a fingertip (32 px at 720).
- The picked mask is the one yellow thing; the tap ripple is white.

[examples/01_tap_pick_mask](examples/01_tap_pick_mask/README.md)

### 02 Tap two corners

Two taps draw a box; it resolves to SAM 3's best mask in it, or a depth cut at its centre.

![Two corners round the can give SAM 3's mask; two round the apple give a depth cut](examples/02_tap_two_corners/out/two_corners.gif)

- RammpUI sends no drags, so a box is two taps; a third starts again.
- The box is white (the user's tool), what it found is yellow (the selection).
- The depth cut needs depth aligned to colour, from the same instant.

[examples/02_tap_two_corners](examples/02_tap_two_corners/README.md)

### 03 Loading bars

How far an action has got, in the panel's native bar and on the feed.

![A four-step action: checklist, estimated bar, a wait pill while SAM 3 overruns](examples/03_loading_bars/out/action.gif)

- `panel_progress` needs an explicit scale: the bridge says 0 to 1, a mock widget uses 0 to 100.
- Estimates from measured step times never go backwards and never reach 100 % early.
- Bars, spinners and the checklist are `ROLE_PROGRESS` blue, never yellow; `Heartbeat` keeps the
  orchestrator's 120 s timeout fed.

[examples/03_loading_bars](examples/03_loading_bars/README.md)

### 04 Bounding boxes

Labels that never collide, and 3D boxes reprojected every frame so they stay on objects while the
camera moves.

![The camera pans and approaches; the boxes stay on the objects](examples/04_bounding_boxes/out/moving.gif)

- Labels are placed together; one set away from its box gets a leader line to it.
- Selected yellow, others blue, optionally dimmed; an arrow at the edge for a selected item out of
  view.
- Boxes come from 3D (`Box3D`) and each frame uses the camera pose at that frame's stamp.

[examples/04_bounding_boxes](examples/04_bounding_boxes/README.md)

### 05 Control guides

Who has the joystick, what each direction does now, what the engine waits for, how to get out.

![Driving, the engine takes the stick, choose, wait for Grab, hold to exit, let go, driving again](examples/05_control_guides/out/session.gif)

- A chip in the title band says who has the stick; a dial shows each direction's meaning, in the
  corner that hides the fewest boxes.
- Exit by the stick alone always works (a 1.5 s hold); driving comes back only with the stick
  centred.
- `GuideModel` turns the base's state, the engine's phase and the stick into the guide and events.

[examples/05_control_guides](examples/05_control_guides/README.md)

## Style guide

[docs/STYLE_GUIDE.md](docs/STYLE_GUIDE.md) is the rule set for every engine's frame, so the user
sees one UI, not one per team. Its images are drawn by the package's renderer
(`tools/render_style_guide.py`).

![Every colour token: swatch, hex, role, source, and the text that goes on it](docs/img/palette.png)

The three rules everyone must follow:

1. **One yellow thing.** Yellow marks only the selected item or a hold the user is doing (the
   countdown). Not titles, progress, warnings or decoration.
2. **Text at least 28 px** in a 720 px frame, in the guide's pairs only (white on slate or blue,
   dark on yellow: all 4.5:1 or more).
3. **Roles, not hex.** Draw with `style.ROLE_*` (or the tokens), never a raw colour.
   `tests/test_style.py` fails on a raw colour literal in the package.

![Do and don't, side by side](docs/img/do_dont.png)

## Performance

Drawing a frame in Python takes 1 to 3 ms; the problem is the GIL. With one other busy Python
thread in the engine, the same frame took 650 to 790 ms on abra (the Jetson Orin), and about 20 ms
when drawn in a worker process (`make_renderer(process=True)`). Numbers and the benchmark:
[docs/performance.md](docs/performance.md).

## Quick start

```bash
uv run --python 3.10 --with-editable . python examples/00_canvas/preview.py      # renders examples/00_canvas/out/
uv run --python 3.10 --with-editable . python examples/05_control_guides/preview.py --process  # in a worker process
uv run --python 3.10 --with-editable . python tools/render_style_guide.py         # docs/img/ for the guide
uv run --python 3.10 --with-editable . python tools/render_showcase.py            # docs/img/showcase.png
uv run --python 3.10 --with-editable . --with pytest pytest                      # the tests
uvx ruff check . && uvx ruff format --check .                                    # lint
uv run --python 3.10 --with-editable . python tools/bench_gil.py                 # draw time under GIL load
```

## Using it in an engine

- **Install from git** in the engine's image:
  `pip install "ramms-ui-tools @ git+ssh://git@github.com/rammp-org/ramms-demo-ui-tools.git"`
  (pin a commit or tag). Its dependencies are numpy, opencv-python-headless and pillow.
- **Image taps need `capability_engine` from `dev`** (rammp-kitchen-capability-engines): that is
  where `ctx.poll_ui_event()` returns `image_tapped` events. Everything else works with the
  released one.
- **Draw in a worker process**: `renderer = make_renderer(process=True)` once, `close()` in a
  `finally`. It starts with `spawn`, so a script that uses it keeps its top-level work under
  `if __name__ == "__main__":`. Overlays and layers must pickle (module-level frozen dataclasses,
  no lambdas).
- The wiring (`ros.overlay_feed`, `ros.subscribe_camera`, `RunUI`, `Heartbeat`, the tap loop) is in
  each example's `engine_snippet.py`; [docs/api.md](docs/api.md) has the details.

## Font

Lexend SemiBold, RammpUI's HUD font, is the default. Quicksand Bold (the fridge feed's first font)
stays selectable with `style.set_font("quicksand")` or `RAMMS_UI_FONT=quicksand`, set before the
renderer starts. Both are bundled under the SIL OFL. All engines on a robot use the same one.

![The same frame in Lexend SemiBold and in Quicksand Bold, and the three text sizes](docs/img/fonts.png)

## What's not verified yet

- **No example has run on the robot.** The previews are offline on a drawn stand-in image; the
  engine snippets need the RAMMP stack and aren't run by the tests. Only the fridge shelf view
  they were taken from has run on the chair.
- **SAM 3's mask encoding**: `masks_from_labels` reads `ObjectDetections.label_image` as a
  mono16 / 16UC1 image of `mask_id`s, tested on synthetic messages only, not on a real Detect.
- **RammpUI's taps**: the `image_size` it reports and what counts as a tap (moved under 20 units,
  lifted within 0.6 s) come from reading its source, not from the touchscreen.
- **The touchscreen's physical size**, which the 28 px minimum rests on; the guide's table covers
  10 to 15.6 inch screens. Measure it before a demo depends on it.
- **The worker process with a shorter switch interval** (`w+sw` in docs/performance.md) wasn't
  measured on abra.
- RammpUI's own progress bar colour and its HUD's Lexend weight are assets, not code; the guide's
  values are chosen, not matched ([Sources](docs/STYLE_GUIDE.md#sources-and-what-was-not-adopted)).

The look and the examples are taken from `fridge_peering_mode`'s shelf view
(rammp-kitchen-capability-engines, PR #153).
