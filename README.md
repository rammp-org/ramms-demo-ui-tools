# ramms-demo-ui-tools

Example touchscreen UIs for RAMMP capability engines, and the style guide every team follows when
an engine draws its own frame on RammpUI's camera overlay.

![The building blocks: one still from each example, 00 to 05](docs/img/showcase.png)

![The task examples: one still from each, 06 to 10](docs/img/showcase_tasks.png)

![11 to 13: scan sparkles, what the robot thinks, where to park](docs/img/showcase_more.png)

Contents: [The idea](#the-idea) · [Examples](#examples) · [Task examples](#task-examples) ·
[Style guide](#style-guide) · [Performance](#performance) · [Quick start](#quick-start) ·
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
README. 00 to 05 are the building blocks; 06 to 10 ([Task examples](#task-examples)) put them
together for whole kitchen tasks.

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

## Task examples

Whole tasks, built from the blocks above and a task module or two in the package (08 shares
07's).

### 06 Peering into a microwave

The arm looks into the open microwave, SAM 3 finds what is inside, the user picks one and presses
Grab.

![The arm looks in, three items appear, a flick picks the mug, a tap on the edge tab picks the food container, a flick picks the bowl, Grab](examples/06_microwave_peer/out/session.gif)

- A dim cavity is lifted (`exposure.Lift`) on the camera image only, measured inside the
  cavity's mask, so bands, boxes and the dial keep their colours.
- Items out of view get tappable tabs at the image's edge; an item cut by the door frame gets
  its box continued, dashed, past the cut.
- "It may be hot" is a panel warning beside Grab, never a yellow thing in the image.

[examples/06_microwave_peer](examples/06_microwave_peer/README.md)

### 07 Feeding

The arm brings a bite to the user's mouth; the screen's first job is that the user is never
surprised.

![One bite: a piece chosen by flick and tap, picked up, brought over, an open mouth, closer, the bite, back, Done eating by the stick, let go, driving](examples/07_feeding/out/feeding.gif)

- The user may pick the piece (a tap or a flick); the engine's own pick is preselected, so Feed
  a bite alone does what rammp-feeding does today.
- The info band says what the arm is doing: coming over, waiting, coming to you, holding still,
  moving away, with a track that shows how close it will come.
- A word for the face camera (No face, Face seen, Mouth open), never a mesh on the face; any
  direction held 0.5 s stops the arm.

[examples/07_feeding](examples/07_feeding/README.md)

### 08 Drinking

The arm brings a cup to the mouth, holds it for a sip and takes it back, saying it stays level.

![A drink: find the cup, grip and lift it, Give me a sip, the drink comes over level, a face, an open mouth, closer, the sip with its countdown, back, put the cup down, let go, driving](examples/08_drinking/out/drinking.gif)

- The same approach band and stop as 07 (`transfer`), with the cup's words: "Coming over,
  level", "Stopped, cup level".
- "Back in 4 s" counts the sip down, so the cup never leaves the lips unannounced.
- A stop holds where the arm is; putting the cup down is the user's choice, and it backs away
  first.

[examples/08_drinking](examples/08_drinking/README.md)

### 09 Where on the table

The arm holds an item; the user taps where on the table it goes, or steps through spots with the
stick.

![Taps refused in words, a tap that fits, two nudges, Place here, the place, on the table](examples/09_table_place/out/tap.gif)

- The free area is shaded on the scene camera's image and the item's footprint drawn in
  perspective where it would go.
- A tap that doesn't fit says why in words: On the plate, Too close to the cup, Out of reach.
- A tap is a ray to the table plane, stopped by anything standing on it, checked on a 1 cm
  top-view grid.

[examples/09_table_place](examples/09_table_place/README.md)

### 10 Drive to a spot

Shows the seated driver where to park the chair for a task, in words a power chair can follow.
It never drives.

![A simulated driver follows the words from 2 m away to the spot in front of the fridge: aim, drive, the zone on the floor, stop short, creep in, parked, Start](examples/10_drive_to_spot/out/drive.gif)

- The spot is a yellow zone on the floor and on a chair-up mini-map; the band gives the next one
  or two moves ("▶ turn right · ▲ 2 m forward").
- The words never ask for a sideways move; a simulated driver parked from all 47 starts tried.
- Parked is a tick and a word, and only then does the panel offer the task's button.

[examples/10_drive_to_spot](examples/10_drive_to_spot/README.md)

### 11 Scan sparkles

An optional finish for the scan line: the outlines it passes glow gold and shed small glints
that twinkle and fade behind it, so the scan reads as the robot picking out shapes.

![The scan line sweeps a dim microwave; the outlines it passes glow gold and twinkle, then fade](examples/11_scan_sparkles/out/microwave.gif)

- Edges come from the frame already drawn (a light edge pass on a small copy), and each glint is
  pinned to its edge by a hash, so it doesn't jitter on a live feed and rides the edges when the
  camera moves.
- Turned on with `Overlay(scanning=..., scan_sparkles=True)`; it shows only while scanning and
  is dropped once anything is selected, so the gold never sits beside the selected yellow.
  `reduced_motion` gives a still edge glow; `density` and `quality` trim it.
- About 3.3 ms a frame at 720 on abra (the Jetson Orin). Draw it in the feed process or a worker:
  in-process under a busy Python thread it waits on the GIL (see
  [docs/performance.md](docs/performance.md)).

[examples/11_scan_sparkles](examples/11_scan_sparkles/README.md)

### 12 What the robot thinks

Draws the world model the arm plans around (the fridge's collision boxes, the items, the selected
one in yellow) over the wrist camera's image, the front the camera measured as a white outline,
and how far apart they are, so a model in the wrong place is visible at a glance.

![The fridge model drawn over the wrist view: fitting, then 0.31 m off with the measured front visible, then the top view toggled on and off](examples/12_robot_model/out/robot_model.gif)

- Real 3D projection of the boxes the engine already sends the planner
  (`world.cuboids_from_obstacles`), cut at the near plane, not dropped.
- **Warn only:** the pill reads "Model vs camera · 0.31 m" in a neutral colour; no threshold is
  set yet (`warn_above_m=None`) and nothing holds the arm.
- A top view (fridge, door, items, chair, arm, camera cone, grab target) is off by default and
  toggled by a panel button.

[examples/12_robot_model](examples/12_robot_model/README.md)

### 13 Where to park, from the success data

One tool for every task's "drive here first": it loads where a task succeeds (Caelin's planning
grids, robot runs added later), works out how precisely the chair has to be placed, and shows the
driver a yellow box on the floor to park inside, sized from that data.

![The chair drives up to the fridge: a roomy box on the floor, the map with the same box, then Parked](examples/13_placement_zone/out/floorbox_fridge.gif)

- **The box is the chair grown by the data's slack:** roomy for the fridge (1.32 × 0.98 m, the
  chair is 1.20 × 0.68), snug for the microwave (1.24 × 0.78). Its size says how precise to be.
- **Parked means inside the zone where every requested task succeeds,** with a margin for
  measurement noise and hysteresis, not on one point: 9 cm off and 4° turned is parked at the
  fridge and corrected at the microwave. The words name only the moves the data says matter.
- The scene camera sees the box while approaching; the "From above" card draws the same box for
  the last stretch under the footrests. Tight tasks hand off to the wrist camera's line-up ghost
  (Swapnil's look, `zone` or `gauges`) for the final centimetres.
- When no spot works for every task (the microwave's close, in the sim data) it says so and
  offers the rest. The data is sim planning only so far.

[examples/13_placement_zone](examples/13_placement_zone/README.md)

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

Drawing a frame takes 2 to 14 ms on abra (the Jetson Orin), idle; the problem is the GIL. Over ROS
2 on abra, with rclpy and one busy Python thread in the engine:

| Where the feed runs                                   | Rate    | Camera stamp to UI, median | Frame      |
| ----------------------------------------------------- | ------- | -------------------------- | ---------- |
| in the engine's process (`InProcessRenderer`)         | 0.8 Hz  | 1278 ms                    | 1087 ms    |
| a `Feed` in the engine, drawn in a worker (default)   | 20.5 Hz | 83 ms                      | 45 ms      |
| the feed process (`feedproc.FeedProcess`)             | 24.0 Hz | 29 ms                      | 7.8 ms     |

(Scan line with sparkles, a fake 640 x 400 camera at 30 Hz, 720 x 720 frames.) glibc's malloc
also handed every frame's memory back to the kernel and faulted it in again; the worker and the
feed process now tune it (`malloc.tune_malloc()`). The recommended setup, the numbers and the
benchmarks: [docs/performance.md](docs/performance.md).

## Quick start

```bash
uv run --python 3.10 --with-editable . python examples/00_canvas/preview.py      # renders examples/00_canvas/out/
uv run --python 3.10 --with-editable . python examples/05_control_guides/preview.py --process  # in a worker process
uv run --python 3.10 --with-editable . python tools/render_style_guide.py         # docs/img/ for the guide
uv run --python 3.10 --with-editable . python tools/render_showcase.py            # docs/img/showcase*.png
uv run --python 3.10 --with-editable . --with pytest pytest                      # the tests
uvx ruff check . && uvx ruff format --check .                                    # lint
uv run --python 3.10 --with-editable . python tools/bench_gil.py                 # draw time under GIL load
uv run --python 3.10 --with-editable . python tools/bench_examples.py            # every example's frame
uv run --python 3.10 --with-editable . python tools/bench_feed.py                # the feed, three ways, no ROS
```

## Using it in an engine

- **Install from git** in the engine's image:
  `pip install "ramms-ui-tools @ git+ssh://git@github.com/rammp-org/ramms-demo-ui-tools.git"`
  (pin a commit or tag). Its dependencies are numpy, opencv-python-headless and pillow.
- **Image taps need `capability_engine` from `dev`** (rammp-kitchen-capability-engines): that is
  where `ctx.poll_ui_event()` returns `image_tapped` events. Everything else works with the
  released one.
- **Run the feed in its own process**: `feedproc.FeedProcess(RosTransport(camera_topic))` once
  in the engine's `__init__`, `begin(token)` / `end()` per run; the engine only sends the overlay
  state ([docs/api.md](docs/api.md#the-feed-process-feedproc)). A `Feed` in the engine
  (`ros.overlay_feed`) draws in a worker of its own by default; never draw in the engine's
  process on the robot. Both start with `spawn`, so a script keeps its top-level work under
  `if __name__ == "__main__":`. Overlays, programs and layers must pickle (module-level frozen
  dataclasses, no lambdas).
- **Malloc**: add `ENV MALLOC_MMAP_THRESHOLD_=33554432 MALLOC_TRIM_THRESHOLD_=268435456
  MALLOC_TOP_PAD_=67108864` to the image ([docs/performance.md](docs/performance.md)).
- The wiring (`ros.overlay_feed`, `ros.subscribe_camera`, `RunUI`, `Heartbeat`, the tap loop) is in
  each example's `engine_snippet.py`; [docs/api.md](docs/api.md) has the details.

## Font

Lexend SemiBold, RammpUI's HUD font, is the default. Quicksand Bold (the fridge feed's first font)
stays selectable with `style.set_font("quicksand")` or `RAMMS_UI_FONT=quicksand`, set before the
renderer starts. Both are bundled under the SIL OFL. All engines on a robot use the same one.

![The same frame in Lexend SemiBold and in Quicksand Bold, and the three text sizes](docs/img/fonts.png)

## What's not verified yet

- **No example has run on the robot or against the engines it is for** (rammp-feeding,
  rammp-drinking, microwave_grab, place_container). The previews are offline on drawn stand-in
  scenes, 10's driver is simulated, and the engine snippets need the RAMMP stack and aren't run
  by the tests. Only the fridge shelf view they were taken from has run on the chair.
- **Hooks the tasks assume don't exist yet**: rammp-feeding and rammp-drinking publish no stage
  or face callbacks and use no stick; microwave_grab's `take_out` doesn't take a chosen item.
- **SAM 3's mask encoding**: `masks_from_labels` reads `ObjectDetections.label_image` as a
  mono16 / 16UC1 image of `mask_id`s, tested on synthetic messages only. 06's cavity and item
  prompts were not seen on the wrist camera.
- **RammpUI's taps**: the `image_size` it reports and what counts as a tap (moved under 20 units,
  lifted within 0.6 s) come from reading its source, not from the touchscreen. How it shows a
  `style="warning"` panel (06) is not seen either.
- **The touchscreen's physical size**, which the 28 px minimum rests on; the guide's table covers
  10 to 15.6 inch screens. Measure it before a demo depends on it.
- **Numbers chosen, not measured with people**: the 0.5 s hold to stop near the face (07, 08),
  the lift's gain and gamma (06), 10's fridge spot, tolerance and chair footprint. Whether a
  seated driver reads 10's zone and map easily, and whether users want their own face on the
  touchscreen (07, 08), are questions for users.
- **Geometry from calibration**: 09's free area and 10's zone are only as good as the scene
  camera's extrinsics; 09's "On the cup" for a tap on its side needs aligned depth.
- **The feed after a Stop**: the orchestrator closes it when the action ends, so 07 and 08's
  Stopped frame shows only while the run is alive.
- **The worker process with a shorter switch interval** (`w+sw` in docs/performance.md) wasn't
  measured on abra.
- **The feed process on the robot**: measured over ROS 2 on abra in one container (a fake camera,
  a busy thread for the engine, localhost DDS), not with the real wrist camera, the full stack, a
  `--network host` container or RammpUI showing it. Not yet seen: the engine getting its session
  token (`capability_engine` keeps it private), the panel shown while the frames come from another
  node, tf in the feed process (`RosTransport(tf=True)`, untested), and the process's start and
  exit alongside the engine's under sheppy.
- RammpUI's own progress bar colour and its HUD's Lexend weight are assets, not code; the guide's
  values are chosen, not matched ([Sources](docs/STYLE_GUIDE.md#sources-and-what-was-not-adopted)).

The look and the examples are taken from `fridge_peering_mode`'s shelf view
(rammp-kitchen-capability-engines, PR #153).
