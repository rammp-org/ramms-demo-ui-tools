# API

`ramms_ui_tools` is pure Python (numpy, opencv-python-headless, pillow). Nothing imports ROS at
import time; `ramms_ui_tools.ros` imports rclpy and sensor_msgs inside the functions that need
them.

## Modules

| Module     | Names                                                                                                                                                                     | Purpose                                                                               |
| ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------- |
| `style`    | `ROLE_SELECTED`, `ROLE_ITEM`, `ROLE_SURFACE`, `ROLE_TEXT`, `ROLE_TEXT_ON_ACCENT`, `ROLE_PROGRESS`, `ROLE_EXIT`, ... (`ROLE_*`)                                            | What each colour is for: draw with these ([STYLE_GUIDE.md](STYLE_GUIDE.md))           |
|            | `BAND`, `LETTERBOX`, `ITEM_BLUE`, `ACCENT_YELLOW`, `DARK_TEXT`, `WHITE`, `SCAN_GOLD`, `SUCCESS`, `WARNING`, `ERROR`, `OFF`, ...                                           | RammpUI colour tokens (RGB), each with its source                                     |
|            | `TEXT_TITLE`, `TEXT_HINT`, `TEXT_LABEL`, `TEXT_MIN`, `BAND_H`, `NOMINAL_H`                                                                                                | Text sizes and band height in px at the 720 px reference height                       |
|            | `contrast(a, b)`, `TEXT_PAIRS`, `NOT_TEXT_PAIRS`, `token(name)`, `hex_of(rgb)`                                                                                            | WCAG contrast; the text pairs the guide allows and forbids                            |
|            | `font(px)`, `text_alpha(text, px)`, `font_name()`, `set_font(name)`, `font_choice()`                                                                                      | Lexend SemiBold (default) or Quicksand Bold, bundled; text rendered once and cached   |
| `frame`    | `Layout`, `compute_layout(...)`, `frame_size(...)`, `fit_region(...)`                                                                                                     | The frame's geometry and the source / frame mapping (taps)                            |
| `canvas`   | `Canvas`, `ARROWS`                                                                                                                                                        | Drawing primitives in RammpUI's style, for layers                                     |
| `render`   | `Overlay`, `Box`, `Countdown`, `render(...)`, `layout_for(...)`, `Layer`, `Z_*`                                                                                           | What a frame shows, drawing it, and the layer hook                                    |
| `pan`      | `crop(...)`, `CropTween`, `CropFollow`, `ease_in_out`                                                                                                                     | A digital pan: which part of the source to show, moved smoothly                       |
| `feed`     | `Feed`, `STAGES`                                                                                                                                                          | The drawing thread: newest source + newest overlay, at a set rate, timed per stage    |
| `process`  | `ProcessRenderer`, `InProcessRenderer`, `make_renderer(process)`                                                                                                          | Drawing in a worker process (off the GIL), or in-process, same interface              |
| `ros`      | `image_array`, `image_data`, `image_msg`, `overlay_feed`, `subscribe_camera`, `tap_of`, `Heartbeat`                                                                       | sensor_msgs/Image to and from numpy, the feed on an engine's ctx, taps, the heartbeat |
| `feedproc` | `FeedProcess`, `RosTransport`, `Scanning`, `FrameInfo`, `FakeTransport`, `FakeCamera`, `NO_TOKEN`                                                                         | The whole feed (camera, draw, publish) in a process of its own                        |
| `malloc`   | `tune_malloc()`, `ENV_LINES`                                                                                                                                              | glibc keeps a frame's memory (the worker and feed process call it)                    |
| `sparkles` | `ScanSparkles`, `edge_strength`, `edge_maps`, `sparkle_sites`                                                                                                             | Gold glints on the edges the scan line passes (example 11)                            |
| `preview`  | `stand_in`, `stand_in_face`, `write_png`, `write_gif(..., keep=)`, `write_mp4`, `in_rammpui`, `time_frames`                                                               | Offline previews of a look, no robot                                                  |
| `boxes`    | `Item`, `Boxes`, `draw_items`, `place_labels`, `leader_line`, `Box3D`, `project_box3d`, `cuboid_edges`, `reproject`, `BoxFollow`, `FramePicker`, ...                      | Labels that never collide, leaders, dimming; 3D boxes on a moving camera (example 04) |
| `progress` | `panel_progress`, `FRACTION`, `PERCENT`, `Steps`, `StageTimer`, `estimate`, `ProgressBar`, `Shimmer`, `WaitPill`, `Checklist`                                             | The panel's progress dict and progress on the feed (example 03)                       |
| `taps`     | `detect_on_frame`, `masks_from_labels`, `pick_mask`, `TwoCorners`, `best_in_box`, `depth_cut`, `MaskPicker`, `BoxPicker`, `MaskLayer`, `CornerBox`, `TapRipple`, `Finger` | Taps on the feed: pick a mask, box an object (examples 01, 02)                        |
| `gestures` | `GestureParams`, `StickInput`, `Centred`, `FreshStick`, `Event`, `direction`, `LEFT`, `RIGHT`, `UP`, `DOWN`                                                               | The joystick as a selector: flicks, hold to exit, centred (pure)                      |
| `guides`   | `Phase`, `GuideModel`, `guide_for`, `Guide`, `base_state`, `avoid_boxes`, `OwnerChip`, `StickDial`, `FillBand`, `PressBand`, `MessageBand`                                | Who has the stick, what each direction does, what the engine waits for (example 05)   |
| `exposure` | `Levels`, `levels_of`, `lut_distance`, `LevelsFollow`, `Lift`                                                                                                             | A dim interior made legible: a tone curve on the camera image only (example 06)        |
| `peer`     | `Found`, `Choice`, `cut_sides`, `edge_tabs`, `EdgeTabs`, `CutMarks`, `title_for`, `panel_for`                                                                            | Choosing an item seen through an opening: tabs for items out of view, cut marks (06)  |
| `transfer` | `Approach`, `FaceStatus`, `OpenMouth`, `stop_phase`, `compose`, `track_position`, `closeness`, `row_steps`, `left_to_right`                                              | The arm coming toward the user with food or a drink (examples 07, 08)                 |
| `place`    | `Plane`, `Camera`, `Footprint`, `Obstacle`, `PlaceMap`, `Verdict`, `PlacePicker`, `FreeArea`, `SpotDots`, `Ghost`, `ray_plane`, `look_at`, `reason_words`               | Where on the table: a tap or the stick to a checked spot on the table plane (09)      |
| `parking`  | `Pose2D`, `Face`, `Spot`, `Tolerance`, `Reasons`, `ParkModel`, `Parking`, `floor_zone`, `FloorZone`, `MiniMap`, `StatusPill`, `project_polygon`, ...                    | Showing a seated driver where to park the chair for a task, guide only (example 10)   |
| `world`    | `Cuboid`, `cuboids_from_obstacles`, `Front`, `front_gap`, `Scene`, `ModelWire`, `MeasuredFront`, `GapPill`, `TopView`, `FollowCamera`                                   | The robot's world model over the camera, and how far it is from what was measured (12) |
| `placement` | `PlacementData`, `load_placement`, `convert_grid_results`, `PlacementRegion`, `Margin`, `Slack`, `RegionSpot`, `grown_box`, `GEN15`                                     | Where a task succeeds, from data: the zone, its slack, the target, the floor box (13) |
| `lineup`   | `floorbox_overlay`, `is_tight`, `hand_off_now`, `LineUp`, `lineup_overlay`, `Outline`, `SlackBand`, `ZoneTopView`, `SlackGauges`                                        | The line-up frames: the floor box, and the wrist camera's ghost, card or gauges (13)  |

`style` and everything from `frame` to `process` are also importable from `ramms_ui_tools` directly (`from
ramms_ui_tools import Overlay, Box, render, Feed, ProcessRenderer, Layout, ...`). `boxes`,
`progress`, `taps`, `gestures`, `guides`, `exposure`, `peer`, `transfer`, `place`, `parking`,
`world`, `placement` and `lineup` are imported by module (`from ramms_ui_tools.guides import GuideModel, Phase`). Their layers
follow the layer rules below: frozen, picklable, pure.

## The frame

```python
frame = render(image, overlay, bgr=True, aspect=1.0, height=720)  # a new H x W x 3 uint8
```

`image` is never modified; it may be H x W x 3, H x W x 4 (alpha dropped) or grey. `bgr` is the
channel order of the image and of the frame. RammpUI's camera panel is square: use `aspect=1.0`,
`height=720`. Every size in the package is in pixels of a 720 px tall frame and scales with
`height`.

`Overlay` fields (a frozen dataclass; build a new one with `dataclasses.replace`):

| Field                      | Drawn                                                                                       |
| -------------------------- | ------------------------------------------------------------------------------------------- |
| `title`                    | the title band, left                                                                        |
| `boxes`                    | `Box(xyxy, label, selected)`: source pixels; selected is yellow and on top, the rest blue   |
| `hints`                    | the info band, spread evenly, shrunk to fit; `<`, `>`, `^`, `v` words are drawn as arrows   |
| `message`                  | in the info band when there are no hints, else a slate pill at the top of the image         |
| `countdown`                | `Countdown(fraction, text)`: the info band fills yellow from the left; replaces the hints   |
| `scanning`, `scan_text`    | the golden scan line at that phase in [0, 1); `scan_text` is the title while it runs        |
| `crop`                     | the source region to show (x0, y0, x1, y1), widened to the image area's shape               |
| `layers`                   | extra drawing, see below                                                                    |
| `title_band`, `info_band`  | band heights in px at 720 (default 78; 0 removes the band)                                  |

## Layers: drawing more without editing the core

A layer is any object with `draw(canvas, layout)` and, optionally, `z` (default `Z_LAYER`).
`render()` draws them in z order among its own steps:

| z     | Step                                                                 |
| ----- | -------------------------------------------------------------------- |
| 0     | `Z_IMAGE`: letterbox and image                                       |
| 10    | `Z_SCAN`: the scan line                                              |
| 20    | `Z_BOXES`: the boxes                                                 |
| 25    | `Z_LAYER`: a layer's default, over the boxes and under the bands     |
| 30    | `Z_BANDS`: both bands and their text                                 |
| 40    | `Z_MESSAGE`: the message pill on the image                           |

Layers with equal z draw in tuple order. A layer at the default z is clipped by the bands, because
they are drawn over it. To draw in a band (a control guide, a progress bar), use a z above
`Z_BANDS` and leave that band's built-in text empty (no hints, no countdown).

```python
@dataclass(frozen=True)
class Bar:  # a determinate progress bar in the info band
    fraction: float
    z: float = Z_BANDS + 1

    def draw(self, canvas, layout):
        y0 = layout.height - layout.info_h
        pad = canvas.px(24)
        x0, x1 = pad, canvas.w - pad
        yc, h = y0 + layout.info_h // 2, canvas.px(16)
        canvas.round_rect(x0, yc - h // 2, x1, yc + h // 2, h // 2, style.ROLE_PROGRESS_TRACK)
        xf = x0 + (x1 - x0) * min(max(self.fraction, 0.0), 1.0)
        if xf - x0 >= h:
            canvas.round_rect(x0, yc - h // 2, xf, yc + h // 2, h // 2, style.ROLE_PROGRESS)


frame = render(
    image, Overlay(title="Loading", layers=(Bar(0.4),)), bgr=True, aspect=1.0, height=720
)
```

Rules, so a frame drawn in the worker process is the same as one drawn in-process:

- A layer is a plain (preferably frozen) dataclass defined at module level. It must pickle: no
  lambdas, closures, locks, ROS handles. numpy arrays (a mask) are fine.
- A layer is a pure function of its fields. It must not read the clock or changing globals. Put
  time in a field (a phase, a fraction) where the Overlay is built, for example in the function
  passed to `Feed.set_overlay`.
- Draw with `canvas` and `layout` only. Never modify the source image.

`Canvas` (the frame `canvas.img`, its `w`, `h`, `bgr`):

- `px(v)`: v px at 720, in this frame's pixels. `c(rgb)`: an RGB token in the frame's channel order.
- `fill`, `shade(..., alpha)`, `band`, `round_rect(..., thickness=-1)`, `poly`, `arrow`.
- `tint(mask, x, y, rgb, alpha)`: colour a mask (bool or uint8 coverage) placed at (x, y).
- `text(text, x, y, px, rgb)`, `text_size`, `text_line`, `fit_px`, `centred`, `blit`.
- `pill(text, x, y, px, fill, ink, pad)`: a rounded label, returns its rectangle.
- `hint`, `hint_width`, `hints`, `countdown`: info band text with arrows.
- `image`, `scan_line`, `box`, `message_pill`: the built-in steps, reusable.

Or draw directly on `canvas.img` with cv2 or numpy, converting colours with `canvas.c(rgb)`.

## Layout: geometry and taps

`Layout` is frozen, cheap, picklable and hashable. Get it with
`layout_for(image.shape, overlay, aspect=, height=)` (the one `render()` uses), with
`compute_layout(src_w, src_h, crop=, aspect=, height=, title_band=, info_band=)`, or from
`feed.layout` (the last frame published).

| Field or method                       | Meaning                                                                                       |
| ------------------------------------- | --------------------------------------------------------------------------------------------- |
| `width`, `height`                     | the frame                                                                                     |
| `title_h`, `info_h`                   | band heights, frame px                                                                        |
| `area`                                | the image area between the bands, (x0, y0, x1, y1)                                            |
| `shown`                               | where the source is drawn inside `area`; the rest of `area` is letterbox                      |
| `region`                              | the integer source slice drawn there                                                          |
| `src_size`, `scale`                   | the source (w, h); frame px per source px (sx, sy)                                            |
| `to_frame(xy)`, `box_to_frame(xyxy)`  | source to frame pixels (may land outside `shown` if cropped away)                             |
| `to_source(xy, image_size=None)`      | frame to source pixels, or `None` on a band, the letterbox or off the frame                   |
| `where(xy, image_size=None)`          | `"title"`, `"info"`, `"image"`, `"letterbox"` or `"outside"`                                  |
| `in_image(xy)`                        | whether a frame point is on the drawn image                                                   |
| `resample(src, interpolation=None)`   | anything source-sized (image, mask, depth) cut and scaled exactly as the image is drawn       |

Coordinates are continuous pixels, origin at the top-left corner of the top-left pixel, x right, y
down: the same convention as box `xyxy`, `cv2.resize` and RammpUI's `tap_point`. The mapping is the
exact one the image is drawn with, so the two directions round-trip to floating-point precision.

A tap on the overlay feed arrives from `ctx.poll_ui_event()` (capability_engine on `dev`) as
`{"type": "image_tapped", "stream_id": "engine/overlay", "tap_point": [x, y], "image_size": [w, h]}`,
in pixels of the frame we streamed. `image_size` is passed to `to_source`, which rescales when it
differs from the layout's frame size:

```python
tap = ros.tap_of(event)  # ((x, y), (w, h)) or None
if tap:
    xy = feed.to_source(*tap)  # source pixels, or None on a band / letterbox
```

For a source-sized mask in a layer: `m = layout.resample(mask, cv2.INTER_NEAREST)`, then
`canvas.tint(m, layout.shown[0], layout.shown[1], style.ITEM_BLUE, 0.4)`.

## The feed

On the robot, prefer the feed process (next section): a `Feed` in the engine still decodes,
encodes and publishes in the engine's process, and with rclpy and a busy thread there it held only
20.5 Hz on abra (docs/performance.md).

```python
feed = ros.overlay_feed(ctx, hz=24.0, logger=self.get_logger())  # draws in its own worker
ros.subscribe_camera(self, feed, "/wrist/color/image_raw")  # Image -> feed.set_source
feed.set_overlay(Overlay(...))  # or a function now -> Overlay
feed.start()
...
feed.stop()  # also closes the feed's worker
```

- `renderer=None` (the default) makes a `ProcessRenderer` the feed owns: created at the first frame,
  closed at `stop()`. Pass a renderer to share one across runs (then close it yourself), or
  `InProcessRenderer()` for tests and offline previews.

- `set_source` and `set_overlay` only store a reference, so they are safe in ROS callbacks. Decoding,
  drawing, encoding and publishing all run on the feed's thread.
- A frame is drawn when the source or the overlay object changed (compared by identity) or the
  overlay is a function. Pass a function for anything that moves by itself. It runs in the engine
  process on the feed thread; only the Overlay it returns goes to the worker.
- `feed.stats()` gives `{stage: (median_ms, max_ms, n)}` for decode, overlay, draw, encode, publish
  and total. A summary line is logged every 10 s and at `stop()`.
- `feed.tick()` draws one frame synchronously, for tests and offline previews (pass a fake `clock`).
- Showing the panel is separate: `ctx.set_overlay_visible(True)` or `with ui.overlay_shown():`.
- A source is decoded once, however many frames are drawn from it (an animated overlay on a still
  camera).

## The feed process (`feedproc`)

```python
from ramms_ui_tools.feedproc import FeedProcess, RosTransport, Scanning

# __init__: once (the process takes 1 to 3 s to start)
self.fp = FeedProcess(RosTransport("/wrist/color/image_raw"), hz=24.0, logger=self.get_logger())

# execute(): per run
self.fp.begin(session_token)  # 16 bytes: the token capability_engine stamps on overlay frames
try:
    self.fp.set_overlay(Scanning(Overlay(scan_text="Looking inside", scan_sparkles=True)))
    ...
    self.fp.set_overlay(Overlay(title="Pick an item", boxes=boxes))  # camera-pixel boxes
    xy = self.fp.to_source(tap_point)  # the last published frame's layout
finally:
    self.fp.end()

# shutdown
self.fp.close()
```

- The token: `capability_engine` keeps the run's session token private today
  (`self._assigned_token`, what `ctx.publish_overlay_image` stamps). Using the feed process from an
  engine needs a public accessor for it there (a small additive change), or reading the private one.
- The process subscribes to the camera (sensor-data QoS) with an rclpy node of its own, draws, and
  publishes `rammp_ui_bridge_interfaces/EngineOverlayImage(image, token)` on
  `/engine_overlay/image_raw`, as `ctx.publish_overlay_image` does. The engine's process does none
  of it: on abra it kept 24.0 Hz and ~30 ms camera-to-UI latency next to a busy thread, against 0.8
  Hz in-process and 20.5 Hz with only the drawing in a worker.
- `set_overlay(x)` sends `x` (pickled) only when it is a different object from the last one sent; it
  never waits for a frame. `x` is an `Overlay`, drawn on every new camera frame, or a program: a
  picklable object (a module-level frozen dataclass) with `at(now) -> Overlay`, run every tick in the
  feed process. `Scanning(overlay, period_s=1.5, t0=0.0)` moves the scan line. Functions and lambdas
  can't be sent; write a small program instead.
- Boxes are camera pixels as the engine last sent them. To follow the camera from 3D poses in the
  feed process, use `RosTransport(..., tf=True)` and a program with `uses_frame = True`: it gets
  `at(now, frame)` with `frame.header` (the camera Image's) and `frame.tf` (a `tf2_ros.Buffer`).
- A zero token (`NO_TOKEN`, standalone without the orchestrator) publishes nothing, as
  capability_engine does; `end()` stops drawing and publishing until the next `begin()`.
- `stats()` returns the process's per-stage times and frame count (waits for the reply: for logs and
  benchmarks). The process logs its own `stages ms` line through the engine's logger every 10 s.
- `image_only=True` publishes a plain `sensor_msgs/Image` instead (no token; RammpUI's bridge won't
  show it), for a stack without `rammp_ui_bridge_interfaces`.
- `FakeTransport(FakeCamera(), hz=30)` runs the same process without ROS, for tests and
  `tools/bench_feed.py`.
- Started with `spawn`: keep a script's top-level work under `if __name__ == "__main__":`. It exits
  on `close()` or when the engine's process goes away.

## Malloc (`malloc`)

`tune_malloc()` tells glibc to keep freed memory (mmap threshold 32 MB, trim threshold 256 MB, top
pad 64 MB), so a frame's temporaries are not page-faulted in again every frame. The render worker and
the feed process call it at start. It returns False and does nothing off Linux glibc, or with
`RAMMS_UI_TUNE_MALLOC=0`. `ENV_LINES` is the same as Dockerfile `ENV` settings, which cover a whole
process from its start:

```dockerfile
ENV MALLOC_MMAP_THRESHOLD_=33554432 MALLOC_TRIM_THRESHOLD_=268435456 MALLOC_TOP_PAD_=67108864
```

## ProcessRenderer

- `render(image, overlay, bgr=, aspect=, height=)` returns a new array, pixel-for-pixel equal to
  `render()`. The source must be uint8.
- It uses the `spawn` start method; never fork a process that runs rclpy threads. Scripts must keep
  their top-level work under `if __name__ == "__main__":`.
- Starting takes 0.2 to 2 s (imports). Make one per engine, or one per run, and call `close()` in a
  `finally`.
- An error inside `render()` in the worker (a buggy layer) is raised as `RuntimeError` with the
  worker's traceback, and the worker keeps running. An overlay that cannot be pickled raises in the
  caller. If the worker dies or doesn't answer within `timeout_s`, drawing falls back to
  in-process (`alive` becomes False, `fallback_reason` says why), unless `fallback=False`.
- docs/performance.md has the numbers.

## Boxes and labels (`boxes`)

`Boxes(items, outline=, dim=, scores=, offscreen=, keep_out=)` is a layer at `Z_BOXES` that draws
`Item(xyxy, label, selected, score, mask, wire, key)`s (source px). `render()`'s own
`Overlay.boxes` use the same drawing with `dim=False, offscreen=False`.

| Name                                         | What                                                                                       |
| -------------------------------------------- | ------------------------------------------------------------------------------------------ |
| `place_labels(anchors, sizes, bounds, ...)`  | Every label placed together, greedy and deterministic: none touch, none leave `bounds`; `keep_out` rectangles are avoided too |
| `leader_line(pill, box, far)`                | The line from a label set more than `far` px from its box to the middle half of the box's facing edge, or None |
| `draw_items(canvas, layout, items, ...)`     | `Boxes.draw` without the layer; returns each label's rectangle                             |
| `Box3D`, `project_box3d`, `cuboid_edges`, `reproject`, `scale_K` | A 3D box in a fixed frame S and its image on a camera with pose `T_cam_S` and intrinsics `K` |
| `BoxFollow`, `LiveOrStill`, `FramePicker`    | Smoothing per object; drawing on the live frame or the photo; the newest frame whose pose is known |

Drawing order: every outline, then every leader, then every label, so a leader never crosses a
label. The selected item is `ROLE_SELECTED` with a thicker line and a 32 px label; the rest are
`ROLE_ITEM`, faded when `dim` and something is selected. Example 04's README has the details.

## Progress (`progress`)

Fractions everywhere (0 to 1); only the panel converts.

| Name                                              | What                                                                                   |
| ------------------------------------------------- | -------------------------------------------------------------------------------------- |
| `panel_progress(fraction, scale=, phase=, message=, pausable=)` | The `progress` dict for `RunUI.send`, on a required scale: `FRACTION` (0-1, the bridge schema) or `PERCENT` (0-100) |
| `Steps(names, expected_s)`                        | A multi-step action: `label(i)` ("2 of 4: Detecting"), `fraction(i, within)`, `panel(i, scale=)` |
| `eased`, `estimate`                               | An estimated fraction from elapsed and expected seconds: never backwards, never 1 early |
| `StageTimer(steps)`                               | Engine side, thread-safe: `begin(i)`, `next()`, `finish()`, `fraction()`, `elapsed()`  |
| `ProgressBar(fraction, text, detail, place)`      | Layer: a bar in the info band (`BAND`) or slim at the image's foot (`IMAGE`)            |
| `Shimmer(phase, text, detail, place)`             | Layer: an indeterminate bar                                                            |
| `WaitPill(text, elapsed_s)`                       | Layer: "Waiting for SAM 3 · 4 s" with a spinner, at the image's bottom (or `TOP`)       |
| `Checklist(steps, current, spin_s, failed)`       | Layer: done, running and to-do steps on a card at the image's top-left                 |

Every fill and spinner is `ROLE_PROGRESS` on `ROLE_PROGRESS_TRACK`, never yellow. A band bar
repaints the info band: leave the Overlay's hints and countdown empty.

## Taps (`taps`)

A tap arrives in frame pixels (see [Layout](#layout-geometry-and-taps)); everything here works in
source pixels.

| Name                                              | What                                                                                   |
| ------------------------------------------------- | -------------------------------------------------------------------------------------- |
| `detect_on_frame(client, publisher, frame, prompts, ...)` | SAM 3's Detect on exactly the frame shown (published as its `image_topic`)      |
| `plane_array(msg)`, `masks_from_labels(label_image, objects, shape)` | SAM 3's label image and objects as `Mask(mask, label, instance_id, score, box)`s |
| `pick_mask(masks, xy, radius)`, `source_radius(layout)` | The smallest mask containing the tap, else the nearest within a fingertip (`Pick`) |
| `TwoCorners`, `box_matches`, `best_in_box`, `depth_cut` | Two taps to a box; SAM 3's best mask in it, or a depth cut at its centre       |
| `MaskPicker`, `BoxPicker`                         | Examples 01 and 02's state for an engine loop: `tap()`, `message()`, `layers(now)`      |
| `Shape`, `shape_of(mask, ...)`                    | A mask as polygons: what the layers carry to the worker (bytes, not 300 kB)             |
| `MaskLayer`, `TapRipple`, `CornerBox`, `Finger`   | Layers: the picked mask (yellow on a dark edge) and the others (blue outlines); the white ripple; the white two-corner box; a preview-only finger, under the bands |
| `MaskLayer.items`, `.label_rect`, `.keep_out`     | The masks' boxes as `boxes.Item`s (the dial keeps off them); where the picked label goes: beside the mask clear of the others, else past the whole group with a leader; rectangles it keeps clear of (the dial) |

## Joystick gestures (`gestures`)

Pure: samples `(x, y)` (x right, y up, in [-1, 1]) and monotonic seconds in, events out.

| Name                                   | What                                                                                       |
| -------------------------------------- | ------------------------------------------------------------------------------------------ |
| `GestureParams(fire, rearm, exit_hold_s, centred_max, centred_s)` | Thresholds (0.5, 0.2) and times (1.5 s, 0.5 s); checked on creation |
| `StickInput(params)`                   | `update(sample, t, steps, exits)` -> `Event("step", d)` on a flick, `Event("exit", d)` after a hold; `countdown(t)`; `disarm()` |
| `Centred(params)`                      | `update(sample, t)` -> True once centred `centred_s`; `fraction(t)`                        |
| `FreshStick(timeout_s)`                | Thread-safe: a ROS callback `put(x, y, t)`s, the loop `get(t)`s the latest or None when stale |
| `direction(x, y, threshold)`, `DIRECTIONS`, `ARROW` | The dominant direction past a threshold; the four names; each as a hint word ("<") |

## Control guides (`guides`)

The engine says what it needs (a `Phase`) and passes the base's state and the stick each loop:

```python
model = GuideModel("Fridge view", panel_side=DOWN)
guide, event = model.update(
    base_state(mib.system_state),
    Phase.select({LEFT: "item", RIGHT: "item"}),
    fresh_stick.get(now),
    now,
)
feed.set_overlay(guide.apply(Overlay(title="Top shelf", boxes=boxes)))
```

| Name                                   | What                                                                                       |
| -------------------------------------- | ------------------------------------------------------------------------------------------ |
| `Phase.driving`, `.select(steps, exits)`, `.hold_still(text, exits)`, `.press(button, steps, exits)`, `.let_go()` | What the engine waits for; a phase that waits on the user must have an exit by the stick (R4) |
| `GuideModel(engine, params, panel_side=, dial_corner=)` | `update(base, phase, stick, t)` -> `(Guide, Event or None)`; events only while the stick is the engine's |
| `guide_for(base, phase, stick, t, ...)` | The same mapping without gesture state: pure, safe on the feed's thread                  |
| `Guide.apply(overlay)`                 | The overlay with the guide's layers: the title moves into the chip's layer, the band is the guide's, `Overlay.boxes` become a `Boxes` layer, and every layer with a `keep_out` field (`Boxes`, `taps.MaskLayer`) keeps its labels clear of the dial |
| `base_state(system_state)`, `owner_of(base, engine)` | MibStatus's number to a name; who has the stick                              |
| `avoid_boxes(overlay)`                 | The overlay's boxes as `(x0, y0, x1, y1, weight)`: what the dial should not hide           |
| `OwnerChip`, `StickDial`, `FillBand`, `PressBand`, `MessageBand`, `MessagePill` | The layers                                         |

`OwnerChip` sits at the right of the title band: Robot arm filled blue, Driving outlined white,
Nobody outlined dim, an e-stop `ROLE_DANGER`. `StickDial` is a small gate with the live stick and
an arrow each way (dim: nothing), and each meaning once beside it (`rows()`: "◀▶ item", "▲▼ exit";
one meaning is just its word), about 240 x 104 px at 720. The pushed direction's row is pressed
blue, yellow only once an exit's hold has started. It takes the bottom `dial_corner` unless
another corner hides clearly fewer boxes (`DIAL_TOLERANCE`, the selected box weighs
`SELECTED_WEIGHT`), never a top corner under a message pill. All their text is at least
`style.TEXT_MIN`. Example 05's README has the state model and the base's wiring.

## Exposure (`exposure`)

A tone curve applied to the shown camera image only (z just above `Z_IMAGE`), so bands, boxes,
labels and the dial keep their colours. Example 06 lifts a dim microwave cavity.

| Name                                          | What                                                                                       |
| --------------------------------------------- | ------------------------------------------------------------------------------------------ |
| `Levels(black, white, gamma)`                 | A tone curve: `lut()`, `apply(image)`, `mix(other, a)`                                     |
| `levels_of(image, region=None, bgr=, ...)`    | The levels that lift a region (a `taps.Shape`, a 2D mask or a box) to `TARGET` (median 0.42), from its 1st and 99th percentiles, within `MAX_GAIN` (3x) and `MIN_GAMMA` (0.5). About 0.2 ms: measure at a few Hz |
| `lut_distance(a, b)`                          | Mean absolute difference of two curves, in grey levels                                     |
| `LevelsFollow(tau, deadband)`                 | `at(levels, now, key=None)`: eases toward new levels (0.1 s) and ignores changes under 3 grey levels, so the image doesn't pulse |
| `Lift(levels, region=None, outside=OUTSIDE)`  | Layer: the curve on the shown image, inside `region` when given, the rest shaded toward the backdrop |

## Peering in (`peer`)

Choosing one of a few items seen through an opening (a microwave, an oven, a cupboard). Example 06.

| Name                                          | What                                                                                       |
| --------------------------------------------- | ------------------------------------------------------------------------------------------ |
| `Found(box, label, mask=None, key="")`        | One item seen inside (source px)                                                           |
| `cut_sides(box, opening, margin=6)`           | Which sides of a box the opening or the image's edge cuts                                  |
| `Choice(items, size, opening=, ...)`          | The selection, left to right: `select`, `step(direction)`, `steps()` (for `Phase.press`), `tap`, `tap_at(layout, xy)` (a tab or an item), `cut()`, `crop_target()` (the selection and its flick neighbours, at most 1.6x), `layers(now)` |
| `edge_tabs(layout, items, selected)`, `Tab`   | Tappable tabs (at least 64 px) at the image's edge for items wholly out of view, kept off boxes, labels and the dial's corners (`DIAL_ZONE`) |
| `EdgeTabs(items, selected)`                   | Layer: the tabs, blue with white text, the selection's yellow with dark text               |
| `CutMarks(box, sides)`                        | Layer: the selected box's edges continued, dashed, past a cut side                         |
| `title_for(choice)`, `panel_for(choice, hot)` | The title band ("Bowl · 2 of 3"); the panel's sentence and its style (`"warning"` for may be hot) |

## Bringing it to the mouth (`transfer`)

The arm coming toward the user with food or a drink, shared by examples 07 and 08.

| Name                                                                     | What                                                                    |
| ------------------------------------------------------------------------ | ----------------------------------------------------------------------- |
| `CARRY`, `WAIT`, `APPROACH`, `AT_MOUTH`, `LEAVING`, `STOPPED`, `STAGES`, `MOVING`, `STAGE_TEXT` | The transfer's stages and the band's words for each |
| `track_position(stage, within)`, `LOOK_AT`                               | Where the item is on the track (0 the bowl, 0.6 the look pose, 1 the stop) |
| `closeness(distance_m, start_m, stop_m)`                                 | The approach's fraction from the distance to the mouth                  |
| `Approach(stage, position, text, item)`                                  | Layer: the info band, "the arm is coming toward you": chevrons or a pause sign, the words, a track to a person glyph with the fork (`FORK`) or cup (`CUP`) on it, filled in `ROLE_PROGRESS` |
| `FaceStatus(state)`, `NO_FACE`, `FACE_SEEN`, `MOUTH_OPEN`                | Layer: a pill at the top of the image, a status dot and its word; nothing drawn on the face |
| `OpenMouth(params)`, `OpenMouthParams(ratio, hold_s, gap_s)`             | rammp-feeding's open-mouth test, pure: `update(ratio, t)` -> state, `go` |
| `stop_phase(text)`, `STOP`                                               | A `guides.Phase` where every direction held stops the arm (the dial says "stop"); keep one instance for the whole transfer |
| `compose(guide, overlay, band)`                                          | `Guide.apply` with `band` in the info band in place of the guide's prompt; the countdown in the dial's word ("Hold ◀ to stop"); an e-stop's red band wins |
| `row_steps(k, n, label)`, `left_to_right(boxes)`                         | Stepping through items left to right with the stick                     |

Use two `GuideModel`s: one for choosing (exit held 1.5 s) and one with
`GestureParams(exit_hold_s=0.5)` for every move, so a stop is quicker than an exit.

## Where on the table (`place`)

A tap or the stick picks a spot on the table; the spot is checked on a top-view grid and drawn
in perspective. Example 09. Pure numpy and OpenCV: place_container's geometry (its plane form,
grid and parameters) re-implemented without scipy or ROS. It reuses `taps.Shape`,
`taps.TapRipple` and two of `taps`' drawing helpers.

| Name                                          | What                                                                                       |
| --------------------------------------------- | ------------------------------------------------------------------------------------------ |
| `Plane(a, b, c)`                              | The table, z = a x + b y + c in S (arm_mount); `z`, `height`, `normal`, `Plane.fit(points)` |
| `ray_plane(origin, direction, plane)`         | Where a ray meets the plane in front of it, or None                                        |
| `look_at(eye, target)`                        | T_S_cam of a camera looking at a point (mock scenes, tests)                                |
| `Camera(K, T_S_cam, size)`                    | `ray(uv)`, `project(P)`, `on_plane(uv, plane)`, `depth_point(uv, depth)`, `table_axes(plane, xy)` (the table's screen right and away) |
| `Footprint(label, radius= or size=, yaw=)`    | The item's outline on the table; checked as its bounding circle (`bound_r`)                |
| `Obstacle(label, outline, height)`            | Something on the table; `Obstacle.circle`, `Obstacle.from_box3d(box, plane)`               |
| `PlaceMap(...)`, `.from_polygon`, `.from_grid` | The top-view grid (1 cm) and its codes: `check(xy, snap)`, `tap(camera, uv, depth=)` (stops at the first obstacle along the ray), `visible(camera)`, `candidates(camera, n, gap, inset)`, `outline_px`, `region_px` |
| `Verdict`, `reason_words(code, obstacle)`     | A check's result (`ok`, `code`, `x, y, z`, `obstacle`, `snapped`, `words`); the feed's words for a code ("On the plate", "Too close to the cup", "Out of reach", ...) |
| `PlacePicker(place_map, camera)`              | The example's state: `tap`, `step`, `nudge`, `steps()`, `phase(button)` (press while the spot fits, else select), `clear`, `refuse(words)`, `set_state`, `choice`, `message()`, `sentence()`, `layers(now)` |
| `FreeArea`, `SpotDots`, `Ghost`               | Layers: the free area shaded blue; the other spots as blue dots; the footprint (yellow where it fits, dashed white where it doesn't, with the reason). `SpotDots` and `Ghost` expose `items` so the dial keeps off them |

## Driving to a spot (`parking`)

Where the chair should be for a task, shown to a seated driver who drives there: the engine never
drives. Example 10. W is odom (z up, the floor z = 0); poses are base_link in W.

| Name                                          | What                                                                                       |
| --------------------------------------------- | ------------------------------------------------------------------------------------------ |
| `Pose2D(x, y, yaw)`                           | A pose on the floor: `a * b`, `inverse()`, `a.to(b)`, `points(xy)`, `matrix()`, `from_matrix(T)` |
| `Footprint(back, front, right, left)`, `CHAIR` | The chair's outline in base_link (a Gen1.5 stand-in); `centre`, `corners()`               |
| `Face(x, y, yaw, width, depth, label)`        | An object's front on the floor, outward normal at `yaw`; `face_from_front(origin, normal, width)` from a measured front, `face_from_box(center, size, R, toward)` from a 3D box |
| `Spot(standoff, left, heading_deg, tolerance, reasons)` | Where the chair should stand by a Face; `goal(face, footprint)`                  |
| `Tolerance(along, across, yaw_deg, exit)`, `Reason(short, sentence)`, `Reasons(far, close, left, right, turned)` | The good-enough zone; what stopping off it costs, per way |
| `offset(pose, goal)` -> `Offset(ahead, left, yaw)`, `toward(pose, goal)` | The chair off its spot in the spot's frame; the spot from the chair  |
| `ParkModel(spot, face, footprint, task=, ...)` | `update(pose or None, t)` -> `Parking`: words for a chair that can't move sideways, with hysteresis on every change |
| `Parking`                                     | `state` (`NO_POSE`, `FAR`, `NEAR`, `SETTLING`, `PARKED`), `steps`, `hints`, `limit`, `sentence`, `say` (re-send the panel when it changes), `apply(overlay, zone, button=, panel_side=)`, `layers(zone)` |
| `Step(kind, amount)`, `words(step)`, `metres(a)`, `turn_level(deg)`, `plain(hint)` | One move (`FORWARD`, `BACK`, `TURN_LEFT`, `TURN_RIGHT`) and its words |
| `optical(T_base_body)`, `R_BODY_OPTICAL`, `camera_from_world(pose, T_base_cam)` | A camera's optical frame; T_cam_W for a chair pose            |
| `project_polygon(P_W, T_cam_W, K)`, `project_floor(xy, T_cam_W, K)` | A planar polygon on the image, cut at the near plane; None when wholly behind |
| `floor_zone(goal, T_cam_W, K, footprint)`     | The goal footprint and its front edge on the image: a `FloorZone`                          |
| `FloorZone`, `MiniMap`, `StatusPill`          | Layers: the zone on the floor (yellow, the one target), the chair-up map card, the "✓ Parked" pill |

## The robot's world model (`world`)

Example 12: the model the arm plans around, over the wrist view. Display only: nothing here gates the arm.

`ramms_ui_tools.world` (new module; no core module changed):

| Name | What |
| --- | --- |
| `Cuboid(key, center, size, R, kind)`, `FIXED`, `ITEM`, `SELECTED` | One box of the model in S; `corners()`, `moved(d)`, `plan()` (its outline from above) |
| `rpy_matrix(rpy_deg)` | set_obstacles' `rpy_deg` (extrinsic x-y-z) as R |
| `cuboids_from_obstacles(d, kind=, prefix=)` | set_obstacles' dicts (a list or one), or a cuRobo layer file, as Cuboids |
| `Front(origin, normal, right, width, height)`, `Front.of(dict)` | A front rectangle; from fridge_front / front_measure dicts; `corners()`, `up`, `moved(d)` |
| `Gap(toward_robot, left, up)`, `front_gap(model, measured)` | The model's front from the measured one; `distance` |
| `Target(position, approach)` | The gripper at Grab, for the ghost; `plan()` |
| `Scene(cuboids, model_front, measured_front, chair, keep_out, arm, target)` | Everything; `gap()`, `layers(T_cam_S, K, image_size, top_view=False, warn_above_m=None)` |
| `ModelWire`, `MeasuredFront`, `GapPill`, `TopView` | The layers (z 19, 19.5, 27, 26: over the scan line, under boxes; the pill and the card under the bands); `MeasuredFront.label_rect`, `GapPill.rect`, `TopView.rect` / `place` |
| `segments(P0, P1, T_cam_S, K, min_z=)` | 3D segments on the image, cut at the near plane |
| `FollowCamera(overlay, scene, K, image_size, frame=, top_view=, warn_above_m=)` | A feedproc program: the layers on every frame with the camera's pose from TF in the feed process |
| `camera_pose(frame_info, S)`, `tf_matrix(tf)`, `metres(d)` | TF at the image's stamp, else the latest, else None; a TransformStamped as 4 x 4; "0.31 m" |

## Where to park, from data (`placement`, `lineup`)

Example 13: a task's success data as a zone, its slack and a floor box to park inside, and the line-up frames on it.

| Name | What |
| --- | --- |
| `placement.PlacementData` (`load_placement`, `.save`, `.add_runs`, `.outcome`) | The data format ([example 13](../examples/13_placement_zone/README.md)): grid, tasks, samples by source |
| `placement.convert_grid_results(results_dir, appliance, mount=0.502)` | Caelin's `results/<task>.jsonl` to `PlacementData`, with REPORT.md's variants. CLI: `python -m ramms_ui_tools.placement` |
| `placement.placement_from_front`, `robot_rows` | A measured handle and normal to (x, y, yaw); robot records to rows |
| `placement.PlacementRegion(data, tasks, margin=Margin())` | `feasible`, `good(q)`, `robust`, `nearest(q)`, `slack(q)`, `slack_around(q)`, `slice_xy(yaw)`, `extent()`, `explain()`, `partial()` |
| `placement.Margin`, `Slack`, `Explanation` | The margin per axis; slack per axis (`.tolerance()`); the empty case in words |
| `placement.ChairMount`, `GEN15`, `GEN15_FOOTPRINT` | arm_mount on base_link and the footprint; gen_1_5's, round the drive axle |
| `placement.grown_box(footprint, slack)` | The floor box: the footprint grown by the slack (and the turn's sweep) |
| `placement.RegionSpot(region, anchor, aim="nearest" \| "box")` → `.fix(pose, face)` → `ZoneFix` | The region bound to a Face, with hysteresis; `.box(face)` → `ParkBox` in W; `ZoneFix.box` |
| `placement.anchor_for(face, handle_W)` | RegionSpot's anchor from a handle measured in W |
| `parking.ParkModel(spot=None, face, ..., region=RegionSpot)` | ParkModel steering to the region's target, with its slack as the tolerance and inside as parked |
| `parking.ParkBox(goal, footprint)` (`.corners()`, `.contains()`, `.moved()`) | A box on the floor to park inside |
| `parking.Parking.zone`, `Parking.box` | The update's `ZoneFix`; the box in the chair's frame (None without a region) |
| `parking.MiniMap(..., box=)` | The map draws that box as its yellow target instead of the goal's footprint |
| `lineup.floorbox_overlay(parking, zone, appliance=, button=, stop=)`, `box_zone`, `box_sentence` | The floor box frame (example 10's look), its floor zone, its panel sentence |
| `lineup.is_tight(spot)`, `hand_off_now(parking)`, `HANDOFF_M` | When to hand off to the wrist camera |
| `lineup.LineUp(front, camera, chair)` → `.view(parking)`, `.empty_view(explanation, here)` | The ghost, band, card and gauges' geometry in source pixels |
| `lineup.lineup_overlay(view, design)` | The wrist frame for "zone" or "gauges"; `lineup.sentence`, `hint`, `gauges` |
| `lineup.Outline`, `SlackBand`, `ZoneTopView`, `SlackGauges`, `FrontShape` (`MICROWAVE`, `FRIDGE`) | The layers, each a frozen dataclass |

The only changes to an existing module are additive, all in `parking.py`:

- `ParkModel(region=)`;
- `Parking.zone` and `Parking.box`;
- `ParkBox`;
- `MiniMap(box=)`.

With no region, behaviour is unchanged (its 58 tests pass).
