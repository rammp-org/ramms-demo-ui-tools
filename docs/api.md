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
| `preview`  | `stand_in`, `write_png`, `write_gif`, `write_mp4`, `in_rammpui`, `time_frames`                                                                                            | Offline previews of a look, no robot                                                  |
| `boxes`    | `Item`, `Boxes`, `draw_items`, `place_labels`, `leader_line`, `Box3D`, `project_box3d`, `cuboid_edges`, `reproject`, `BoxFollow`, `FramePicker`, ...                      | Labels that never collide, leaders, dimming; 3D boxes on a moving camera (example 04) |
| `progress` | `panel_progress`, `FRACTION`, `PERCENT`, `Steps`, `StageTimer`, `estimate`, `ProgressBar`, `Shimmer`, `WaitPill`, `Checklist`                                             | The panel's progress dict and progress on the feed (example 03)                       |
| `taps`     | `detect_on_frame`, `masks_from_labels`, `pick_mask`, `TwoCorners`, `best_in_box`, `depth_cut`, `MaskPicker`, `BoxPicker`, `MaskLayer`, `CornerBox`, `TapRipple`, `Finger` | Taps on the feed: pick a mask, box an object (examples 01, 02)                        |
| `gestures` | `GestureParams`, `StickInput`, `Centred`, `FreshStick`, `Event`, `direction`, `LEFT`, `RIGHT`, `UP`, `DOWN`                                                               | The joystick as a selector: flicks, hold to exit, centred (pure)                      |
| `guides`   | `Phase`, `GuideModel`, `guide_for`, `Guide`, `base_state`, `avoid_boxes`, `OwnerChip`, `StickDial`, `FillBand`, `PressBand`, `MessageBand`                                | Who has the stick, what each direction does, what the engine waits for (example 05)   |

`style` and everything from `frame` to `process` are also importable from `ramms_ui_tools` directly (`from
ramms_ui_tools import Overlay, Box, render, Feed, ProcessRenderer, Layout, ...`). `boxes`,
`progress`, `taps`, `gestures` and `guides` are imported by module (`from ramms_ui_tools.guides
import GuideModel, Phase`). Their layers follow the layer rules below: frozen, picklable, pure.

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

```python
renderer = make_renderer(process=True)  # once; close() at the end
feed = ros.overlay_feed(ctx, hz=24.0, renderer=renderer, logger=self.get_logger())
ros.subscribe_camera(self, feed, "/wrist/color/image_raw")  # Image -> feed.set_source
feed.set_overlay(Overlay(...))  # or a function now -> Overlay
feed.start()
...
feed.stop()
renderer.close()
```

- `set_source` and `set_overlay` only store a reference, so they are safe in ROS callbacks. Decoding,
  drawing, encoding and publishing all run on the feed's thread.
- A frame is drawn when the source or the overlay object changed (compared by identity) or the
  overlay is a function. Pass a function for anything that moves by itself. It runs in the engine
  process on the feed thread; only the Overlay it returns goes to the worker.
- `feed.stats()` gives `{stage: (median_ms, max_ms, n)}` for decode, overlay, draw, encode, publish
  and total. A summary line is logged every 10 s and at `stop()`.
- `feed.tick()` draws one frame synchronously, for tests and offline previews (pass a fake `clock`).
- Showing the panel is separate: `ctx.set_overlay_visible(True)` or `with ui.overlay_shown():`.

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
| `MaskLayer`, `TapRipple`, `CornerBox`, `Finger`   | Layers: the picked mask (yellow) and the others (blue outlines); the white ripple; the white two-corner box; a preview-only finger, under the bands |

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
| `Guide.apply(overlay)`                 | The overlay with the guide's layers: the title moves into the chip's layer, the band is the guide's, `Overlay.boxes` become a `Boxes` layer that keeps its labels clear of the dial |
| `base_state(system_state)`, `owner_of(base, engine)` | MibStatus's number to a name; who has the stick                              |
| `avoid_boxes(overlay)`                 | The overlay's boxes as `(x0, y0, x1, y1, weight)`: what the dial should not hide           |
| `OwnerChip`, `StickDial`, `FillBand`, `PressBand`, `MessageBand`, `MessagePill` | The layers                                         |

`OwnerChip` sits at the right of the title band: Robot arm filled blue, Driving outlined white,
Nobody outlined dim, an e-stop `ROLE_DANGER`. `StickDial` takes the bottom `dial_corner` unless
another corner hides clearly fewer boxes (`DIAL_TOLERANCE`, the selected box weighs
`SELECTED_WEIGHT`), never a top corner under a message pill. All their text is at least
`style.TEXT_MIN`. Example 05's README has the state model and the base's wiring.
