# 09: Where on the table

![Taps refused in words, a tap that fits, two nudges, Place here, the place, on the table](out/tap.gif)

The arm holds an item (a food container, a cup); the user chooses where on the table it goes.
The feed is the scene camera's own image with the free area shaded on the table, the item's
footprint drawn where it would go, in perspective, and every refusal in words.

## What the user sees, and what the engine needs from them

| Phase | The feed | The engine is | It needs from the user |
| --- | --- | --- | --- |
| Looking | The scan line, "Finding space"; the band "Hold still: looking at the table" | Fusing a few scene-camera frames: the table's plane, a top-view grid of the table and of what stands on it, the reach (place_container's `table_view.fuse`) | Nothing; Stop works |
| Choosing | The free area shaded blue (the item's centre can go anywhere in it; round the plate, past the reach and by the edges is left unshaded). The **suggestion**: the item's footprint filled yellow at the spot with the most room, its name in a yellow pill. Blue dots: the other spots the stick offers. "Spot 4 of 6" | Waiting | A tap anywhere on the image, a flick, or **Place here** on the panel |
| A tap that doesn't fit | The footprint dashed white at the tapped spot (or, for a tap on an object, nothing), and why in words beside it: **On the plate**, **Too close to the cup**, **Out of reach**, **Too close to the chair**, **Too near the edge**, **Not on the table**. The pill at the top: "Tap the shaded area"; the band "Tap or flick to move it". No Place here | Checking the spot | Another tap, a nudge, or **Clear** (back to the suggestion) |
| A tap that fits | The footprint yellow there; a tap within 3 cm of where it fits takes the nearest place it fits. "Tap to move it" | Waiting | **Place here**, another tap, or a nudge |
| Nudging | `< >` move the spot 3 cm left or right on the table, as the user sees it | Checking each nudge | **Place here** |
| Placing | The footprint's outline stays (no fill, no pill over the item coming down); a checklist card: Carrying, Lowering, Letting go, Moving back; the band "Hold still: placing" | The place: carry, lower in impedance until the table stops it, let go, move back | Nothing; Stop works |
| Placed | A thin white outline where it went, the checklist done, "On the table" | Done | Done on the panel |

The panel says the same in a sentence and names its buttons: "Too close to the cup. Tap a spot
in the shaded area, or press Clear for the suggestion." / "The food container goes in the
outline, the spot you chose. Press Place here, tap another spot, or move it with the joystick."

![Four states: the suggestion; a tap on the plate; a tap beside the cup; the place in progress](out/states.png)

### The joystick-only path

![The stick steps through the offered spots, then Place here](out/stick.gif)

For a user who can't tap, the stick is a selector (example 05's `GuideModel`): `< >` step
through up to six spots, spread over the free area (the roomiest first, each next one the
farthest from those chosen, at least 12 cm apart and 3 cm inside the free area, so a nudge from
one still fits), ordered left to right as the camera sees them. At the last spot that direction
becomes an exit, as in example 05; `^ v` held exit (R4). After a tap the same `< >` nudge the
tapped spot instead, and the dial says "move" rather than "spot". **Place here** is a panel
button, as Grab is in example 05.

![A tapped spot that fits](out/table_place.png)

## Event flow

```text
execute()  (place_container's place_here, the picker swapped for the feed)
  feed: the scene camera's colour image, 24 Hz, drawn in a worker process
  run_ui.moving(LOOKING); view = self._look(...)       table_view.fuse: plane, grids, reach filter
  picker = PlacePicker(PlaceMap.from_grid(view.plane, footprint, view.lo, view.cell,
                       view.table, blocked=view.obstacles, obstacles=named), Camera(*view.camera))
  loop every 33 ms:
    guide, ev = model.update(base, picker.phase("Place here"), stick, now)
                  Phase.press while the spot fits, else Phase.select ("Tap or flick to move it")
    ev step     -> picker.step(direction)          a spot, or a 3 cm nudge after a tap
    ev exit     -> leave (the arm holds the item)
    image tap   -> uv = feed.to_source(*tap_of(event))   (stream engine/overlay)
                   or the tap's own px scaled to the camera   (stream camera/scene/color)
                   picker.tap(uv, now, depth=aligned depth)   -> Verdict, shown at once
    Place here  -> only offered while picker.choice; returns {x, y, table_z = z + bias}
    Clear       -> picker.clear()      Look again -> look again
  picker.set_state(PLACING); run_ui.motion(MOVING, place_container._place_here_run)
    each ctx.progress(phase) also ticks the checklist
    refused before anything moved -> picker.refuse(words), back to choosing
  picker.set_state(PLACED); run_ui.done(...)
```

## From a tap to a point on the table

`Camera.ray(uv)`: the ray through pixel `uv` is `K^-1 [u, v, 1]` in the optical frame, rotated
into S (arm_mount) by the camera's pose `T_S_cam` (tf: arm_mount <- the colour optical frame),
from the camera's centre. `ray_plane` meets it with the table plane `z = a x + b y + c`
(place_container's form; its RANSAC fit, `spots.fit_plane`, gives the coefficients). Before
that, `PlaceMap.tap` walks the ray from the camera to the table and stops at the first sample
under the top of something standing there (each obstacle's footprint extruded to its height):
a tap on the side of the cup is on the cup, not on the table behind it. With aligned depth
(`depth=`), the point under the tap is the median depth of a 5 x 5 patch along the same ray; more
than 2 cm above the table, it is on something, named by the obstacle there.

The pixel convention is K's, the same as `boxes.project_box3d` and place_container's
`spots.project`, so a box and a footprint from the same pose agree to the pixel (a test checks).

The checks run on a top-view grid (1 cm), so a tap costs a lookup. Per cell, in order (the first
that fails is the reason): on the table or on something on it; within `reach` of the arm's base
axis (0.5 to 1.05 m by default; place_container's `reach` parameter); on something, else the
footprint plus `clearance` (3 cm) clear of everything on the table; the footprint plus
`edge_margin` (2 cm) on the table. The footprint is checked as its bounding circle.

## Pitfalls

- **Freeze nothing, but don't move the chair.** The scene camera and arm_mount are both on the
  chair, so the grid from the look stays on the live image. If the chair drives, look again.
  With the wrist camera, freeze the frame the look used and its pose (example 04's
  `FramePicker`), or the footprint slides off the table as the arm moves.
- **Depth must be aligned to colour** (`/scene_camera/depth/image_rect_raw` is the OAK's
  aligned depth, `frame_id` the colour optical frame), and K must be the colour image's at the
  size the feed shows (`boxes.scale_K` when they differ).
- **A tap can arrive on the camera's own stream** (`camera/scene/color`) if the user switched
  the overlay: its `tap_point` is in that image's `image_size`, not in our frame.
- **Place here only on a spot that fits.** Send the button only while `picker.choice`; the panel
  is re-sent only when its sentence or buttons change (re-sending an open panel flashes it).
- **The look's reach filter is coarser than the place's own plan.** A spot in the shaded area
  can still be refused by the place's checks (tilt, a joint limit); `picker.refuse(words)` shows
  that spot refused, in place_container's own words (`ui.reason`), and the user picks again.
- The stick is the engine's only with the base SHARED (example 05's `SharedBase`); on a bench
  arm pass `NO_BASE`.

## Prior art, and why not just it

- **The tap**: rammp-UI-bridge #27 forwards a tap away from every object as `image_tapped`
  (for rammp-deployments#272, "place_container's where on the table"); capability_engine's
  `poll_ui_event()` and `RunUI.ask(on_image_tap=)` on `dev` pass it on.
- **place_container** (`capabilities/place_container`, `dev`) already picks the spot:
  `spots.find_spots` (a grid of free spots as tappable objects), `table_view.fuse` (a point-cloud
  picture from above, free table tinted green, the container's ring at the spot) and
  `table_view.tapped` (the same ray to the table plane, then the free cell within 3 cm). This
  example reuses its frame, plane form and grid layout so `PlaceMap.from_grid` takes `view.*`
  as is, and its parameters (footprint 8.7 cm, 3 cm clearance, 3 cm snap).
- **Measured on this preview's scene** (`table_view.tapped` given the same grids and camera):
  the spot for a tap that fits agrees to 1.4 cm (its 1 cm cell rounding); the five taps that
  don't fit come back as "the container doesn't fit there (green is where it fits)" four times
  and "that tap isn't on the table" once (the cereal box). `place` says "On the plate", "Too
  close to the cup", "Out of reach", "On the cup", "On the cereal box".
- **What else it can't do**: a joystick path; a feed (it resends one picture a second); and its
  green tint is a status colour as a fill on the image, which the style guide rules out.
- The geometry is re-implemented here (60 lines) rather than imported: this package is numpy,
  OpenCV and Pillow only, and place_container needs scipy and ROS.

## API added (`ramms_ui_tools.place`)

| Name | What |
| --- | --- |
| `Plane(a, b, c)` | The table, z = a x + b y + c in S; `z`, `height`, `normal`, `Plane.fit(points)` |
| `look_at(eye, target)` | T_S_cam of a camera looking at a point (mock scenes, tests) |
| `ray_plane(origin, direction, plane)` | Where a ray meets the plane in front of it, or None |
| `Camera(K, T_S_cam, size)` | `ray(uv)`, `project(P)`, `on_plane(uv, plane)`, `depth_point(uv, depth)`, `table_axes(plane, xy)` (the table's screen right and away) |
| `Footprint(label, radius= or size=, yaw=)` | The item's outline; `bound_r`, `outline_xy`, `outline` |
| `Obstacle(label, outline, height)` | Something on the table; `Obstacle.circle`, `Obstacle.from_box3d(box, plane)` |
| `PlaceMap(...)`, `.from_polygon`, `.from_grid` | The top-view grid and its codes; `check(xy, snap)`, `tap(camera, uv, depth=)`, `visible(camera)`, `candidates(camera, n, gap, inset)`, `outline_px`, `region_px` |
| `Verdict` | `ok`, `code`, `x, y, z`, `obstacle`, `snapped`, `words` |
| `reason_words(code, obstacle)` | The feed's words for a code |
| `PlacePicker(place_map, camera)` | The example's state: `tap`, `step`, `nudge`, `steps()`, `phase(button)` (the guide's `Phase`: press while the spot fits, else select), `clear`, `refuse`, `set_state`, `choice`, `message()`, `sentence()`, `layers(now)` |
| `FreeArea`, `SpotDots`, `Ghost` | The layers; `SpotDots` and `Ghost` expose `items` so the stick dial (`guides`) keeps off them |

No core module changed. `place` reuses `taps.Shape`, `taps.TapRipple` and two of `taps`'
private drawing helpers (`_shapes_mask`, `_label_pill`).

## What isn't verified

- Nothing here ran on the robot or against RammpUI. `engine_snippet.py` is written against
  place_container on `dev` (its `_look`, `_place_here_run`, `ui` words, `_PanelContext`) and was
  not imported or run.
- The free area is only as good as the look: a mis-calibrated scene camera moves every spot
  (place_container refuses a table seen tilted more than 3 degrees, and checks the camera
  against a marked spot).
- Named obstacles come from the segmenter's masks (`SceneCamera.object_points`) with no height,
  so "On the cup" for a tap on a cup's side needs aligned depth; without depth, only obstacles
  with a height (odom3d's 3D boxes through `Obstacle.from_box3d`) catch it.
- Joystick-only confirm: Place here is a panel button, as Grab is in example 05. A user who can
  neither tap nor reach the panel has no confirm; a hold-to-confirm on the stick would need a
  change to `guides` (a hold that confirms, not exits).
- A 4-way nudge (`^ v` away / nearer) is in `PlacePicker.nudge` but not bound: with `< > ^ v` all
  nudging, the phase would have no stick exit (R4).
- The footprint is checked as its bounding circle: a long rectangle (a tray) is refused more
  often than it needs to be.

## Files

- `preview.py`: a ray-cast stand-in (a table, a plate, a cup, a cereal box; the item and the
  gripper moving during the place), run through `Feed`, `PlacePicker` and `GuideModel` with a fake
  clock, scripted taps and a scripted stick, into `out/`: `tap.gif` (16 s, 7 fps, half size),
  `stick.gif` (8 s), `states.png`, `table_place.png` (720 x 720). `--process` draws in a worker.
- `engine_snippet.py`: the reference wiring into place_container's `place_here`.

```bash
uv run --python 3.10 --with-editable . python examples/09_table_place/preview.py --process
```
