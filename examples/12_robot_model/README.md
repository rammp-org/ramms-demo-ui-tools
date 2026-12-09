# 12: What the robot thinks

![The wrist camera settles on the fridge with the model on it (0.01 m); a run whose model is 0.31 m toward the robot: the white measured front stays put, the model's lines sit in front of it, the pill reads 0.31 m; Top view pressed opens the inset; Hide top view closes it](out/robot_model.gif)

## Why

On a hardware run (fridge_peering_mode, 2026-12-08) the fridge box from the scene-level detector
(odom3d) was 0.29 to 0.42 m toward the robot, and the arm planned against a fridge that wasn't
there. Nobody could see that from the seat: the feed showed the camera image and the items, not
the boxes cuRobo was planning around. This example draws that world model over the wrist camera
image, with the front the camera measured as a white frame and the distance between the two, so
a model that doesn't fit the fridge is visible at a glance.

**Warn only.** The overlay shows the model and the gap; it never stops, holds or gates the arm.
Whether the arm moves is decided exactly as before (fridge_peering_mode refuses a run whose two
front measurements disagree by more than 30 mm, on its own). **No tolerance yet**: the pill says
the distance on slate, with no pass or fail colour. `warn_above_m` (default `None`) is there for a
threshold chosen after testing; set and exceeded, the pill turns `ROLE_DANGER` and says "Model
off", still display only. **The top view is off** at the start of every run and opened by a
panel button.

![The biased model with the top view open: the model's lines in front of the white measured front, "Model vs camera · 0.31 m", and the plan with the fridge box ahead of the white front line, the items beyond it, the door, the arm, the camera's view, the chair and the user hatched](out/robot_model.png)

## What the user sees, phase by phase

| Phase | The feed | The panel (`RunUI.send`) | What the engine does and needs |
| --- | --- | --- | --- |
| **Front measured, boxes sent** (shelf view's look-at) | Thin light grey-blue lines over the fridge: the carcass, its cabinet and the open door as the planner holds them, each line on a dark edge. A white frame on the fridge's front: what the camera measured, with its word "camera". A pill at the top left, "Model vs camera · 0.01 m" | Shelf view's sentence and buttons, with **Top view** before Stop | Has measured the front (scene camera, SAM 3 cross-checked by depth) and pushed `fridge_boxes(front, cfg)` to cuRobo; publishes both. Needs nothing from the user |
| **Choosing** | The items as blue boxes, the selected one yellow (the one yellow thing); the lines stay on the fridge as the arm moves, projected with the camera's pose at each frame's stamp | Shelf view's | Shelf view's choosing loop; the model changes only when the boxes, items or selection do |
| **Front measured again** (the look-at's wrist check) | The white frame moves to the new measurement, the pill's distance with it | unchanged | `_check_front`'s wrist front replaces the scene's; the gap is recomputed. A disagreement still ends the run as it does today |
| **Model off** (e.g. `front_source: odom3d_unsafe`, or a front that slipped) | The lines sit visibly in front of (or beside) the white frame; the pill reads the distance, "Model vs camera · 0.31 m". With `warn_above_m` set and exceeded: "Model off · 0.31 m" on red | unchanged (a panel warning is a later choice, with the threshold) | Nothing different: display only |
| **Top view** (the user presses Top view) | A card in the corner furthest from the selected item: the plan from above, "Top view" in its head | The button now reads **Hide top view** | Toggles a flag; the next frame has the card |
| **Hide top view** | The card goes | **Top view** again | Toggles back |

The top view (all in arm_mount, forward up the card, the robot's left to its left):

- the model's boxes slate with a light outline (the carcass and cabinet read as one box), the door
  slab at its opening angle;
- the measured front as a white line: a model box in front of the white line is a model nearer
  the robot than the fridge;
- the items blue, the selected one yellow, and the open gripper where Grab will put it, dashed
  white (the Robotiq 2F-85's 85 mm stroke);
- the arm's joints as white links, the wrist camera's view as a faint wedge;
- the chair (cuRobo's seat layer) slate, and the user (its person layer) hatched: the space the
  arm keeps out of. The card fits the fridge, the arm and the front 0.3 m of the user; the rest of
  the chair runs off the card.

```mermaid
flowchart LR
    meas["FrontMeasure (scene) / _check_front (wrist)"] --> measured["RobotModel.measured(front)"]
    push["_push_world: PlannerWorld.push(fridge_boxes(front, cfg))"] --> planned["RobotModel.planned(boxes, front)"]
    items["the scan's items + the selection"] --> its["RobotModel.items(...)"]
    tfarm["TF: the arm's links in arm_mount"] --> arm["RobotModel.arm(points)"]
    measured --> scene[Scene]
    planned --> scene
    its --> scene
    arm --> scene
    cam["wrist Image"] --> decode["Feed decode: TF arm_mount -> optical frame at the image's stamp"]
    info[camera_info] --> K["scale_K"]
    scene --> layers["Scene.layers(T_cam_S, K, size, top_view=)"]
    decode --> layers
    K --> layers
    layers --> feed["Feed -> RammpUI overlay"]
    button["panel: Top view / Hide top view"] --> toggle["model.top_view"]
    toggle --> layers
```

## The model and the gap

- **The boxes are what the planner holds.** `cuboids_from_obstacles(d)` takes
  `self.arm.set_obstacles`' dict form directly (`name`, `position`, `rpy_deg`, `dims`), the list
  `obstacles.fridge_boxes(front, cfg)` returns and `PlannerWorld.push` sends; also a cuRobo layer
  file loaded with yaml (`{"obstacles": [...]}`, no `rpy_deg`), which is how the chair and the user
  come in. `rpy_deg` is extrinsic x-y-z (scipy's `from_euler("xyz")`, as `obstacles.rpy_deg`
  writes it): `rpy_matrix` is its inverse, tested against the engine's own function.
- **The items are measured**, not modelled: `items.Item.center` is in arm_mount from the wrist
  depth, so a wrong front does not move them. That is why, in the biased frames, the items sit
  where they are and the fridge's model sits in front of them: what the robot believed.
- **The gap** (`front_gap`) is the model's front centre minus the measured one, along the measured
  front's axes: `toward_robot` (+: the model is nearer the robot), `left`, `up`; the pill shows
  their length. The 12-08 bias was mostly `toward_robot` (85 to 417 mm) and `left` toward the
  hinge (74 to 195 mm); both count.

## Projection and clipping

`T_cam_S` takes arm_mount to the wrist camera's optical frame (x right, y down, z forward) at the
image's own stamp; `K` is the image's intrinsics (`boxes.scale_K` from camera_info when the stream
is resized). Each cuboid's 12 edges go through `boxes.cuboid_edges`, which cuts an edge where it
crosses the plane `min_z` (2 cm) in front of the camera rather than dropping the corner behind:
the open door's near end, which a biased model can put behind a close camera, keeps the part of
its edges the camera sees. The measured front's outline is cut the same way (`segments`). The
image points are mapped to frame px with the layout and clipped to the shown image with
`cv2.clipLine` (anti-aliased, 1/16 px). Lines: fixed boxes 2 px `TEXT_SECONDARY`, items 2 px
`ROLE_ITEM`, the selected item 3 px `ROLE_SELECTED`, each over a `DARK_TEXT` edge 1 px each side;
the measured front 3 px white.

## Pitfalls

- **Time the pose to the frame.** Look TF up at the image's stamp (the Feed's decode hook, or
  `FollowCamera` in the feed process), not the latest: the wrist moves fast and the lines would
  slide off the fridge. With no pose at all, draw no model (`FollowCamera` returns the overlay
  without it): a model drawn at a guessed pose is worse than none.
- **Send what the planner holds.** Call `planned()` only after `PlannerWorld.push` returned True,
  with the same list; after `clear()` there is nothing to show.
- **The message pill and the gap pill.** The gap pill sits at the top left; `Overlay.message`'s
  pill is centred at the top. Keep messages in the info band (no hints) while the model is on, or
  short.
- **Many lines.** The carcass and cabinet are nine slabs and the door: about 120 edges. They are
  thin and slate so the items and the selection stay on top; turn the model off (don't publish
  the layers) where it isn't needed.
- **Fronts in the same frame.** The model front and the measured one must both be in arm_mount
  (the engine's front dicts are).

## What isn't verified

- Nothing here ran on the robot or in the twin: the scene is drawn (fridge_peering_mode's own
  boxes and defaults, a stand-in camera pose and arm), the 0.31 m bias set by hand.
- Whether the lines read on the real wrist image (a dim interior, glare on the door) and whether
  a user understands "model vs camera" and the top view; the words are a first try.
- The snippet's hooks into fridge_peering_mode (`planned` in `_push_world`, `measured` after
  `_check_front`, the panel's extra button in `RosIo._send`) are written against
  feature/11-shelf-view 47e10cc and not run. ShelfFeed draws with its own `annotate.py` today:
  using these layers there means drawing its frame with this package (or porting the layers).
- The arm's link frames in TF, the chair layers' match to the real chair (gen_1_5's, copied
  12-08), and the wrist camera's K (640 x 400, 77.5 x 53.3 deg per shelf_view.md) are as named, not
  checked on the robot.
- A threshold for `warn_above_m`, and whether a panel warning should come with it.

## Prior art, and what this adds

| Where | What it has | Used here |
| --- | --- | --- |
| fridge_peering_mode `obstacles.py` | `fridge_boxes(front, cfg)`: carcass, cabinet, door slab, in set_obstacles' dict form; `rpy_deg` | The input form (`cuboids_from_obstacles`); copied into the preview to build the scene |
| fridge_peering_mode `front_measure.py`, `arm_views._check_front` | The measured front (SAM 3 + depth plane), measured again on the wrist; the front dict | `Front.of(dict)`; the measured frame and the gap |
| fridge_peering_mode `items.py`, `shelf_io.ShelfFeed` | Items in arm_mount with the front's axes; TF at the image's stamp, then the latest; camera_info K scaled | The items' cuboids; the pose lookup order (`camera_pose`) |
| fridge_peering_mode `body_layers.py`, `chair/` | cuRobo's seat and person layers (gen_1_5, rammp-deployments 727a51c) | The top view's chair and the user's keep-out |
| fridge_peering_mode `gripper_hulls.py` | The 2F-85's collision hulls | Only its size: the ghost is a plain open gripper (85 mm stroke), enough from above |
| this repo: `boxes` | `cuboid_edges` / `project_box3d` with the near-plane cut, `scale_K` | The wireframe's projection, unchanged; `segments` is the same cut for any segment |
| this repo: `parking.MiniMap`, `place.look_at`, `feedproc` | A plan card in a corner; a look-at camera; programs with `uses_frame` and TF in the feed process | The top view's card and corner choice; the preview's camera; `FollowCamera` |

## API added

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

## Files

- `preview.py`: the stand-in scene (fridge_peering_mode's `fridge_boxes` with its default
  parameters on a measured front 0.80 m ahead, a shelf, four items, the room) rendered through a
  640 x 400 wrist camera with a z-buffer, the model projected through the same camera, into
  `out/`: `robot_model.gif` (12.5 s, 4 fps, half size, RammpUI's panel sketched under the frame
  to show the toggle), `robot_model.png` (720 x 720, the biased model with the top view).
  `--process` draws in a worker process.
- `engine_snippet.py`: `RobotModel` (the engine's model, filled where fridge_peering_mode already
  has each piece) and the session's feed with the decode hook, the Top view button, and the
  `FollowCamera` alternative. It needs the RAMMP stack and is not imported by the tests.
- `tests/test_world.py`: rpy against the engine's function, the dict forms, the door's geometry,
  fronts and the gap's signs, the near-plane cut, the model lying on the drawn can to a pixel,
  the layers (pickle, render at 480 and 720, text >= 28 px, one yellow thing, no pass colour, the
  warn pill, the card's corner), FollowCamera, and the preview.

```bash
uv run --python 3.10 --with-editable . python examples/12_robot_model/preview.py
```

Drawing a frame takes 4.4 ms median in-process with the model, front and pill (laptop, 720 x 720;
0.6 ms without), 7.7 ms with the top view; `Scene.layers` 0.15 ms; the Overlay pickles to 2.5 kB
(4.5 kB with the top view) for the worker process.
