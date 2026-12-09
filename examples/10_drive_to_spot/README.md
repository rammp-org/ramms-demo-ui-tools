# 10: Drive to a spot

![A simulated driver follows the words from 2 m away to the spot in front of the fridge: aim, drive, the zone on the floor, stop short (the limit shows), creep in, parked, Start, the task begins](out/drive.gif)

## Why

Where the chair is parked decides much of whether a task works: the arm's reach, and whether
cuRobo finds a path in a tight space. fridge_peering_mode's shelf view spec says it plainly: "If
views are hard to plan, the fix is parking the chair further right/back, not loosening
obstacles". The person in the chair drives with the joystick. The engine knows where the chair
should be: the object (fridge, microwave, table) from perception, and the base pose its task
wants relative to it. This example shows that spot to a seated driver at a glance, says how far
off it they are in words, says when they are there, and hands off to the task. It never drives
the chair.

![Four states: aiming (turn right, 2 m forward), approaching (the zone on the floor), stopped short (Too far to reach), parked (Press Look inside on the panel)](out/states.png)

## What the driver sees, phase by phase

| Phase | The feed | The panel (`RunUI.send`) | What the engine does and needs |
| --- | --- | --- | --- |
| **Far** (more than 0.6 m from the spot) | The zone on the floor in perspective, in the selected item's yellow with its "park here" pill; its front edge (where the footrests stop) drawn thicker. The mini-map in a corner. The band: the next one or two moves, "▶ turn right · ▲ 2 m forward" | "Drive to the yellow spot in front of the fridge." Stop | Reads the chair's pose (TF odom → base_link) at 20 Hz and the object (odom3d) while far; needs the driver to drive there |
| **Near** (within 0.6 m) | The zone has gone under the footrests: the scene camera, 0.92 m up and pitched 7° down, sees the floor only from about 1.9 m ahead of base_link, so the last ~0.8 m is the mini-map's (zoomed in) and the words', "▲ 0.4 m forward · ◀ turn a little left" | "Nearly there. Line up with the yellow spot in front of the fridge." | Holds the target fixed (a goal that moves while the driver lines up is worse than one a few cm off) |
| **Stopped short** (still 1 s, not on the spot) | The limit as the message pill: "Too far to reach" | "Too far: the arm can't reach the top shelf. Drive forward." | Says what stopping here would cost, from the task's own `Reasons` |
| **Sideways, no room** | "▼ 0.4 m back" (after "◀ turn left" to square up) | "Nearly there. Back up, then come in again further right." | A chair can't drive sideways (below) |
| **Settling** (inside the tolerance) | "Stop here" | "Stop here." | Waits 0.4 s inside, so a chair rolling through doesn't count |
| **Parked** | A "✓ Parked" pill (a green tick and the word, on slate); title "Parked at the fridge"; the band: "Press [Look inside] on the panel ▼" | "Parked. Press Start to look inside the fridge." Look inside, Stop | Offers the task's button only now; leaves parked only past 1.5 times the tolerance |
| **Hand-off** | The task's own frame: the chip goes to "Robot arm · Fridge view" when it takes the base to SHARED (example 05) | the task's | The button pressed while still parked: the task starts from the spot |

Who has the stick stays on the chip all along (`guides.OwnerChip` through
`guide_for(base, Phase.driving())`): "Driving" while the base is ENABLED. If the base is IDLE or
e-stopped the chip says "Nobody · base idle" or "Nobody · e-stop" and the guide keeps going: it
doesn't need the base, only its pose.

```mermaid
flowchart LR
    det["/perception/object_detections (odom3d)"] --> face["face_from_box (or face_from_front)"]
    face --> model[ParkModel]
    spot[Spot: standoff, left, heading, tolerance, reasons] --> model
    tf["TF odom → base_link (MIB odometry)"] --> model
    model --> parking[Parking: state, steps, limit, sentence]
    parking --> panel["RunUI.send (when Parking.say changes)"]
    cam[scene camera frame] --> zone["floor_zone (pose at the frame's stamp)"]
    parking --> apply["Parking.apply + guide_for(...).apply"]
    zone --> apply
    apply --> feed[Feed → RammpUI overlay]
    panel -- "Look inside (parked)" --> task[the task starts]
```

## The spot

```python
from ramms_ui_tools.parking import ParkModel, Reason, Reasons, Spot, face_from_box

spot = Spot(
    standoff=0.45,  # the footrests 45 cm from the fridge's door
    left=-0.20,  # the chair 20 cm right of the fridge's middle: a left-mounted arm is centred
    heading_deg=0.0,  # square to the door
    reasons=Reasons(far=Reason("Too far to reach", "Too far: the arm can't reach the top shelf.")),
)
model = ParkModel(spot, face_from_box(center, size, R, toward=(chair.x, chair.y), label="fridge"))
parking = model.update(chair_pose, time.monotonic())  # Pose2D(x, y, yaw) of base_link in odom
```

- **Frames.** W is odom (z up; base_link is on the floor, rammp-deployments
  `gen_1_5/transforms/world.yaml`, so the floor is z = 0). A `Face` is the object's front on the
  floor: its centre, the heading of its outward normal, its width. The goal is base_link's pose
  in W (`Spot.goal`). Errors are measured at the footprint's centre, about the drive axle of a
  mid-wheel-drive chair, so turning on the spot never changes the position error.
- **Where the face comes from.** `face_from_box` takes odom3d's 3D box (moved into odom with TF
  at the message's stamp) and picks its side facing the chair. odom3d's fridge box counts an
  open door as fridge, 0.09 to 0.42 m toward the robot (fridge_peering_mode's front_measure
  report): for anything that needs centimetres use a measured front, `face_from_front(origin,
  normal_into, width)`, as fridge_peering_mode's dicts give it.
- **The tolerance** (`Tolerance(along=0.10, across=0.08, yaw_deg=8, exit=1.5)`) is the "good
  enough" zone. Every value here is a stand-in: measure each task's in the twin (gengar), the
  way shelf view found its spot, and log the offset each run starts from.

## Words for a chair that can't move sideways

A power chair drives forward and back and turns on the spot. "0.1 m left" is not something a
driver can do, and the first version of this guide said it: the simulated driver (below) then
shuffled back and forth near the spot for 60 s without parking. The words now follow what a
helper standing beside the chair would say:

- **Still to go:** aim down the spot's centreline at a point up to 0.8 m ahead of the chair
  (pure pursuit, never past the spot). Within 4 cm of the line, aim straight along it. Turn first
  ("▶ turn right") when the aim point is more than 20° off (10° when near), else drive ("▲ 2 m
  forward"), adding "◀ turn a little left" past half of that.
- **Too far sideways for the distance left** (a way in steeper than 45°): square up to the
  object, back up straight until there is room for a 27° way in, then come in again. The
  squaring matters: backing up while turned undid what the way in had gained sideways, and the
  driver looped. The simulator found both loops.
- **Past the spot:** back up. **In place but turned:** turn on the spot.

Distances are rounded (5 cm under 0.3 m, 10 cm under 1 m, else 0.5 m); turns are words ("a
little", plain, "quarter turn", "turn round"), not degrees.

**Measured** (the preview's `Driver`, which reads only the first move, as someone glancing at
the band would): from 47 starts (7 chosen, 40 random within ±1.5 m and ±86°, all facing the
fridge's side of the room) all 47 park, in 7.3 s median and 20.6 s at most, every one inside the
tolerance; the panel's sentence changes 4 times median, 5 at most
(`tests/test_parking.py::test_a_driver_following_the_words_parks` runs five of them).

## No flicker

| What | Hysteresis |
| --- | --- |
| Parked | in after 0.4 s inside the tolerance; out only past 1.5 times it |
| Far / near | near within 0.6 m, far again past 0.8 m |
| Turn first / steer a little | on past 20° / 10°, off under 12° / 6° (halved when near) |
| Back up and come in again | until there is room for a 27° way in, not just 45° |
| Distances in words | change only 3/4 of a rounding step away from what they say (2 cm of noise at a rounding edge doesn't flip "0.4 m" and "0.3 m") |
| Turn words | hold 3° past their level's edge |
| The limit | after 1 s still (under 3 cm/s and 3°/s), gone when moving again (over twice that) |
| The panel | re-sent only when `Parking.say` changes (state, the limit, backing up), at most every 1.5 s for the same state (the snippet) |
| The map's zoom | 2.5, 4 or 7 m; out at once, in only with a tenth to spare |
| The map's corner | bottom right unless another corner hides clearly less of the zone (10% of the card) |

## The look

- **The zone is the one yellow thing**: it is what the driver is steering for, the target of
  their input, like the selected item in examples 01 to 05. The same zone on the mini-map is the
  same target in another view (as RammpUI draws its selected object amber in the 3D view and the
  feed draws it yellow). Its outline has a dark edge so it shows on a light floor.
- **Parked is a word and an icon**: a green tick (`SUCCESS`, a mark on slate, 3.4:1) beside
  "Parked" (white on slate, 7.6:1), the title "Parked at the fridge", and the band naming the
  button. Never a green zone: status colours aren't fills on the image.
- **The mini-map is chair-up**: the chair fixed near the bottom, pointing up, as the joystick
  drives it: push forward and the chair moves up the map. The object is slate with a white
  outline and its face thicker, its name in a blue pill. The card is 236 px at 720, all text 28
  px or more.
- **Words in the band, sentences in the panel**, as the style guide asks. The band's words use
  the hint arrows (`^ v < >`), drawn as triangles.

## Prior art, and what this adds

| Where | What it has | Used here |
| --- | --- | --- |
| rammp-deployments `december_2026/sheppy-manifest.yaml` | odom3d (`object_tracker`): `/perception/object_detections` with 3D boxes, tracked in `odom`; the MIB's `odom → base_link` (`/base/odom`, ~19 Hz on snorlax); the scene camera (`/scene_camera/color/*`); `ui_map_stream` | The object's box, the chair's pose, the camera |
| rammp-deployments `config/robots/flatbot/transforms` | base_link → arm_mount → scene_camera | The preview's camera (0.92 m up, 24° left, 7° down) |
| rammp-orchestrator (`dev`, `feat/orchestrator`) | `IntentType.MOVE_BASE` (an engine yields it, "out of reach"), handled only by a mock `base_navigation` engine; `WorldState.base_pose` `{x, y, yaw}` | Nothing to reuse: nothing chooses a task's start pose, and nothing real drives to one. A `Spot` is that choice; MOVE_BASE could carry one if a navigation engine ever exists |
| rammp-UI-bridge `map_stream_node` | Sends nvblox's mesh and base_link's pose in it to RammpUI's 3D view (MESH_BLOCKS on RMSS channel 200, pose at 15 Hz) | Complements it: RammpUI's map shows where the chair is in the room, not where a task wants it. Only the engine knows that. A later step could send the goal footprint to RammpUI's 3D view as a marker on the same channel; this example keeps it in the engine's own frame |
| fridge_peering_mode `docs/shelf_view.md`, front_measure | "Park further right/back"; odom3d's fridge front is biased by the open door | The fridge's spot is to the right; prefer the measured front |
| this repo: `guides`, `boxes`, `render` | The owner chip, `PressBand`, the message pill, hint arrows, `project_box3d`'s near-plane cut | Reused; `project_polygon` is that cut for a filled polygon (Sutherland-Hodgman), checked against `project_box3d` in the tests |

## Pitfalls

- **Time the camera's pose to the frame.** Project the zone with `odom → optical frame` looked
  up at the image's own stamp (the snippet does it in the Feed's `decode` hook), not the latest:
  the chair turning at 0.5 rad/s moves the zone ~20 px in 150 ms on a 640 px image.
- **The floor is z = 0 in odom**: true while base_link is on the floor and odom is level. A ramp
  or a threshold strip breaks it slightly; the mini-map doesn't care.
- **The last 0.8 m are off the scene camera.** The front fisheyes (`fisheye_front_*`, gen_1_5)
  see the floor right in front of the footrests and could carry the zone to the end, but they
  need their distortion model in the projection: not done.
- **Don't move the goal while near.** Refresh the object while far (odom3d tracks it in odom);
  hold it once near.
- **Odometry drift** over a 3 m approach is small; over a long drive, re-detect.
- **Never drive.** No `"base"` in `required_resources`, no `/rammp/drive_command`, no
  `/base/acquire_control`. A Stop or cancel just ends the guide; nothing moved.
- **Tolerances are the task's**: tight enough that the task works from anywhere inside, loose
  enough that a driver gets there in a few seconds. Too tight and people stop short and press
  Stop. Consider a "Start anyway" button once stopped near the spot (not done).

## What isn't verified

- Nothing here ran on the robot or in the twin: the scene is drawn, the driver simulated.
- The `Spot`, `Tolerance` and `Reasons` for the fridge are stand-ins, as is the chair's
  `Footprint` (base_link −0.10 to 1.10 m, ±0.34 m) and the scene camera's K (640 x 400, ~95°).
- Whether a seated driver finds the chair-up map and the words easy, and whether the zone on the
  floor reads correctly on the real camera and screen.
- The snippet's TF frames (`odom`, the scene camera's optical frame name in the image header)
  and odom3d's message fields are as the manifest and fridge_peering_mode use them, not run.

## Files

- `preview.py`: a drawn kitchen (flatbot's scene camera extrinsics, a fridge, counters, 60 cm
  tiles) seen from a chair a simulated driver steers by the guide's first move, through the same
  `Feed`, `ParkModel` and layers an engine uses, into `out/`: `drive.gif` (13 s, 4 fps, half
  size), `states.png` (four states, half size), `drive_to_spot.png` (720 x 720). It prints the
  panel's sentences and where the chair parked. `--process` draws in a worker process.
- `engine_snippet.py`: a reference `execute()`: odom3d's box into odom, `face_from_box`,
  `ParkModel` in a 20 Hz loop on TF's pose, the zone projected for each frame at its stamp in the
  Feed's hooks, the panel's sentence and the button, the hand-off. It needs the RAMMP stack and
  is not imported by the tests.
- The package: `ramms_ui_tools.parking`.

```bash
uv run --python 3.10 --with-editable . python examples/10_drive_to_spot/preview.py
```

Drawing a guided frame takes 2.3 ms median in-process (laptop, 720 x 720; 0.6 ms without the
zone and map), `update` 0.03 ms, `floor_zone` 0.04 ms; the Overlay pickles to under 1 kB for the
worker process.

## API added (`ramms_ui_tools.parking`)

| Name | What |
| --- | --- |
| `Pose2D(x, y, yaw)` | A pose on the floor: `a * b`, `inverse()`, `a.to(b)`, `points(xy)`, `matrix()`, `from_matrix(T)` |
| `Footprint(back, front, right, left)`, `CHAIR` | The chair's outline in base_link (a Gen1.5 stand-in); `centre`, `corners()` |
| `Face(x, y, yaw, width, depth, label)` | An object's front on the floor in W, outward normal heading `yaw`; `frame`, `outline()`, `edge()`, `moved(pose)` |
| `face_from_front(origin, normal, width, into=True)` | A Face from a measured front (fridge_peering_mode's dicts: normal into the object) |
| `face_from_box(center, size, R, toward)` | A Face from a 3D box in W: its vertical side facing `toward` |
| `Spot(standoff, left, heading_deg, tolerance, reasons)` | Where the chair should stand by a Face; `goal(face, footprint)` → base_link in W |
| `Tolerance(along, across, yaw_deg, exit)`, `Reason(short, sentence)`, `Reasons(far, close, left, right, turned)` | The good-enough zone; what stopping off it costs, per way |
| `offset(pose, goal)` → `Offset(ahead, left, yaw)`, `toward(pose, goal)` | The chair off its spot in the spot's frame; the spot from the chair |
| `ParkModel(spot, face, footprint, task=, ...)` | `update(pose or None, t)` → `Parking`: the words for a chair that can't move sideways, with the hysteresis above |
| `Parking` | `state` (`NO_POSE`, `FAR`, `NEAR`, `SETTLING`, `PARKED`), `steps`, `hints`, `limit`, `sentence`, `say`, `offset`, `goal` / `face` in the chair's frame, `span`; `apply(overlay, zone, button=, panel_side=)`, `layers(zone)` |
| `Step(kind, amount)`, `words(step)`, `metres(a)`, `turn_level(deg)`, `plain(hint)` | One move (`FORWARD`, `BACK`, `TURN_LEFT`, `TURN_RIGHT`) and its words |
| `optical(T_base_body)`, `R_BODY_OPTICAL`, `camera_from_world(pose, T_base_cam)` | A camera's optical frame; T_cam_W for a chair pose |
| `project_polygon(P_W, T_cam_W, K)`, `project_floor(xy, T_cam_W, K)` | A planar polygon on the image, cut at the near plane; None when wholly behind |
| `floor_zone(goal, T_cam_W, K, footprint)` | The goal footprint and its front edge on the image: a `FloorZone` |
| `FloorZone`, `MiniMap`, `StatusPill` | The layers: the zone on the floor (z 24), the chair-up map card (z 26), the "✓ Parked" pill (z 40) |

No core module changed.
