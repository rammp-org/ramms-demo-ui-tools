# 13: Where to park, from the success data

![The floor box: a simulated driver brings the chair from 2.7 m to the fridge on the scene camera, following a yellow box on the floor ("park inside") and the same box on the map, and parks off-centre: "Parked", "Press Open the door on the panel"](out/floorbox_fridge.gif)

## Why

Every kitchen task works only from some chair placements, and teams are now measuring which.
Caelin's kitchen placement grids plan every fridge and microwave task in sim from a few thousand
placements each. Swapnil's microwave line-up guide (PR #173, `line_up.py`) already shows the
person in the chair where the door must be, and it is on the robot. It steers to **one**
reference placement within a hand-set tolerance.

Alex's rule: **account for the variability**. If a task doesn't care about an axis, don't make
the driver line it up to the degree. This example turns the success data into:

- a **zone**: where every task the engine will run works, with a margin for perception noise;
- a **target**: the most robust point of that zone (the floor box), or the nearest one (the
  wrist camera's ghost);
- the **slack**: how far each axis can be off there.

The main design is the **floor box**: example 10's yellow box on the floor, sized from the data,
with one rule for the driver: *get the chair inside the box*. The fridge gets a roomy box and
parks on the scene camera. The microwave gets a snug one; close to it, the arm takes its view
pose and Swapnil's wrist-camera ghost finishes the last centimetres. The two earlier designs,
"zone" and "gauges", remain as alternatives for that wrist-camera step.

![The floor box at nine states: the fridge's roomy box and the microwave's snug one from 2 m, the fridge near (the map carries it), 9 cm right and 4° turned (the fridge parked, the microwave told to correct), the hand-off (Stop here), the wrist ghost, lined up, and no zone](out/states_floorbox.png)

## The floor box

### What the driver sees, phase by phase

| Phase | The feed | The panel (`RunUI`) | The engine |
| --- | --- | --- | --- |
| **No zone** (the requested tasks don't share a cell) | The scene camera, no box; the band: "No spot to close the door" | "The arm can't close the door anywhere in front of the microwave in the planning data. You can line up for the rest: …" with **Line up for the rest** and Stop | `region.empty`. Asks; on "for the rest" uses `explain().partial` |
| **Looking** | "Looking for the fridge" | "Looking for the fridge. Keep the chair still for a moment." Open anyway, Stop | Waits for the appliance's Face and handle in odom (odom3d's box, or a measured front) |
| **Far** | The scene camera with the **box on the floor**, in the selected item's yellow, labelled "park inside", its front edge (where the footrests stop) thicker. The **map** in a corner shows the same box, the chair (white, pointing up) and the appliance. The band: one or two moves, "▶ turn right ▲ 2 m forward" | "Drive the chair into the yellow box in front of the fridge. Or press Open anyway." | `ParkModel(region=RegionSpot(..., aim="box"))` at the pose rate, steering to the box's middle (the most robust cell) |
| **Near** (the box under the footrests) | The box has left the image. gen_1_5's scene camera, 0.88 m up and turned 19° left, sees the floor only from 0.9 to 1.5 m ahead of base_link: 0.3 to 0.9 m past the footrests. The map (zoomed in) and the words carry the rest: "▲ 0.15 m forward" | "Nearly there. Get the whole chair inside the box: the map in the corner shows it, and the words under the camera." | The words' tolerance is the region's slack: an axis with slack to spare gets no words |
| **Parked** (in the region, even off-centre) | "✓ Parked" pill, title "Parked at the fridge", the band "Press [Open the door] on the panel" | "Parked at the fridge. Press Open the door." **Open the door**, Stop | In = the region's zone with its hysteresis, then 0.4 s settled. 9 cm right and 4° turned is parked at the fridge |
| **Hand-off** (tight tasks only) | Within 0.30 m of the target the band says **"Stop here"**. Once the chair is still: "Arm moving to look", the chip "Robot arm" | "Stop here. The arm will look at the microwave to line up the last centimetres.", then "The arm is moving to look at the microwave." | `lineup.is_tight(spot)` (some side of the box's slack under 3 cm or 2°) and `hand_off_now(parking)`; then `self.arm.go_to_preset(view)` with the chair still |
| **Wrist ghost** (tight tasks) | Swapnil's ghost on the wrist camera (the "zone" design below): the dashed yellow door where it must be, the blue live one, "From above", the words in cm, then "✓ Lined up" | "Line the chair up with the microwave: drive forward, …", then "Lined up with the microwave. Press Open the door." | `RegionSpot(aim="nearest")`, the line-up's tuning, the measured handle |

![The microwave: no spot for all five tasks, the snug box for the other four, "Stop here" within 30 cm, the arm moves, the wrist camera's ghost finishes, lined up](out/floorbox_microwave.gif)

### How the box is sized

The box is the chair's footprint at the most robust cell, grown by the slack there
(`placement.grown_box`). The slack is measured in the chair's own moves: forward/back along its
heading, sideways (+ left), and turning on the spot about the footprint's centre. So it maps
straight onto the chair's frame (base_link: x forward, y left):

```
                 front + slack.ahead[1]  (forward: the footrests' stop line, drawn thicker)
          +------------------------------+
          |                              |
 left +   |      +----------------+      |   right + slack.left[0]  (slack.left[0] <= 0)
 slack.   |      |   the chair    |      |
 left[1]  |      |  (footprint)   |      |
          |      +----------------+      |
          +------------------------------+
                 back + slack.ahead[0]  (slack.ahead[0] <= 0)
```

Each edge moves out by the larger of:

- that side's slack (the chair driven or shifted alone to the edge is still in the zone);
- the corners' sweep when the chair turns alone through the yaw slack.

The box stays square to the target's heading.

The signs come from the data's frame. The placement is the handle seen from arm_mount, so a
chair that moves right sees the handle further left (y up), and one that backs up sees it
further ahead (x up). `tests/test_placement.py` checks this against the fridge's data:

- 15 cm right is inside both the zone and the box, and 15 cm left is outside both;
- 5 cm forward or back is inside, and 10 cm back is outside.

| The box (the chair is 1.20 × 0.68 m) | Fridge: open, close, look inside, grab | Microwave: open, take out, put in, press Start |
| --- | --- | --- |
| Size | 1.32 × 0.98 m | 1.24 × 0.78 m |
| Beyond the chair: back / front | 5.7 / 6.0 cm (slack) | 2.1 / 2.1 cm (the turn's sweep; the slack is 0.7 / 1.0) |
| right / left | 17.7 / 12.0 cm (slack) | 5.7 cm (slack) / 3.9 cm (the turn's sweep; the slack is 1.0) |
| Finished on | the scene camera | the wrist camera (tight: within 0.30 m, hand off) |

**The box is a guide; the region decides.** The slack is one move at a time, and the zone isn't
a box. Some cases:

- 9 cm right and 4° turned: parked at the fridge; the microwave asks for a correction.
- 3 cm back as well: the chair is inside the fridge's box, but the turn swings the handle out of
  the zone, so it is not parked yet. The words say what to do.

Sampled over ±20 cm, ±30 cm and ±12° round the target:

| | Fridge | Microwave |
| --- | --- | --- |
| Chairs wholly inside the box that are in the zone | 67% (of 1028 samples) | 49% (of only 39: the box is snug) |
| Placements in the zone that are inside the box | 34% (the zone reaches past the robust cell's one-move slack) | 19% |

So "Parked" can come at the box's edge or just outside it. In the fridge run, the chair parks
2 cm short, 6 cm right and 2° turned, inside the box.

### Why the map draws the box, not the chair-sized target

The map is the only guide for the last metre, so it must show what the floor showed. Both draw
one `parking.ParkBox`:

- `RegionSpot.box(face)` gives the box in odom; the floor projects it with the camera's pose at
  the frame's stamp (`lineup.box_zone`, which is `parking.floor_zone`);
- `Parking.box` is the same box in the chair's frame, and `MiniMap(box=)` draws it.

The box is fixed in odom: it doesn't follow the chair when the target becomes "here" inside the
zone. A test checks that the card's and the floor's corners agree.

## The alternatives at the view pose: zone and gauges

Both use Swapnil's look from the robot:

- the ghost of the door's front: blue where it is, dashed yellow where it must be;
- the hint words in the band;
- a green "✓ Lined up" pill, then "Press [Open the door] on the panel".

"Zone" is the floor box's wrist-camera step for tight tasks. Either design can also be the whole
guide when the chair starts near the view pose.

![The zone design at six states: far, near, the angle ignored, inside but not centred (Lined up), the microwave's 1 cm zone, and no zone](out/states_zone.png)

| Phase | A "zone" | B "gauges" | The panel (`RunUI`) | The engine |
| --- | --- | --- | --- | --- |
| **No zone** | No target. The band: "No spot to close the door". The live outline in blue only | Same | As the floor box's | As the floor box's |
| **Looking** (no front yet) | "Looking for the microwave" | Same | "Looking for the microwave. Keep the chair still for a moment." Open anyway, Stop | Waits for the measured front (median of a few) |
| **Far / near** | The yellow ghost at the target, with a soft yellow **slack band** under its bottom edge: how far forward or back it can be. The **"From above"** card shows the zone's cross-section at the target's heading (tinted), the target door line (dashed, with a dot at the handle) and the live one (blue). The band: one or two moves, "▲ 20 cm forward" | The ghost, plus three bars: **Distance, Side, Angle**. Each bar's green band is the slack, a marker shows the chair, and a word says how far: "20 cm far", "ok" | "Line the chair up with the fridge: drive forward, following the arrows under the camera. Or press Open anyway." Open anyway, Stop | `ParkModel.update` at the pose rate. `RegionSpot.fix` gives the target, slack and zone slice (about 2 ms) |
| **An axis that doesn't matter** (fridge at −10°) | No turn word: the band says only the distance | "Angle: ok", the marker inside a wide green band | Same | The slack's turn range covers −10°, so turning is not asked |
| **Nearly** | "Nearly lined up. Hold still." | Same | Same | Inside; settling (0.6 s) |
| **Lined up** (inside, even off-centre) | "✓ Lined up" pill, the ghost green on the live front; the card's zone and line green | "✓ Lined up", every bar "ok" | "Lined up with the fridge. Press Open the door." **Open the door**, Stop | The task starts from where the chair is. Leaves "Lined up" only past the hysteresis |

![The gauges design at the same six states](out/states_gauges.png)

The two differ in one way:

- **A** shows *where* the acceptable places are: the zone from above, and the band on the
  ghost.
- **B** shows *how precise* each axis must be: the bars.

A is closer to Swapnil's ghost_top. B extends his gauges, whose bands were a fixed tolerance.

Run-throughs: `out/wrist_fridge.gif` and `out/wrist_microwave.gif`, A left and B right.
Single 720 frames: `out/zone.png`, `out/gauges.png`, `out/floorbox.png`.

## The data format

`ramms-placement/1` is one JSON file per appliance and mount height
(`data/fridge.json`, `data/microwave.json`, `data/microwave_m0572.json`). It is task-agnostic:
each task is a list of samples on one grid.

```
              +x (ahead of the arm)
               ^
               |    the appliance        the placement (x, y, yaw) is the closed door's
          =====|==[bar]=====  door        handle-bar front, at mid-bar height, seen from
               |  ^ yaw: the door's        arm_mount (the arm's base on the chair):
               |  | inward heading         +x ahead, +y left, z up; yaw in deg from +x
               |                           toward +y, 0 = the door square to the chair
   +y <--------o arm_mount (z 0.502 m up on gen_1_5)
             [chair]
```

The frame moves with any kitchen. The engine measures the front (SAM 3 and depth in
fridge_peering_mode; the handle in the microwave's `placement.py`; from far, odom3d's box and
where the handle is on it), and `RegionSpot.placement` turns base_link's pose into (x, y, yaw).

| Key | What |
| --- | --- |
| `format`, `appliance`, `mount_m`, `frame` | The version, the appliance, the arm mount's height, and the frame in words (above) |
| `grid.x`, `grid.y`, `grid.yaw` | `{from, to, step}` (m, m, deg). Each sample stands for its grid cell, ± half a step on every axis |
| `tasks.<task>` | `label` (words for the panel), `variant` (the variant counted, as REPORT.md's `--require`), `code` (the planner's commit), `note`, `refusals` (the planner's reasons, counted) |
| `samples[]` | One per (task, source): `{"task", "source": "sim_plan" \| "robot", "columns": [x, y, yaw, attempts, successes], "rows": [...]}`. Off-grid rows (robot runs) snap to their cell |
| `meta` | `source`, `not_modelled`, `results` (where it was converted from), `require`, `converter` |

The cell outcome: robot rows, when present, override sim (success rate ≥ `robot_min_rate`,
default 0.5); else sim: 1 worked, 0 failed, -1 never ran. Converting Caelin's data:

```bash
uv run --python 3.10 --with-editable . python -m ramms_ui_tools.placement \
  ~/code-stuff/placement-grid-data/kitchen_placement_grid_2026-12-09/results \
  --appliance fridge --out examples/13_placement_zone/data/fridge.json
# microwave: --appliance microwave; results_m572 with --mount 0.5724
```

The converter applies REPORT.md's `combine.py --require` variants (`fridge_close[hold=1]`,
`fridge_grab[item=shelf,start=lookat,variant=fingers_at_grip]`, `mw_button[button=start_30s]`).
A press counts as OK on `ok_no_wall`, and a rerun that planned counts as OK. It reproduces
REPORT.md exactly:

- the fridge has 368 shared cells, split by yaw as REPORT.md splits them;
- the microwave has 0 cells for all five tasks at both mounts;
- the microwave's best partial set (without close) has 8 cells.

**This data is sim planning only.** It is cuRobo with the gen_1_5 config, a fake arm that jumps
to each move's end, and the demo twin as perfect perception. It doesn't model grip, contact
force, door dynamics or real perception error. A cell that plans may still fail on the arm (see
"Sim and robot disagree" below).

### Adding robot results

Log each attempt's placement (the microwave's `placement.record` does already) and its outcome,
then add them:

```python
from ramms_ui_tools.placement import ROBOT, load_placement, robot_rows

data = load_placement("data/microwave.json")
# records as the microwave's placements.jsonl logs them: task, ok, handle_in_base, normal_in_base
# (placement_from_front turns those into x, y, yaw); or give x, y, yaw directly
runs = [{"task": "close", "ok": True, "x": 0.683, "y": -0.178, "yaw": -2.2}]
data.add_runs("mw_close", ROBOT, robot_rows(runs, "mw_close"))
data.save("data/microwave.json")
```

Robot rows keep their exact placement and snap to the grid's cell for the zone. A cell with
robot runs follows them, not the sim. Rows outside the grid are kept and ignored by the zone.

## The zone, the target and the slack

`PlacementRegion(data, tasks, margin=Margin(0.015, 0.015, 1.5))` is pure and stateless.

- **Feasible:** cells where every requested task works (the intersection).
- **Good zone:** placements whose whole margin box (±1.5 cm, ±1.5° by default; Swapnil re-takes
  the face at that) lies in feasible cells. This is erosion, checked exactly with a 3D
  summed-area table over the cells, for any point, not only cell centres. Being "in" then means
  a placement error the size of the perception's noise still lands in a cell that worked, not on
  the knife-edge between a pass and a fail. Outside the grid counts as infeasible.
- **The robust cell** is the cell with the most feasible cells around it (Chebyshev depth). It
  is the floor box's target, and the wrist guide's before the first pose. Ties go to the
  smallest |yaw|, then the most feasible neighbours within ±2 steps, then nearness to the centre
  of the deepest cells. For the fridge this is REPORT.md's (0.84, −0.25, 0°).
- **The nearest target** (the wrist guide, `aim="nearest"`) is the zone's point the chair
  reaches most cheaply from where it is now:
  - The cost is 1 per cm forward or back, 2 per cm sideways (a chair can't strafe), and 1 per
    degree. These are L1 because the driver makes one move at a time.
  - The search runs on a 1 cm / 1° lattice of the zone eroded a further half margin, so arriving
    is clearly inside.
  - The target is kept unless another is clearly cheaper (15% and 0.5), so it doesn't jump with
    noise.

  With either aim, once inside, the target is where the chair is: **inside but not centred is
  "Lined up" / "Parked"**.
- **Slack:** at a placement, how far the chair can drive forward or back, step sideways and turn
  on the spot, one at a time, and stay in the zone.
  - Turning is about the footprint's centre (gen_1_5's drive axle, below), so a turn also moves
    the handle in arm_mount (it is 0.9 m away). The turn slack is therefore narrower than the
    data's yaw range.
  - Slack sets the words' tolerance (the nearer side per axis, at least 1 cm / 1°): an axis with
    slack to spare gets no words.
  - The gauges show it at the target's forward/back midpoint (`slack_around`), where a driver
    arriving at the zone's edge settles. At the edge itself the other axes' slack is a sliver.
- **Hysteresis:** in at the full margin, out only past half of it (the point must leave the zone
  eroded by 0.5× the margin), then ParkModel's own settle. A 1 cm wobble at the edge doesn't
  flicker.
- **Empty:** if no cell passes every task, `explain()` names the task(s) that exclude it (the
  fewest tasks whose removal gives a zone, then the most cells), that best partial set, and
  which tasks work nowhere at all. The microwave's five tasks give "No spot to close the door".
  The guide draws no target, says it in words, and offers "Line up for the rest" (open, take
  out, put in, press Start).

| Zone (margin 1.5 cm / 1.5°) | Fridge: open, close, look inside, grab | Microwave: open, take out, put in, press Start |
| --- | --- | --- |
| Feasible cells | 368 (3 cm × 3 cm × 6°) | 8 (5 cm × 5 cm × 6°) |
| Target (robust cell) | (0.84, −0.25, 0°), depth 2 | (0.80, −0.25, 0°), depth 1 |
| Slack there: forward / back | −5.7 / +6.0 cm | −0.7 / +1.0 cm |
| sideways (right / left) | −17.7 / +12.0 cm | −5.7 / +1.0 cm |
| turn on the spot (right / left) | −7.2 / +5.5° | −3.8 / +0.5° |
| Zone's extent x / y / yaw | 0.66–0.92 m, −0.52–0.13 m, −19.5–18.5° | 0.79–0.80 m, −0.26–−0.20 m, −7.5–12.5° |
| Good zone / feasible volume | 43% | 24% |

- All five microwave tasks give no zone: close plans nowhere, at mount 0.502 or 0.5724.
- The fridge needs about ±6 cm along, a 30 cm wide band sideways, and about ±6° of turn.
- The microwave without close needs 1–2 cm along, so it hands off to the wrist camera.

### The chair's footprint: where it turns

parking's `CHAIR` footprint puts base_link 0.49 m behind the drive axle, as on flatbot. On
gen_1_5, rammp-deployments `gen_1_5/transforms/world.yaml` (2026-12-08 fit) says "base_link is
likely at the drive axle". With `CHAIR` and gen_1_5's arm_mount (0.0775 m ahead of base_link),
two things go wrong:

- the footrests would be 1.10 m ahead of base_link, past the fridge's handle (0.92 m) at the
  data's own target;
- turns would be about a point 0.5 m ahead of where the chair turns.

`placement.GEN15_FOOTPRINT` is the same stand-in outline moved 0.49 m back, centred on the
axle, and `GEN15` uses it. Only the turn slack depends on it: the fridge's turn slack is
−7.2 / +5.5° with it and was −8.2 / +7.5° with `CHAIR`. Swapnil's `line_up.py` has the same
mismatch (the patch fixes it). Measure the real chair.

## Sim and robot disagree

Swapnil's reference placement (`start_placement.json`) is (0.683, −0.178, −2.2°), sim cell
(0.70, −0.20, 0°). On gen_1_5 on 12-08 the open and the close both worked there. In the grids,
open plans at that cell, but close, take-out, place and button fail. The sim's zone for open,
take-out, place and button is 11 cm further back.

Adding that one robot run (open and close) to the sim grid gives a one-cell zone. Because of
the margin and the 5 cm cell, that zone doesn't contain the run's own placement. Robot data
needs a finer grid or several runs before the region can replace his reference for the
microwave. The patch keeps his reference unless a data file is given.

## Swapnil's patch

[`line_up_patch.md`](line_up_patch.md) is the patch for `capabilities/microwave/microwave/line_up.py`
on `feature/microwave-line-up-guide`. It is the floor box's last step (the wrist ghost) on the
region. It isn't applied (his branch is his):

- two node parameters: the data file and the tasks;
- `GEN15_FOOTPRINT` for his `FOOTPRINT`;
- `RegionSpot` anchored at his handle;
- `ParkModel(..., region=spot)` in place of his `Spot`/`Tolerance`;
- the ghost drawn at `parking.zone.target`;
- his gauges fed from `parking.zone.band`.

Without a data file it behaves as now.

## Pitfalls

- **The front's reference point must be the data's.** Caelin's grids use the handle-bar front at
  mid-bar height. From far, odom3d gives a box, not a handle: say where the handle is on that
  front (`placement.anchor_for(face, handle_W)`), or the box is off by the handle's offset.
- **Time the scene camera's pose to the frame** (example 10): the box is projected with
  `odom → optical frame` at the image's own stamp.
- **The last metre is off the scene camera.** The map and the words carry it. Drivers must
  trust the card; whether they do is untested.
- **The mount height matters.** The microwave's grid at 0.5724 m differs from 0.502 m. Pick the
  file for the chair's mount.
- **The fridge zone has holes** at some yaws (cells that failed amid ones that worked). The "From
  above" card draws them as they are, stair-stepped.
- **A 1 cm deep zone** (the microwave without close) can't be finished from the scene camera:
  hence the hand-off. On the wrist camera it is still hard to reach.
- **Don't let the face jitter.** Take it as a median of a few measurements and rebuild the model
  only when it moves past the margin (the snippet does both), or the target moves under the
  driver.

## What isn't verified

- **Nothing ran on the robot, in the twin, or on RammpUI.** The camera images are drawn
  stand-ins:
  - the floor box uses example 10's kitchen (plus a microwave on the counter), gen_1_5's scene
    camera extrinsics (cameras.yaml, 2026-12-09) and example 10's stand-in K;
  - the wrist views use Swapnil's extrinsics and K for the microwave, and a guess for the
    fridge.
- **`GEN15_FOOTPRINT` is a stand-in:** parking's outline moved to the axle, which world.yaml
  says is *likely*. The box's position and the turn slack depend on it.
- **The data is sim planning only** (above). The single robot comparison point disagrees with
  it.
- **Not tested with people or real noise:**
  - whether the margin (1.5 cm / 1.5°) and hysteresis suit real perception noise;
  - whether seated drivers read the box and map well, or prefer zone or gauges for the last
    step;
  - whether the 0.30 m hand-off and the arm's move to the view pose feel right.
- **The driving is simulated.** Both runs come from a simulated driver who drives exactly. A
  1 cm zone with a real joystick is untested.
- **`engine_snippet.py` and the patch are not run:**
  - the TF frames, topics, `find_appliance` and the view preset are sketches;
  - the snippet moves the arm only with the chair still, which an attended hardware run must
    check.

## API added

| Name | What |
| --- | --- |
| `placement.PlacementData` (`load_placement`, `.save`, `.add_runs`, `.outcome`) | The format above: grid, tasks, samples by source |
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

## Prior art, and why not the existing code

| Where | What it has | Here |
| --- | --- | --- |
| Example 10: `parking.floor_zone`, `FloorZone`, `MiniMap`, `Parking.apply`, its kitchen and driver | The box on the floor, the chair-up map, the words, "Parked", the drawn kitchen | **The floor box is example 10**, used as is. Only the box's size (`grown_box`) and the map's target (`MiniMap(box=)`) are new: the map drew the goal's footprint, and here it must draw the data's box. The kitchen and driver are imported from example 10's preview; a microwave is added |
| `parking.Spot` + `Tolerance` (example 10), as `line_up.py` uses them | One goal pose and a box tolerance round it, hand-set | ParkModel's words, settling, hysteresis and Parking are reused as they are. A Spot can't express this data: the fridge's zone is 26 cm × 65 cm × 38° and not a box, and its sideways slack at the robust cell is asymmetric (−17.7 / +12.0 cm). The microwave's is 1 cm along. Any single Tolerance either refuses most of the fridge's working placements or accepts failing ones. So the region replaces the spot's goal and tolerance per update, through one optional argument |
| Swapnil's `line_up.py` (PR #173) | The look on the robot: ghost, "From above", gauges, hint words | Its look is ported (Outline is his; the card and gauges extend his) and is the floor box's last step. Its code lives in a capability and is tied to one reference placement, so it isn't importable here |
| `place.Camera`, `place.look_at` (example 09) | Pinhole projection from a frame S | Used as they are (S = arm_mount) |
| Caelin's `combine.py` | Shared cells from the jsonl, per `--require` | Its rules (variants, `ok_no_wall`, unknown cells) are reproduced in the converter, checked against REPORT.md's counts. It has no erosion, target or slack |
| `guides.StatusPill`, `PressBand`, `OwnerChip`, `render` | The pill, the press prompt, the chip, hint arrows, text | Reused |

## Files

- `preview.py` writes into `out/` and prints the panel's sentences, the zone numbers and the
  box sizes:

  | File | What | Size |
  | --- | --- | --- |
  | `floorbox_fridge.gif` | The floor box, the whole approach, half size, 4 fps | 287 kB |
  | `floorbox_microwave.gif` | No zone, the snug box, the hand-off, the wrist ghost | 272 kB |
  | `states_floorbox.png` | Nine states | 248 kB |
  | `floorbox.png` | 720 × 720 | 83 kB |
  | `wrist_fridge.gif`, `wrist_microwave.gif` | Zone (left) and gauges (right) on the wrist camera | 196 kB, 165 kB |
  | `states_zone.png`, `states_gauges.png` | Six states each | 206 kB, 214 kB |
  | `zone.png`, `gauges.png` | 720 × 720 | 108 kB, 106 kB |

- `abra_frames.py OUT [--design floorbox zone gauges] [--appliance fridge microwave]`: writes
  `OUT/<design>_<appliance>/NNNN.png` (720 × 720) and `NNNN.panel.json` (`{"message",
  "buttons"}`), meant for about 4 fps, for the RammpUI touchscreen test.
- `kitchen.py`: the floor box's scene and runs. It uses example 10's kitchen plus a microwave,
  gen_1_5's scene camera, example 10's driver, and the hand-off to `sim.py`.
- `sim.py`: the wrist camera's stand-in scenes, cameras and driver.
- `engine_snippet.py`: a reference `execute()`. It covers the empty-zone question, the floor box
  on the scene camera, the hand-off for tight tasks, and the wrist ghost on the measured handle.
  Not imported by the tests.
- `line_up_patch.md`: the patch for Swapnil's guide.
- `data/`: the converted grids.
- Tests: `tests/test_placement.py`.

```bash
uv run --python 3.10 --with-editable . python examples/13_placement_zone/preview.py
uv run --python 3.10 --with-editable . python examples/13_placement_zone/abra_frames.py /tmp/abra
```
