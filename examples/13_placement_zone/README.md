# 13: Where to park, from the success data

![Left the "zone" design, right the "gauges" design: a simulated driver lines the chair up with the fridge, from "20 cm forward" to "Lined up" and "Press Open the door on the panel"](out/fridge.gif)

## Why

Every kitchen task works only from some chair placements, and teams are now measuring which.
Caelin's kitchen placement grids plan every fridge and microwave task in sim from a few thousand
placements each. Swapnil's microwave line-up guide (PR #173, `line_up.py`) already shows the
person in the chair where the door must be, and it is on the robot. It steers to **one**
reference placement within a hand-set tolerance.

Alex's rule: **account for the variability**. If a task doesn't care about an axis, don't make
the driver line it up to the degree. This example turns the success data into:

- a **zone**: where every task the engine will run works, with a margin for perception noise;
- a **target**: the nearest robust point of that zone;
- the **slack**: how far each axis can be off there.

The guide then asks only for the moves the data needs, in Swapnil's visual language. Two
designs of the display are offered for Alex to pick from.

![The zone design at six states: far, near, the angle ignored, inside but not centred (Lined up), the microwave's 1 cm zone, and no zone](out/states_zone.png)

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

The frame moves with any kitchen: the engine measures the front (SAM 3 and depth in
fridge_peering_mode; the handle in the microwave's `placement.py`), and `RegionSpot.placement`
turns base_link's pose into (x, y, yaw).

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
  the face at that) lies in feasible cells. This is erosion, checked exactly with a 3D summed-area
  table over the cells, for any point, not only cell centres. Being "in" then means a placement
  error the size of the perception's noise still lands in a cell that worked, not on the
  knife-edge between a pass and a fail. Outside the grid counts as infeasible.
- **The robust cell** (the default target, and the one shown before the first pose) is the cell
  with the most feasible cells around it (Chebyshev depth). Ties go to the smallest |yaw|, then
  the most feasible neighbours within ±2 steps, then nearness to the centre of the deepest
  cells. For the fridge this is REPORT.md's (0.84, −0.25, 0°).
- **The target** is the zone's point the chair reaches most cheaply from where it is now. The
  cost is 1 per cm forward or back, 2 per cm sideways (a chair can't strafe), and 1 per degree.
  These are L1 because the driver makes one move at a time. The search runs on a 1 cm / 1°
  lattice of the zone eroded a further half margin, so arriving is clearly inside. The target
  is kept unless another is clearly cheaper (15% and 0.5), so it doesn't jump with noise. Once
  inside, the target is where the chair is: **inside but not centred is "Lined up"**.
- **Slack:** at a placement, how far the chair can drive forward or back, step sideways and turn
  on the spot, one at a time, and stay in the zone. Turning is about the footprint's centre
  (0.5 m ahead of base_link), so a turn also moves the door in arm_mount: the turn slack is
  narrower than the data's yaw range. Slack sets the words' tolerance (the nearer side per axis,
  at least 1 cm / 1°): an axis with slack to spare gets no words. The gauges show it at the
  target's forward/back midpoint (`slack_around`), where a driver arriving at the zone's edge
  settles; at the edge itself the other axes' slack is a sliver.
- **Hysteresis:** in at the full margin, out only past half of it (the point must leave the zone
  eroded by 0.5× the margin), then ParkModel's own 0.6 s settle. A 1 cm wobble at the edge
  doesn't flicker "Lined up".
- **Empty:** if no cell passes every task, `explain()` names the task(s) that exclude it (the
  fewest tasks whose removal gives a zone, then the most cells) and that best partial set, and
  which tasks work nowhere at all. The microwave's five tasks give "No spot to close the door". The guide draws no
  target, says it in words, and offers "Line up for the rest" (open, take out, put in, press
  Start).

| Zone (margin 1.5 cm / 1.5°) | Fridge: open, close, look inside, grab | Microwave: open, take out, put in, press Start |
| --- | --- | --- |
| Feasible cells | 368 (3 cm × 3 cm × 6°) | 8 (5 cm × 5 cm × 6°) |
| Default target (robust cell) | (0.84, −0.25, 0°), depth 2 | (0.80, −0.25, 0°), depth 1 |
| Slack there: forward / back | −5.7 / +6.0 cm | −0.7 / +1.0 cm |
| sideways | −17.7 / +12.0 cm | −5.7 / +1.0 cm |
| turn on the spot | −8.2 / +7.5° | −5.0 / +1.5° |
| Zone's extent x / y / yaw | 0.66–0.92 m, −0.52–0.13 m, −19.5–18.5° | 0.79–0.80 m, −0.26–−0.20 m, −7.5–12.5° |
| Good zone / feasible volume | 43% | 24% |

All five microwave tasks give no zone: close plans nowhere, at mount 0.502 or 0.5724. For the
fridge, the driver needs about ±6 cm along, a 30 cm wide band sideways, and ±8° of turn. For
the microwave without close, 1–2 cm along matters, and "Lined up" is hard to reach.

## What the driver sees, phase by phase

Both designs use Swapnil's look from the robot:

- the ghost of the door's front: blue where it is, dashed yellow where it must be;
- the hint words in the band;
- a green "✓ Lined up" pill, then "Press [Open the door] on the panel".

The target is the one yellow thing. "Lined up" is a word and a tick; the green outline only
agrees with it.

![The gauges design at the same six states](out/states_gauges.png)

| Phase | A "zone" | B "gauges" | The panel (`RunUI`) | The engine |
| --- | --- | --- | --- | --- |
| **No zone** (the requested tasks don't share a cell) | No target. The band: "No spot to close the door". The live outline in blue only | Same | "The arm can't close the door anywhere in front of the microwave in the planning data. You can line up for the rest: …" with **Line up for the rest** and Stop | `region.empty`. Asks; on "for the rest" uses `explain().partial` |
| **Looking** (no front yet) | "Looking for the microwave" | Same | "Looking for the microwave. Keep the chair still for a moment." Open anyway, Stop | Waits for the measured front (median of a few) |
| **Far / near** | The yellow ghost at the target, with a soft yellow **slack band** under its bottom edge: how far forward or back it can be. The **"From above"** card shows the zone's cross-section at the target's heading (tinted), the target door line (dashed, with a dot at the handle) and the live one (blue). The band: one or two moves, "▲ 20 cm forward" | The ghost, plus three bars: **Distance, Side, Angle**. Each bar's green band is the slack, a marker shows the chair, and a word says how far: "20 cm far", "ok" | "Line the chair up with the fridge: drive forward, following the arrows under the camera. Or press Open anyway." Open anyway, Stop | `ParkModel.update` at the pose rate. `RegionSpot.fix` gives the target, slack and zone slice (about 2 ms) |
| **An axis that doesn't matter** (fridge at −10°) | No turn word: the band says only the distance | "Angle: ok", the marker inside a wide green band | Same | The slack's turn range covers −10°, so turning is not asked |
| **Nearly** | "Nearly lined up. Hold still." | Same | Same | Inside; settling (0.6 s) |
| **Lined up** (inside, even off-centre) | "✓ Lined up" pill, the ghost green on the live front; the card's zone and line green | "✓ Lined up", every bar "ok" | "Lined up with the fridge. Press Open the door." **Open the door**, Stop | The task starts from where the chair is. Leaves "Lined up" only past the hysteresis |

![The microwave run: first no zone for all five tasks (close is the problem), then the guide for the other four](out/microwave.gif)

The two designs differ in one way:

- **A** shows *where* the acceptable places are: the zone from above, and the band on the
  ghost.
- **B** shows *how precise* each axis must be: the bars.

A is closer to Swapnil's ghost_top. B extends his gauges, whose bands were a fixed tolerance.

Single frames at 720: `out/zone.png`, `out/gauges.png`.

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
on `feature/microwave-line-up-guide`. It isn't applied (his branch is his):

- two node parameters: the data file and the tasks;
- `RegionSpot` anchored at his handle;
- `ParkModel(..., region=spot)` in place of his `Spot`/`Tolerance`;
- the ghost drawn at `parking.zone.target`;
- his gauges fed from `parking.zone.band`.

Without a data file it behaves as now.

## Pitfalls

- **The front's reference point must be the data's.** Caelin's grids use the handle-bar front at
  mid-bar height. A Face centred on the door's middle needs `RegionSpot(anchor=Pose2D(0,
  offset, pi))`, or the zone is off by the handle's offset.
- **The mount height matters.** The microwave's grid at 0.5724 m differs from 0.502 m. Pick the
  file for the chair's mount.
- **The fridge zone has holes** at some yaws (cells that failed amid ones that worked). The "From
  above" card draws them as they are, stair-stepped.
- **A 1 cm deep zone** (the microwave without close) is honest but hard to reach and nearly
  invisible on a 0.5 m card. The gauges show it better.
- **Don't let the face jitter.** Take it as a median of a few measurements and rebuild the model
  only when it moves past the margin (the snippet does both), or the target moves under the
  driver.

## What isn't verified

- Nothing ran on the robot, in the twin, or on RammpUI. The camera images are drawn stand-ins:
  - the microwave uses Swapnil's wrist extrinsics and K;
  - the fridge view and the fridge front's shape (0.365 m door, bar at 0.368 m) are guesses.
- The data is sim planning only (above). The single robot comparison point disagrees with it.
- Whether the margin (1.5 cm / 1.5°) and hysteresis suit real perception noise, and whether
  seated drivers find A or B clearer.
- `engine_snippet.py` and the patch are not run: the TF frames, `subscribe_camera` topics and
  the measured-front source are as the existing engines use them.
- The microwave's "Lined up" in the GIF comes from a simulated driver that drives exactly; a
  1 cm zone with a real joystick is untested.

## API added

| Name | What |
| --- | --- |
| `placement.PlacementData` (`load_placement`, `.save`, `.add_runs`, `.outcome`) | The format above: grid, tasks, samples by source |
| `placement.convert_grid_results(results_dir, appliance, mount=0.502)` | Caelin's `results/<task>.jsonl` to `PlacementData`, with REPORT.md's variants. CLI: `python -m ramms_ui_tools.placement` |
| `placement.placement_from_front`, `robot_rows` | A measured handle and normal to (x, y, yaw); robot records to rows |
| `placement.PlacementRegion(data, tasks, margin=Margin())` | `feasible`, `good(q)`, `robust`, `nearest(q)`, `slack(q)`, `slack_around(q)`, `slice_xy(yaw)`, `extent()`, `explain()`, `partial()` |
| `placement.Margin`, `Slack`, `Explanation`, `ChairMount` (`GEN15`) | The margin per axis; slack per axis (`.tolerance()`); the empty case in words; arm_mount on base_link and the footprint |
| `placement.RegionSpot(region, anchor)` → `.fix(pose, face)` → `ZoneFix` | The region bound to a Face, with hysteresis and a sticky target |
| `parking.ParkModel(spot=None, face, ..., region=RegionSpot)` | ParkModel steering to the region's target, with its slack as the tolerance and inside as parked |
| `parking.Parking.zone` | The `ZoneFix` of that update (None without a region) |
| `lineup.LineUp(front, camera, chair)` → `.view(parking)`, `.empty_view(explanation, here)` | The ghost, band, card and gauges' geometry in source pixels |
| `lineup.lineup_overlay(view, design)` | The Overlay for "zone" or "gauges"; `lineup.sentence`, `hint`, `gauges` |
| `lineup.Outline`, `SlackBand`, `ZoneTopView`, `SlackGauges`, `FrontShape` (`MICROWAVE`, `FRIDGE`) | The layers, each a frozen dataclass |

The only change to an existing module is additive: `parking.py` gains `ParkModel(region=)` and
`Parking.zone`. With no region, behaviour is unchanged (its 58 tests pass).

## Prior art, and why not the existing code

| Where | What it has | Here |
| --- | --- | --- |
| `parking.Spot` + `Tolerance` (example 10), as `line_up.py` uses them | One goal pose and a box tolerance round it, hand-set | **Kept**: ParkModel's words, settling, hysteresis and Parking are reused as they are. A Spot can't express this data. The fridge's zone is 26 cm × 65 cm × 38° and not a box; at the robust cell the sideways slack is −17.7 / +12.0 cm, asymmetric. The microwave's is 1 cm along. Any single Tolerance either refuses most of the fridge's working placements or accepts failing ones. So the region replaces the spot's goal and tolerance per update, through one optional argument |
| Swapnil's `line_up.py` (PR #173) | The look on the robot: ghost, "From above", gauges, hint words | Its look is ported (Outline is his; the card and gauges extend his). Its code lives in a capability and is tied to one reference placement, so it isn't importable here |
| `place.Camera`, `place.look_at` (example 09) | Pinhole projection from a frame S | Used as they are (S = arm_mount) |
| Caelin's `combine.py` | Shared cells from the jsonl, per `--require` | Its rules (variants, `ok_no_wall`, unknown cells) are reproduced in the converter, checked against REPORT.md's counts. It has no erosion, target or slack |
| `guides.StatusPill`, `PressBand`, `render` | The pill, the press prompt, hint arrows, text | Reused |

## Files

- `preview.py`: runs the drawn scenes through `ParkModel(region=)`, `LineUp` and
  `lineup_overlay`. Output, into `out/`:

  | File | What | Size |
  | --- | --- | --- |
  | `fridge.gif` | Both designs side by side, half size, 4 fps | 197 kB |
  | `microwave.gif` | The same for the microwave | 175 kB |
  | `states_zone.png`, `states_gauges.png` | Six states each | 203 kB, 210 kB |
  | `zone.png`, `gauges.png` | 720 × 720 | 110 kB, 108 kB |

  It prints the panel's sentences and the zone numbers above.
- `abra_frames.py OUT [--design zone|gauges] [--appliance fridge|microwave]`: writes
  `OUT/<design>_<appliance>/NNNN.png` (720 × 720) and `NNNN.panel.json` (`{"message", "buttons"}`),
  meant for about 4 fps, for the RammpUI touchscreen test.
- `sim.py`: the stand-in scenes, cameras and simulated driver, shared by both.
- `engine_snippet.py`: a reference `execute()` (the empty-zone question, the measured front,
  ParkModel with a region, the overlay on the wrist feed). Not imported by the tests.
- `line_up_patch.md`: the patch for Swapnil's guide.
- `data/`: the converted grids.
- Tests: `tests/test_placement.py`.

```bash
uv run --python 3.10 --with-editable . python examples/13_placement_zone/preview.py
uv run --python 3.10 --with-editable . python examples/13_placement_zone/abra_frames.py /tmp/abra
```
