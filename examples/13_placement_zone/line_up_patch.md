# Suggested patch: the microwave line-up on the region

For `capabilities/microwave/microwave/line_up.py` on `feature/microwave-line-up-guide`
(rammp-org/rammp-kitchen-capability-engines PR #173, commit 3a30373). Not applied to that
branch: it is the author's to take or leave. It needs `ramms_ui_tools` at a commit with
`placement.py`, `lineup.py` and `ParkModel(region=...)` (this branch).

What changes for the person in the chair: the yellow ghost and the "From above" card show the
nearest placement where the data says the tasks work, not the one reference placement; the band
asks only for the moves that matter there; "Lined up" means inside the region (robust to the
margin), not within a hand-set tolerance of the reference.

## Before you switch: the sim and the robot disagree here

At the line-up's own reference placement (start_placement.json: handle (0.683, -0.178) in
arm_mount, yaw -2.2°, where the open and the close worked on gen_1_5 on 12-08):

| task | the kitchen placement grids (sim, cell 0.70, -0.20, 0°) | the robot |
| --- | --- | --- |
| open | plans | worked |
| close | fails (plans nowhere at mount 0.502) | worked |
| take-out, place, button | fail | not run |

The sim's zone for open + take-out + place + button is at x 0.79 to 0.80: **11 cm further back**
than the reference. So:

- For the open and close alone, keep the reference until there are robot runs: one run snapped
  to the sim's 5 cm cell gives a one-cell zone (0.69 to 0.70, -0.21 to -0.20, eroded by the
  1.5 cm margin) that doesn't contain the run's own placement (x 0.683). Log every run
  (`placement.record` already does) and add them (`PlacementData.add_runs(..., ROBOT, ...)`).
- For a run that also takes out and places, the region is what the data has; check it on the arm
  before trusting it.

## The footprint: where the chair turns

`line_up.py` uses `FOOTPRINT = Footprint()`, parking's stand-in, which puts base_link 0.49 m
behind the drive axle as on flatbot. With `T_BASE_ARM_GEN15` (arm_mount 0.0775 m ahead of
base_link) that footprint's front is 1.10 m ahead of base_link, past the handle (0.76 m) at the
reference placement, and ParkModel measures the offsets and turns at a point 0.5 m ahead of
where the chair turns. rammp-deployments `gen_1_5/transforms/world.yaml` (2026-12-08 fit): "on
gen_1_5 base_link is likely at the drive axle". `placement.GEN15_FOOTPRINT` is the same
stand-in outline moved 0.49 m back; the patch uses it. Measure the real chair.

## Where this fits: after the floor box

Example 13's main design brings the chair to the microwave on the scene camera (a box on the
floor sized from the data) and hands off to this guide at the view pose once within 0.30 m,
because the microwave's zone is too snug (1 to 2 cm along) to finish from the scene camera. This
patch is that last step: the wrist camera's ghost on the region. See the example's README.

## The patch

### node.py: two params

```python
    # the region (ramms_ui_tools.placement): a data file and the tasks this run will do; "" keeps
    # the reference placement and line_up_*_m tolerances
    "line_up_data": "",  # e.g. share/microwave/config/placement_microwave.json
    "line_up_tasks": ["mw_open", "mw_grab", "mw_place", "mw_button"],
```

and pass them to `line_up.run(..., data=cfg["line_up_data"], tasks=cfg["line_up_tasks"])`.
Copy `examples/13_placement_zone/data/microwave.json` into the package's config.

### line_up.py

```diff
@@ imports
+from ramms_ui_tools.lineup import SlackGauges, gauges as zone_gauges
+from ramms_ui_tools.placement import GEN15_FOOTPRINT, ChairMount, PlacementData, PlacementRegion
+from ramms_ui_tools.placement import RegionSpot, placement_from_front
@@
-FOOTPRINT = Footprint()
+FOOTPRINT = GEN15_FOOTPRINT  # round gen_1_5's drive axle (base_link), not 0.5 m ahead of it
@@ class Guide
-    def __init__(self, ref, T_base_arm, T_arm_cam, K, src_size, tolerance, odom, clock=time.monotonic):
+    def __init__(self, ref, T_base_arm, T_arm_cam, K, src_size, tolerance, odom, clock=time.monotonic,
+                 data=None, tasks=None):
         ...
         self.target_top = ...
+        self.zone = None
+        if data is not None:
+            # the chair as TF has it, and the data's reference (the handle's bar front, x into the door)
+            # in the reference face's frame: the anchor that ties the region to this Face
+            T = self.T_base_arm
+            chair = ChairMount(Pose2D(T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0])), FOOTPRINT)
+            region = PlacementRegion(data, tasks, chair=chair)
+            if region.empty:  # say which task, offer the rest (run() asks; here: the rest)
+                region = region.partial()
+            fb = ref.moved(self.T_base_arm)
+            n = fb.normal
+            handle = Pose2D(fb.handle[0], fb.handle[1], math.atan2(-n[1], -n[0]))
+            self.zone = RegionSpot(region, anchor=self.ref_face.frame.to(handle))
+            self.q_ref = placement_from_front(ref.handle, ref.normal)
@@ def _ensure_model(self):
-            spot = spot_for(face_W, goal, self.tolerance)
+            spot = None if self.zone is not None else spot_for(face_W, goal, self.tolerance)
             self.model, self.model_face = (
                 ParkModel(
                     spot,
                     face_W,
                     FOOTPRINT,
+                    region=self.zone,  # the same RegionSpot across re-takes: its hysteresis holds
@@ def view(self):
+        target_px, target_top = self.target_px, self.target_top
+        fix = getattr(parking, "zone", None)
+        if fix is not None:  # the ghost at the region's target, not the reference
+            def P(q):
+                return _T(q[0], q[1], 0.0, math.radians(q[2]))
+            tgt = self.ref.moved(P(fix.target) @ np.linalg.inv(P(self.q_ref)))
+            T_cam_arm = np.linalg.inv(self.T_arm_cam)
+            uvs = [project(T_cam_arm, self.K, L) for L in tgt.lines(self.width)]
+            target_px = tuple(tuple(map(tuple, uv)) for uv in uvs if uv is not None)
+            tb = tgt.moved(self.T_base_arm)
+            a, b = tb.door_span(self.width)
+            target_top = tuple(tuple((np.asarray(tb.handle) + tb.tangent() * s)[:2]) for s in (a, b))
-        return View(parking, self.target_px, live_px, self.target_top, live_top, self.crop, self.tolerance)
+        return View(parking, target_px, live_px, target_top, live_top, self.crop, self.tolerance)
@@ def overlay(view, guide="ghost_top", panel_side="right"):
-    if guide == "gauges" and p.offset is not None:
+    if guide == "gauges" and getattr(p, "zone", None) is not None:  # the data's slack per axis
+        layers.append(SlackGauges(zone_gauges(p.zone, p.steps)))
+    elif guide == "gauges" and p.offset is not None:
         ...
```

`SlackGauges` is `ramms_ui_tools.lineup.SlackGauges` (the same card as `Gauges`, its green band
the data's slack). For the "From above" card with the zone shaded, either build
`lineup.ZoneTopView` from `parking.zone.zone_xy` (arm_mount polygons: add `T_base_arm`'s
translation for base_link), or use `lineup.LineUp(MICROWAVE, Camera(...)).view(parking)` and
`lineup.lineup_overlay(view, "zone")` for the whole frame: they are this guide's layers, ported.

### The words

Nothing to change: `hint()` and `sentence()` read `parking.steps` and `parking.state`, which
now come from the region. `lineup.hint` is the same function, plus "a little forward" under
3.5 cm (the region's zones can be 2 cm deep, and "5 cm forward" overshoots them).

## What it was checked against

The geometry (`spot_for`, the anchor, the ghost moved to the target) is the same as
`ParkModel(region=...)` in `tests/test_placement.py` and example 13's preview, with the PR's
camera and intrinsics. The patch itself is not run: it needs the PR's branch and its detector.
