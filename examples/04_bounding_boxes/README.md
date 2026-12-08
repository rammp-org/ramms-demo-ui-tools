# 04: Bounding boxes

![Boxes reprojected on a moving camera: the selection moves, the others dim, an arrow points at the selected item while it is out of view](out/moving.gif)

Boxes with labels on the overlay feed: labels that never collide, a selected item that stands
out, and boxes that come from 3D so they stay on the objects while the arm moves the camera. The
generic code is `src/ramms_ui_tools/boxes.py`. This folder shows it on a synthetic scene and
sketches the engine wiring.

![One frame: the bowl selected, with its 3D box as a wireframe; the others dimmed](out/boxes.png)

## The look, for a user seated about 60 cm from the screen

The user sits in the wheelchair about 60 cm from the screen, often while the arm moves. They read
the feed in a glance between joystick moves, not by studying it. So:

- **Labels never overlap.** Before this example, `render()` drew each box and its label in turn,
  above the box or just inside its top, wherever earlier labels already were. In example 00 the
  "food container" pill ran into the selected "can". With 16 objects, 10 label pairs overlapped
  (left below).
  Now all labels are placed together (`place_labels`): the selected item's first, then the others
  top to bottom, left to right. Each takes the cheapest free spot among: above its box (left,
  right or centred), below it, just inside its top, beside it, and those spots nudged sideways or
  stacked next to labels already placed. A spot must lie inside the image area, so a label never
  hides under the title band, and must stay 4 px clear of every placed label. Covering another
  box costs extra, the selected box much more. When there is no free spot the label is tried 15%
  smaller, then left off; its box is still drawn. A label set away from its box gets a thin leader
  line in its colour, with a dark edge and a dot where it meets the box (on the middle half of
  the edge facing the label, so it never ends where two boxes meet). Leaders are drawn under
  every label. In the crowded scene no labels overlap and none are left off (right below).
- **The selected item** is RammpUI's accent yellow (the colour of the countdown fill) with dark
  text, a thicker line and a larger label (32 px vs 28 px at 720). The panel shows the 720 px
  frame 980 px tall (`preview.in_rammpui`), so labels are 38 to 44 screen px tall. Text is always
  on a solid pill, never on the camera image.
- **The others dim** while something is selected (`dim=True`): their outlines blend in at 45%,
  their labels at 80%. Labels faded further were hard to read in the previews, and the user still
  needs them to pick the next item.
- **Corner brackets** (`outline="corners"`, or `"auto"` above 6 boxes on screen) cover less of a
  busy scene than full rectangles.
- **Mask outline** (`Item.mask`, a camera-sized mask drawn through `Layout.resample`): the
  object's real shape, for the selected item. Give a mask to one item, not all: every Overlay is
  pickled to the worker process each frame. A 640 x 360 mask adds 230 kB per frame; 16 items
  without masks pickle to 1.8 kB.
- **Score** (`scores=True`) is off by default. A user choosing an item doesn't need the
  detector's confidence; the score helps when debugging.
- **Off-screen arrow**: when the selected item is cropped away or out of the camera's view, a
  yellow arrow at the edge of the image points toward it, with its label. An item entirely behind
  the camera projects to nothing and gets no arrow.

![The crowded scene: render's old placement (left), Boxes (right)](out/crowded.png)

Drawing the crowded frame (16 boxes) took 3.2 ms with placement against 1.7 ms one by one
(median, laptop, in-process). The 24 Hz budget is 42 ms.

[`out/before_after.gif`](out/before_after.gif) shows example 00's frame with the old placement and
the new. `render()`'s built-in `Overlay.boxes` now use the same placement (below).

## Boxes from 3D, reprojected every frame

In fridge_peering_mode's shelf view, a scan with one SAM 3 Detect took 4 to 5 s. A detector can't
keep up with a 24 Hz feed. Shelf view detects once, turns each mask and its depth into a 3D box in
a fixed frame S, and on every live frame projects the boxes with the camera's pose **at that
frame's stamp** (TF) and its intrinsics K. The boxes stay on the objects while the arm moves, with
no detection per frame.

![The same sweep three ways: one detection held as 2D boxes, reprojected with the latest pose, reprojected with the pose at the frame's stamp](out/latency.gif)

- **Detected once** (left): 2D boxes from the first frame, held. As soon as the camera moves they
  are wrong (in this sweep, a box centre ends up 325 px from its object on the 640 x 360 image).
- **Latest pose** (middle): reprojected every frame, but with TF's newest pose. The frame being
  drawn is already old (the twin's wrist frames were 158 ms old at draw, median, and 298 ms at
  most), so the boxes run ahead of the image by the camera's motion over that time: up to 82 px in
  this sweep, with frames 150 ms old.
- **Pose at stamp** (right): `T_cam_S` looked up at the frame's own `header.stamp`. The boxes
  match the image exactly.

What that takes:

- `project_box3d(center, size, R, T_cam_S, K)` gives the bounding rectangle of the projected box.
  Shelf view's `project_box` returned None when any corner was behind the camera. Here each edge is
  cut where it crosses a near plane (2 cm), so a box the camera is partly inside still covers the
  correct side of the image, past its edge. Only a box wholly behind the camera returns None.
  `cuboid_edges` gives the 12 edges for a wireframe (`Item.wire`).
- `FramePicker` keeps the newest few frames and draws the newest one TF has a pose for. TF lags
  the camera, so the very newest frame often has no pose yet. If no frame has a pose, or the
  frame is too old, it draws the photo the objects were detected in, with that photo's own pose.
- **How old is too old** (`LiveOrStill`): shelf view first allowed 0.3 s. The twin's wrist stream
  had 400 to 500 ms gaps, so the feed fell back to the photo 5 times in one run, and each time the
  view jumped by the arm's turn. A live frame drawn with its own pose is consistent with its boxes
  even when it is old, and the photo is the worse view. So the limit is now 1.0 s, and after a
  fallback the feed goes live again only after 2 fresh frames in a row.
- **Smoothing** (`BoxFollow`): reprojected boxes move exactly with the image, and any lag puts
  them beside the object while the camera moves. Use a time constant of about one frame (0.04 s)
  and a 1 to 2 px deadband against TF noise. Boxes from a detector run every frame are noisier:
  0.1 to 0.2 s.
- **Ages on the node's clock**: stamps are ROS time (sim time on a bag or the twin), so compare
  them with `node.get_clock().now()`, never `time.monotonic()`.

## When to detect again

The 3D boxes stay valid as long as the objects don't move relative to S. Run the detector again
when:

- something moved them: after a grasp, a push, or opening or closing a door;
- S moved relative to them: S is usually the arm's base, so the wheelchair driving invalidates
  every box;
- the view is very different from the photo they came from: boxes made from one view's depth
  measure only the fronts, and a new angle shows sides and occlusions they don't have;
- the user asks, or a box the photo shows whole leaves the live frame and the item matters.

Don't detect on every frame: it is slow, the boxes would jump with each detection's noise, and the
labels would move with them.

## Files

- `preview.py` renders `out/` with no robot. The scene: the stand-in image (`preview.stand_in`,
  its objects painted out) is a back wall 1 m from the camera's start pose, and the objects are
  shaded cuboids in front of it, seen by a camera that pans and approaches (`pose(t)`). Each frame
  is rendered from the camera's pose 150 ms ago, the boxes reprojected with that same pose. It
  prints the overlap counts and the latency errors quoted above. `--process` draws in a worker
  process.
- `engine_snippet.py` sketches the wiring in a `CapabilityEngine.execute()`: TF lookup at the
  frame's stamp, `FramePicker` in the Feed's `decode` hook, the boxes made in the overlay
  function for that frame, `Boxes`, and a Next button. It needs the RAMMP stack and the tests
  don't run it.

```bash
uv run --python 3.10 --with-editable . python examples/04_bounding_boxes/preview.py
```

## API (`ramms_ui_tools.boxes`)

| Name                                                      | What                                                                                                              |
| --------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------- |
| `Item`                                                    | One box: `xyxy` (source px), `label`, `selected`, `score`, `mask`, `wire`, `key`                                  |
| `Boxes`                                                   | A layer drawing Items: `outline` (`"rect"`, `"corners"`, `"auto"`), `dim`, `scores`, `offscreen`, `keep_out` (things labels keep clear of, such as a control guide's dial); z 20 |
| `draw_items(canvas, layout, items)`                       | The same, called directly; returns each label's rectangle (render's built-in boxes use it)                        |
| `place_labels(anchors, sizes, bounds)`                    | The placement alone: pure geometry, greedy, deterministic                                                         |
| `leader_line(pill, box, far)`                             | The leader from a label set away from its box to the middle half of the box's facing edge, or None when adjacent  |
| `overlaps(rects, gap)`                                    | The pairs of rectangles closer than `gap` (for tests and checks)                                                  |
| `Box3D`                                                   | An object's 3D box in S: `key`, `center`, `size`, `R`, `label`, `score`                                           |
| `project_box3d(center, size, R, T_cam_S, K)`              | Its bounding rectangle on the image; edges cut at the near plane; None only when wholly behind                    |
| `cuboid_edges(...)`, `box3d_corners(...)`, `CUBOID_EDGES` | Its 12 edges on the image (`Item.wire`), its 8 corners in S                                                       |
| `reproject(objects, T_cam_S, K)`                          | `{key: xyxy or None}` for one frame                                                                               |
| `scale_K(K, image_size, info_size)`                       | Intrinsics for an image resized from its camera_info                                                              |
| `BoxFollow(tau, deadband, jump)`                          | Per-key smoothing of 2D boxes                                                                                     |
| `LiveOrStill(max_age_s, resume_frames)`                   | Each frame: live, or fall back to the photo                                                                       |
| `FramePicker(pose_at)`                                    | `add(stamp, image)`, `set_still(image, T, stamp)`, `pick(now)` returns `Picked(image, T_cam_S, stamp, live, why)` |
