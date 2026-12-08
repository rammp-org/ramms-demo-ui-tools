# 02: Tap two corners

![Two corners round the can give SAM 3's mask; two round the apple give a depth cut](out/two_corners.gif)

## What the user sees

1. As in 01: the scan line and "Hold still" while SAM 3 runs one Detect, then the picture freezes
   on that frame. Nothing is outlined: the user draws the box. The info band says "Tap one corner
   round the object".
1. The first tap puts down a corner marker (a white ring with a cross) and the hint "Tap the
   opposite corner". RammpUI sends nothing while a finger drags, so there is no rubber band.
1. The second tap closes the box: the rest of the picture dims, the box gets a white outline
   with corner brackets, and what it found is filled yellow with its label, at once. The box is
   the user's tool and stays white; only what it found, the selection, is yellow.
   - SAM 3's best mask in the box ("can"), or
   - when no SAM 3 mask fits, a depth cut of whatever is at the box's centre ("depth cut"): the
     apple here, which SAM 3 was not asked for.
1. The side panel says "can: Confirm, or tap to start again" with Confirm. A third tap starts a
   new box from that point. Clear removes the box. "Nothing found in the box" when neither works.

![The apple's depth cut](out/two_corners.png)

## Event flow

```text
execute()
  feed.start()
  still, depth = the newest colour frame and the depth frame nearest it (within 0.1 s)
  ui.motion("Finding objects", detect_on_frame(...))
  feed.set_source(still)               freeze
  picker = BoxPicker(masks, plane_array(depth), shape=(h, w), band_m=0.04)
  loop every 50 ms:
    event = ctx.poll_ui_event()
    button -> Confirm: return | Clear: picker.clear() | Stop: cancel
    tap    -> p = feed.to_source(*tap_of(event)); off the picture: ignored
              picker.tap(p, now) -> "first" | "box" (resolved in the same call, a few ms)
    ui.send(...) only on a change
```

## From a box to a mask

`TwoCorners` holds the state: empty, first corner, box. A second tap within 8 source px of the
first in x or y moves the first corner (a re-tap, or a box too thin to mean anything). Any tap
after a box starts a new one.

`best_in_box(masks, box)` scores every SAM 3 mask against the drawn box:

- `inside`: the share of the mask's pixels inside the box. A mask the box cuts through (the shelf,
  the fridge door) scores low;
- `iou`: the IoU of the mask's extent with the box. A small mask in a big box scores low;
- `score = inside x iou`. The best mask with `score >= 0.3` and `inside >= 0.6` wins. A box tapped
  10 px loose on each side of a 60 x 90 px object still scores about 0.6.

`depth_cut(depth, box, band_m=0.04)` is the fallback, for something SAM 3 was not prompted for or
missed:

1. the median depth of the box's middle 35 % (width and height), valid pixels only (0 and NaN are
   invalid);
1. the pixels in the box within 4 cm of it;
1. the connected part of those that covers the middle most (so a second object at the same depth
   elsewhere in the box, or the shelf edge, stays out);
1. small holes closed (glossy or dark spots without depth).

It assumes the box's centre is on the object, which is how people draw a box round something.

## The tap-to-camera mapping

The same as 01 (`feed.to_source(*tap_of(event))`): RammpUI's `tap_point` is in pixels of our
frame at its `image_size`, and the mapping undoes the letterbox, the scale and the crop. The
preview uses a fixed 1.5x crop to show the taps going through a cropped layout. The box is in
camera pixels, so it stays on the object if the crop changes after it is drawn.

## Pitfalls

- **Depth must be aligned to colour**: `/wrist_camera/aligned_depth_to_color/image_raw`, the same
  pixels as the colour image (resampled when only the size differs). Raw depth from the depth
  sensor's own optical frame is offset by centimetres and the cut lands beside the object.
- **Take the depth frame of the same instant** as the colour frame you freeze (nearest stamp,
  within 0.1 s), and keep both while the user taps. Without one, `BoxPicker` uses SAM 3's masks
  only.
- **A corner on a band or the letterbox is ignored**, not clamped: a box the user did not mean is
  worse than a tap that does nothing.
- Everything from example 01 applies: freeze on the detected frame, hold the crop still, poll at
  20 Hz, re-send the panel after every button and only on a change, image taps need
  capability_engine from `dev`.

## Wiring it into an engine

`engine_snippet.py`: the colour and depth subscriptions, the frame pair, the detect, the tap loop.
The result is `{"source": "sam3" | "depth", "instance_id", "perception_class", "box",
"drawn_box", "mask_px"}`; `picker.result.mask` is the mask in camera pixels of the frozen frame.

## Files

- `preview.py`: renders `out/two_corners.gif` (9 s, 10 fps, half size) and `out/two_corners.png`
  (720 x 720) on `preview.stand_in` with synthetic masks, a synthetic aligned depth image (mm,
  noise and 2 % dropouts) and an apple SAM 3 "was not asked for". `--process` draws in a worker.
- `engine_snippet.py`: the reference wiring. It needs the RAMMP stack and is not run by the tests.

```bash
uv run --python 3.10 --with-editable . python examples/02_tap_two_corners/preview.py --process
```

The module is `ramms_ui_tools.taps`: `TwoCorners`, `box_matches`, `best_in_box`, `depth_cut`,
`BoxPicker`, `CornerBox`, `MaskLayer`, `TapRipple`.
