# 01: Tap to pick a mask

![Tap to pick: the detect's scan, a tap on the can, a miss, a tap beside the bowl, a container](out/tap_pick.gif)

## What the user sees

1. The camera panel opens on the wrist camera with the golden scan line and "Hold still" while
   SAM 3 runs one Detect (about a second). The side panel says "Finding objects" with Stop.
1. The picture freezes on the frame SAM 3 looked at. Every object it found has a thin blue
   outline. The info band says "Tap an object".
1. The user taps an object. A white ripple with a dot shows where the finger landed, at once.
   The object's mask fills yellow, with a yellow outline and its label: the one yellow thing. The info band and the side panel say
   "can: Confirm, or tap another", and Confirm appears.
1. A tap on nothing gives a ripple with no dot and "Nothing there: tap an object"; the pick
   stays. A
   tap just beside an object (within about a fingertip, 32 px of the 720 px frame) still picks
   it. A tap on a band or the letterbox gives a ripple there and "Tap on the picture".
1. Confirm returns the object. Clear drops the pick. Stop cancels the run.

![The bowl, picked by a tap just beside it](out/tap_pick.png)

## Event flow

```text
execute()
  feed.start()                       the live wrist camera, drawn in a worker process at 24 Hz
  ui.motion("Finding objects", ...)  Stop works while SAM 3 runs
    detect_on_frame(client, pub, still, prompts)
                                     publishes `still` on ~/tap_image (Detect's image_topic)
                                     until SAM 3 answers -> ObjectDetections
  feed.set_source(still)             freeze: the masks are this frame's
  masks_from_labels(plane_array(dets.label_image), dets.objects, shape)
  picker = MaskPicker(masks)         the overlay function now draws picker.layers(now)
  ui.send(message, [Clear, Stop])
  loop every 50 ms:
    ctx.checkpoint()
    event = ctx.poll_ui_event()
    button  -> Confirm: return the pick | Clear: picker.clear() | Stop: cancel
    tap     -> p = feed.to_source(*tap_of(event))
               p is None -> picker.off_image(frame_point(...))       (band / letterbox)
               else      -> picker.tap(p, now, source_radius(feed.layout))
    ui.send(...) only if the message or the buttons changed
```

## From a tap to the mask under it

RammpUI sends `{"type": "image_tapped", "stream_id": "engine/overlay", "tap_point": [x, y],
"image_size": [w, h]}`. The point is in pixels of the frame we streamed: our title band, info band
and letterbox included, at whatever size RammpUI reports. `ros.tap_of(event)` reads it and
`feed.to_source(tap_point, image_size)` maps it through the layout of the last frame published
(the crop, the scale, the letterbox offset) to camera pixels, or `None` off the picture.

`pick_mask(masks, p, radius)` then takes, in order:

- the **smallest** mask containing `p` (masks from other sources can overlap: a can in front of a
  shelf region; SAM 3's label image cannot, one id per pixel, the higher score wins);
- else the mask with a pixel **nearest** `p`, within `radius` source px. `source_radius(layout,
  32)` turns 32 px of the 720 px frame into source px, so a tap is as forgiving on screen at any
  zoom;
- else nothing.

## Pitfalls

- **Freeze the picture on the detected frame.** Detect works on "the next frame" of its
  `image_topic`; masks of a frame that is not on screen land beside what they cover once anything
  moves. `detect_on_frame` publishes the frame we hold as Detect's `image_topic` (as
  fridge_peering_mode's scanner does), and the feed shows that frame until the pick is confirmed.
- **Hold the crop still while waiting for taps.** `feed.to_source` maps through the last frame
  sent. A pan that moves between the user's touch and the event's arrival maps the tap to the
  wrong place.
- **Poll often.** `ctx.poll_ui_event()` keeps only the latest event: at 10 Hz or slower a tap
  followed quickly by a button is lost. This loop polls at 20 Hz.
- **Taps need an open panel.** They only arrive while a RequestUserInput goal is open, after
  `ui.send(...)`. A button press ends the goal, so the loop sends the panel again after every
  button, and when `panel_open(ctx)` says the bridge dropped it.
- **`RunUI.ask()` ignores image taps.** It returns on buttons only, so this example has its own
  loop. It handles Stop itself (`cancel_own_run`, then `ctx.checkpoint()`).
- **Don't re-send an unchanged panel.** Re-sending an open panel redraws it and it flashes;
  `panel()` sends only when the message or the buttons change.
- **What counts as a tap**: RammpUI sends a press that moved less than 20 units and lifted within
  0.6 s. A drag or a long press sends nothing. That is why example 02 uses two taps, not a drag.
- **The ripple runs on the feed's clock** (`time.monotonic`, Feed's default). Tap times passed to
  `picker.tap(..., now)` must use the same clock.
- **Layers carry polygons, not masks.** The Overlay is pickled to the worker every frame;
  `MaskPicker` turns each mask into a `Shape` once (its contours: a few hundred bytes to a few
  kB), instead of sending a 300 kB mask 24 times a second.
- **Offered objects are another route.** A panel's `objects` with `"source": "overlay"` (boxes in
  our frame's pixels) make RammpUI send `object_tapped` with the box's `instance_id` instead. Boxes
  overlap where masks don't, and they move with the crop, so this example offers none and reads
  plain image taps.

## Wiring it into an engine

`engine_snippet.py` is the whole `execute()`: the feed, the subscription, the SAM 3 client and
the still publisher (in `__init__`), the detect under `RunUI.motion`, the tap loop and the
cleanup in a `finally`. The result is `{"instance_id", "perception_class", "score", "box",
"mask_px"}`; an engine that acts on the pick keeps `picker.choice.mask` (camera pixels of the
frozen frame) and the frame's stamp.

## Files

- `preview.py`: renders `out/tap_pick.gif` (8.4 s, 10 fps, half size) and `out/tap_pick.png`
  (720 x 720) through the same `Feed` an engine uses, on `preview.stand_in` with synthetic masks;
  simulated taps go through an event dict, `tap_of` and `feed.to_source`, and a `Finger` layer
  shows them. `--process` draws in a worker process.
- `engine_snippet.py`: the reference wiring. It needs the RAMMP stack and is not run by the tests.

```bash
uv run --python 3.10 --with-editable . python examples/01_tap_pick_mask/preview.py --process
```

The module is `ramms_ui_tools.taps`: `Mask`, `masks_from_labels`, `plane_array`,
`detect_on_frame`, `pick_mask`, `source_radius`, `frame_point`, `MaskPicker`, `MaskLayer`,
`TapRipple`, `Finger`.
