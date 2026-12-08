# 00: The feed as a canvas

![The canvas: a scan, a pan following the selection, a hold-to-exit countdown](out/canvas.gif)

## The idea

RammpUI has a camera panel that shows whatever image an engine streams to the UI bridge. That
image does not have to be the raw camera. An engine can draw its own frame: a title band, the
camera image, boxes with labels, hints, a scanning animation, a progress fill. The panel then
works like a small screen the engine draws on, 24 times a second.

![One frame at full size](out/canvas.png)

This example draws that frame offline on a stand-in camera image: a scan, then boxes with a
digital pan that follows the selection, then a hold-to-exit countdown. The small "wrist camera"
pill in the title band is a layer (`CameraTag` in `preview.py`), the hook every other example
builds on.

## How a frame flows

```text
camera topic ──► feed.set_source(msg)        (ROS callback: stores a reference, never blocks)
engine loop  ──► feed.set_overlay(Overlay)   (or a function now -> Overlay, for animation)

feed thread, every 1/24 s:
    decode (Image -> numpy) -> overlay -> draw (render, in a worker process)
        -> encode (numpy -> Image, ros.image_data) -> ctx.publish_overlay_image(msg)
```

- **Show and hide**: `ctx.publish_overlay_image()` only sends frames. The panel opens with
  `ctx.set_overlay_visible(True)` and closes with `False`. `RunUI.overlay_shown()` does both and
  closes the panel on every exit path. Keep publishing while the panel is hidden, so the feed is
  already live when it opens. The orchestrator also hides it when `execute()` returns.
- **Buttons go in the side panel**, not in the frame: `capability_ui.RunUI.send(message,
  buttons, progress=...)`. Stop is always there. A button press ends the panel's
  RequestUserInput goal; send the panel again to reopen it.
- **The 24 Hz thread**: `Feed` draws only when the source or the overlay changed, or the overlay
  is a function (animated). It drops ticks that fall behind and logs median/max time per stage
  every 10 s.
- **Draw in a worker process** (`make_renderer(process=True)`). A 3 ms frame took 650 to 790 ms
  on the Jetson when one other Python thread was busy: each cv2 or PIL call releases the GIL and
  waits up to 5 ms to get it back. In a worker process it takes about 20 ms under the same load.
  See [docs/performance.md](../../docs/performance.md). For that to work, an `Overlay` and its
  layers must pickle: module-level dataclasses, no lambdas.
- **Taps are in our frame's pixels.** A tap on the feed comes back from `ctx.poll_ui_event()` as
  `{"type": "image_tapped", "tap_point": [x, y], "image_size": [w, h], "stream_id":
  "engine/overlay"}`, measured on the frame we streamed: bands and letterbox included, possibly at
  another scale. `feed.to_source(tap_point, image_size)` (or `layout.to_source`) maps it back to
  camera pixels, or `None` on a band or the letterbox. Taps only arrive while a panel goal is open
  (after `RunUI.send`), and `poll_ui_event()` keeps only the latest event, so poll it often.
  Image taps need capability_engine from `dev`.

## Files

- `preview.py`: renders `out/canvas.gif` (6 s, 12 fps, half size) and `out/canvas.png` (720 x 720)
  through the same `Feed` an engine uses, with a fake clock. `--process` draws in a worker
  process (same pixels). `--screenshot rammpui.png` also pastes the frame into a RammpUI
  screenshot.
- `engine_snippet.py`: a reference sketch of the wiring in a `CapabilityEngine.execute()` with
  `RunUI`, `Heartbeat`, the feed, a worker renderer and a tap loop. It needs the RAMMP stack and
  is not run by the tests.

```bash
uv run --python 3.10 --with-editable . python examples/00_canvas/preview.py --process
```
