# ramms-demo-ui-tools

Example UIs for capability engines on the RAMMS touchscreen (RammpUI), taken from what worked in
`fridge_peering_mode`'s shelf view (`rammp-kitchen-capability-engines`, PR #153).

## The idea: the overlay feed is a canvas

An engine can show its own camera in RammpUI's camera panel: `ctx.publish_overlay_image()` sends a
`sensor_msgs/Image` to the UI bridge's overlay topic (`/engine_overlay/image_raw`, gated by the
run's token) and `ctx.set_overlay_visible()` opens the panel. Nothing says that image has to be the
raw camera. Shelf view renders its own frame at 24 Hz: the wrist image plus boxes, labels, a title
band, joystick hints, a scanning animation and an exit countdown. The panel beside it
(`capability_ui.RunUI`) carries the buttons. Taps on the feed come back to the engine with the
pixel tapped.

## Examples (planned)

| #   | Example                | Shows                                                                                                    |
| --- | ---------------------- | -------------------------------------------------------------------------------------------------------- |
| 0   | The feed as a canvas   | A square RammpUI-styled frame (title band, image area, info band), drawn on its own thread, previewed offline |
| 1   | Tap to pick a mask     | One SAM 3 detect; a tap on the feed picks the mask under it; Confirm                                     |
| 2   | Tap two corners        | Two taps make a box; the best SAM 3 mask in it, or a depth cut                                           |
| 3   | Loading bars           | The panel's native bar (`panel_json.progress`), in-feed determinate and indeterminate bars, the heartbeat |
| 4   | Bounding boxes         | Label pills, selected vs dimmed, 3D boxes reprojected every frame so they stay on objects as the camera moves |
| 5   | Control guides         | What the joystick does now and what the engine waits for: who has the stick, hints, hold to exit, let go to drive |

Each example: a pure module (numpy, cv2, PIL; no ROS), a preview that renders it to PNG/GIF
offline, and a note on wiring it into an engine through `capability_ui.RunUI`.
