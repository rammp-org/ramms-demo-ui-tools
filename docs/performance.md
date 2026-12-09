# Performance: drawing the feed next to busy Python threads

The overlay frame is cheap to draw: 1 to 5 ms for a 720 x 720 frame on the Jetson. It becomes
expensive when another Python thread in the same process is busy, which in a capability engine it
usually is (the rclpy executor, the engine's own loop, planning, perception callbacks).

## Recommended setup (wrist-camera feed on the Jetson)

1. Run the feed in its own process: `feedproc.FeedProcess(RosTransport(camera_topic))`, made once
   in the engine's `__init__`, `begin(token)` / `end()` per run, `close()` at shutdown. The camera
   subscription, drawing and publishing all happen there; the engine only calls `set_overlay(...)`
   when the state changes (an `Overlay`, or a program such as `Scanning` for the moving scan line).
2. If you keep a `Feed` in the engine (`ros.overlay_feed`), leave `renderer=None`: it draws in a
   worker of its own. Never draw in the engine's process (`InProcessRenderer`) on the robot.
3. Add the malloc lines to the capability's Dockerfile (the render worker and the feed process also
   call `malloc.tune_malloc()` themselves; the ENV covers the whole process from its start):
   `ENV MALLOC_MMAP_THRESHOLD_=33554432 MALLOC_TRIM_THRESHOLD_=268435456 MALLOC_TOP_PAD_=67108864`
4. Keep script top-level work under `if __name__ == "__main__":`: the worker and the feed process
   are started with `spawn`.
5. Check the feed's own log line (`stages ms ...`, every 10 s): `total` should stay well under 41.7
   ms (24 Hz). `tools/bench_feed.py` (no ROS) and `tools/bench_feed_ros.py` (in a ROS container)
   reproduce the numbers below.

## Why

`render()` is a chain of short native calls: `cv2.resize`, `cv2.rectangle`, PIL text, numpy
blends. Each call releases the GIL and has to take it back when it returns. A busy Python thread
holds the GIL until the interpreter forces a switch, every `sys.getswitchinterval()` (5 ms by
default). So each native call can wait up to 5 ms to get the GIL back, and a frame of a hundred
calls takes hundreds of milliseconds.

## Measured

`tools/bench_gil.py` draws the same 720 x 720 frame (a 640 x 400 source, four boxes with labels,
title, three hints, a crop) 120 times per cell and reports median / p95 / max ms.

- **busy**: `none` = nothing else running; `duty` = a thread computing 3 ms then sleeping 7 ms (30%,
  like an executor handling callbacks); `full` = a thread always computing.
- **as-is**: `render()` in the calling thread, default switch interval (5 ms).
- **sw0.5**: the same with `sys.setswitchinterval(0.0005)`.
- **worker**: `ProcessRenderer`, the frame drawn in a worker process, source and output frames in
  shared memory, the `Overlay` pickled over a `Pipe`.
- **w+sw**: the worker, with `sys.setswitchinterval(0.0005)` in the calling process.
- **floor**: one native call alone (`cv2.resize` 640 x 360 to 720 x 564) at the default switch
  interval: the least any in-process frame can cost under that load.

### abra (Jetson Orin, aarch64, Python 3.10), 2026-12-08

Measured on the robot's computer with the benchmark's first version (`/tmp/ui-bench-gil.py`, the
same scene, drawn with fridge_peering_mode's `annotate.render`, which this package's `render()` is
ported from), `full` load:

| Variant                   | median / p95 / max ms |
| ------------------------- | --------------------- |
| as-is, idle (busy `none`) | 3.1 / 3.2 / 3.5       |
| as-is                     | 648 / 784 / 790       |
| sw0.5                     | 73 / 81 / 88          |
| worker                    | 20.5 / 20.6 / 20.7    |
| floor (one native call)   | ~5.6                  |

On the chair, the shelf-view engine logged the draw stage at 18 to 25 ms median with spikes to
370 ms, drawn in-process at 24 Hz (a 42 ms budget).

The `w+sw` column was not measured on abra.

### laptop (macOS arm64), 2026-12-08

Apple M4 Pro, Python 3.10.19, OpenCV 5.1.0, this repo's `tools/bench_gil.py`:

```text
busy                 as-is                sw0.5               worker                 w+sw                floor
none     0.9/   1.0/   1.1    0.9/   1.0/   1.0    1.0/   1.1/   1.4    1.0/   1.1/   1.2    0.2/   0.3/   0.3
duty     0.9/   3.9/   4.0    0.9/   3.9/   3.9    1.0/   3.8/   3.9    1.0/   2.3/   2.9    0.2/   0.3/   3.2
full   581.7/ 626.0/ 645.2   60.5/  64.9/  65.7   18.9/  26.2/  31.9    3.0/   3.7/   3.7    6.4/   6.4/  12.6
```

The laptop draws three times faster than abra when idle, yet under `full` load the numbers are
almost the same: the cost is waiting for the GIL, not drawing.

## Decision (12-08)

- **Draw in a worker process**: `ProcessRenderer` (`make_renderer(process=True)`). Under full load
  a frame costs about 20 ms instead of 600 or more, inside the 42 ms budget at 24 Hz. What is left
  is the calling side's few syscalls (send, wait, receive), each of which waits for the GIL once.
- **Optionally** also call `sys.setswitchinterval(0.0005)` in the engine: with the worker that was
  3 ms under full load on the laptop (not yet measured on abra). It makes every thread in the
  process switch more often, so measure the engine's other work before keeping it.
- **No Rust or C++ renderer**: any renderer called in-process still pays at least one GIL
  round-trip per native call (the `floor`, about 5.6 ms on abra), and the worker already gets a
  frame to 20 ms with plain Python.
- `ros.image_data()` builds `Image.data` as an `array.array('B')`: rclpy's `uint8[]` setter checks
  every byte in Python when given `bytes`, about 64 ms for a 720 x 720 frame on a laptop and 380
  ms on the Jetson (the 12-08 chair run's feed managed 2.5 fps); `array.array` takes 0.05 ms.

Re-run on any machine:

```bash
uv run --python 3.10 --with-editable . python tools/bench_gil.py
```

The worker alone turned out not to be enough on abra (below): the feed's own thread, the camera
callback and the message building stay in the engine's process and wait for the GIL too. The
feed process (12-09) moves all of them out.

## Allocation: glibc gives a frame's memory back every frame

A frame's temporaries are big (a 720 x 450 float32 plane is 1.3 MB). glibc serves anything over its
mmap threshold (128 kB to start) with a fresh `mmap` and unmaps it on `free`, and trims the heap's
top whenever more than twice that is free. In a process that only draws (the render worker), every
frame faults those pages back in: on abra the scan sparkles frame took 13 ms with about 2100 page
faults in a fresh worker, 8.5 ms with none once malloc was told to keep its memory. A process with
a long allocation history (a big earlier free raises glibc's threshold) does not show it, which is
why an in-process benchmark missed it.

The fix, `malloc.tune_malloc()`: `mallopt` with an mmap threshold of 32 MB (glibc's ceiling), a
trim threshold of 256 MB and a top pad of 64 MB, so freed memory stays in the heap. The render
worker and the feed process call it at start; `RAMMS_UI_TUNE_MALLOC=0` turns it off. It does
nothing off Linux glibc. For a whole container, the same through the environment:

```dockerfile
ENV MALLOC_MMAP_THRESHOLD_=33554432 MALLOC_TRIM_THRESHOLD_=268435456 MALLOC_TOP_PAD_=67108864
```

The cost is memory kept: the worker's resident set stays at its largest frame's (tens of MB),
instead of shrinking between frames.

## Every example's frame on abra, before and after (12-09)

`tools/bench_examples.py`: each example's preview is run once with the renderer recording what it
draws, then 24 of those frames are drawn again at 720 x 720 in a fresh process, idle, in that
process and in a fresh worker (`ProcessRenderer`). Median / p95 ms over all frames drawn, abra
(Jetson Orin, Python 3.10.12, numpy 1.26.4, OpenCV 4.11.0), host load average 5 to 9 from other
users. "Before" is origin/main's drawing without malloc tuning (`--no-tune`); "after" is this
branch: malloc tuned, sparkles rewritten.

| Example               | in-process before | in-process after | worker before | worker after |
| --------------------- | ----------------- | ---------------- | ------------- | ------------ |
| base (bench_gil's)    | 4.41 / 4.47       | 4.43 / 4.55      | 5.09 / 5.60   | 5.14 / 5.24  |
| 00 canvas             | 4.32 / 5.45       | 4.34 / 4.48      | 4.33 / 4.40   | 5.05 / 5.52  |
| 01 tap pick mask      | 11.23 / 16.48     | 9.22 / 10.07     | 12.32 / 19.34 | 10.22 / 11.11 |
| 02 tap two corners    | 7.76 / 8.17       | 7.68 / 7.99      | 8.56 / 9.07   | 8.59 / 8.97  |
| 03 loading bars       | 2.37 / 9.77       | 2.39 / 8.27      | 3.06 / 10.62  | 3.09 / 9.77  |
| 04 bounding boxes     | 4.72 / 11.19      | 4.73 / 10.49     | 5.36 / 11.36  | 5.44 / 11.26 |
| 05 control guides     | 6.51 / 10.00      | 6.36 / 8.98      | 7.30 / 10.78  | 7.14 / 9.89  |
| 06 microwave peer     | 12.93 / 29.06     | 12.85 / 21.07    | 14.44 / 30.31 | 13.83 / 22.71 |
| 07 feeding            | 5.72 / 15.83      | 3.29 / 12.63     | 6.84 / 17.37  | 3.96 / 14.29 |
| 08 drinking           | 3.04 / 15.62      | 2.99 / 12.42     | 3.71 / 17.13  | 3.71 / 13.41 |
| 09 table place        | 13.37 / 17.83     | 13.24 / 16.56    | 18.20 / 22.65 | 14.25 / 17.42 |
| 10 drive to spot      | 6.06 / 8.92       | 5.96 / 7.87      | 7.98 / 10.96  | 6.85 / 8.90  |
| 11 scan sparkles      | 9.87 / 10.60      | 3.31 / 5.08      | 14.98 / 17.11 | 4.34 / 6.52  |

Every example is inside the 41.7 ms budget idle at the median and p95; the max (not shown)
reaches 23 to 54 ms on single frames in most examples. The malloc tuning alone (same code,
`--no-tune` against default, run back to back) moved the worker's 11 from 14.98 to 10.77 ms and
09 from 18.20 to 14.24; the rest of 11's gain is the sparkles rewrite (example 11's README,
"Cost").

## The feed under a busy engine on abra (12-09)

A fake wrist camera (640 x 400 rgb8, the drawn shelf with fresh noise) at 30 Hz, the feed at 24 Hz,
720 x 720, two scenes: the scan line with sparkles (animated), and the choosing frame (four boxes,
labels, title, hints). "busy": one Python thread in the engine's process that never sleeps.
"kept": how much of that thread's work is left with the feed running.

**Without ROS** (`tools/bench_feed.py`, abra host, OpenCV 4.11, 6 s per cell; latency is capture
to publish):

| Path, scene, load                  | Rate    | Frame med / p95 ms | Latency med / p95 ms | Kept  | set_overlay ms |
| ---------------------------------- | ------- | ------------------ | -------------------- | ----- | -------------- |
| in-process, sparkles, idle         | 24.0 Hz | 4.3 / 4.8          | 14.0 / 29.8          |       |                |
| in-process, sparkles, busy         | 1.4 Hz  | 751 / 905          | 776 / 919            | 99 %  |                |
| worker, sparkles, busy             | 24.0 Hz | 35.9 / 36.5        | 47.5 / 62.1          | 96 %  |                |
| worker, boxes, busy                | 24.0 Hz | 36.0 / 36.1        | 56.6 / 62.1          | 92 %  |                |
| feed process, sparkles, idle       | 24.0 Hz | 4.4 / 4.8          | 14.8 / 30.5          |       | 0.17           |
| feed process, sparkles, busy       | 24.0 Hz | 4.5 / 5.2          | 21.0 / 29.9          | 99 %  | 5.2            |
| feed process, boxes, busy          | 24.0 Hz | 4.6 / 4.8          | 26.3 / 34.8          | 100 % | 5.2            |

**Over ROS 2** (`tools/bench_feed_ros.py`): everything in one container on abra
(`ghcr.io/rammp-org/rammp-kitchen-capability-engines/microwave:dev`: Humble, Cyclone DDS, OpenCV
4.5.4, numpy 1.26.4), bridge network, `ROS_LOCALHOST_ONLY=1`, domain 87, 6 s per cell after 3 s
of warm-up. Separate processes for the camera node, the engine (an rclpy node spun by a
`MultiThreadedExecutor`, the overlay state sent every 0.5 s) and a meter subscribed to
`/engine_overlay/image_raw` (`EngineOverlayImage`, every message carried the run's token).
Latency is the camera's header stamp to the meter's receipt; frame is the drawing process's
decode to publish (publishing a 1.5 MB message is 1.7 ms of it).

| Path, scene, load                  | Rate    | Latency med / p95 / max ms | Gap p95 / max ms | Frame med / p95 ms | Kept  |
| ---------------------------------- | ------- | -------------------------- | ---------------- | ------------------ | ----- |
| in-process, sparkles, idle         | 24.0 Hz | 32 / 44 / 44               | 46 / 47          | 7.7 / 12.0         |       |
| in-process, sparkles, busy         | 0.8 Hz  | 1278 / 1452 / 1462         | 1348 / 1366      | 1087 / 1397        | 93 %  |
| in-process, boxes, busy            | 1.2 Hz  | 1053 / 1091 / 1093         | 1047 / 1049      | 998 / 1046         | 94 %  |
| worker, sparkles, idle             | 24.0 Hz | 33 / 42 / 44               | 46 / 47          | 8.5 / 12.7         |       |
| worker, sparkles, busy             | 20.5 Hz | 83 / 102 / 108             | 61 / 69          | 45.4 / 59.1        | 87 %  |
| worker, boxes, busy                | 20.9 Hz | 87 / 102 / 106             | 59 / 78          | 45.1 / 59.0        | 87 %  |
| feed process, sparkles, idle       | 24.0 Hz | 31 / 41 / 41               | 46 / 51          | 7.8 / 12.1         |       |
| feed process, sparkles, busy       | 24.0 Hz | 29 / 42 / 46               | 46 / 47          | 7.8 / 12.2         | 100 % |
| feed process, boxes, idle          | 24.0 Hz | 32 / 45 / 46               | 42 / 46          | 7.1 / 8.1          |       |
| feed process, boxes, busy          | 24.0 Hz | 32 / 42 / 42               | 43 / 44          | 7.2 / 8.4          | 100 % |

- With rclpy running, the old in-process path is worse than without ROS (0.8 to 1.2 Hz): the
  executor's threads compete for the GIL too.
- The worker alone keeps the rate only without ROS: with rclpy in the engine it drops to 20.5 Hz,
  83 ms latency, and takes 13 % of the engine thread's work.
- The feed process is the same busy or idle: 24.0 Hz, ~30 ms from camera stamp to the UI's
  subscriber, 7.8 ms a frame, nothing taken from the engine. `set_overlay` costs the engine 0.2
  ms idle and one GIL switch (5.3 ms) under a busy thread; it returns without waiting for a frame.
- In the container the frame is ~3 ms slower than on the host (OpenCV 4.5.4 against 4.11, and
  the 1.7 ms publish); still under a fifth of the budget.
- Discovery on the bridge network with `ROS_LOCALHOST_ONLY=1`: the image's Cyclone config
  (multicast discovery, `ParticipantIndex none`) did not find peers on `lo` after the first cell,
  so the run passed a localhost unicast config in `CYCLONEDDS_URI` (multicast off, participant
  index auto, peer 127.0.0.1). On the robot (`--network host`, the image's config) this does not
  apply.
