# Performance: drawing the feed next to busy Python threads

The overlay frame is cheap to draw: 1 to 3 ms for a 720 x 720 frame. It becomes expensive when
another Python thread in the same process is busy, which in a capability engine it usually is (the
rclpy executor, the engine's own loop, planning, perception callbacks).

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

## Decision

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
