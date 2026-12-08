# 03: Loading bars

![A four-step action: checklist, estimated bar, a wait pill while SAM 3 overruns](out/action.gif)

## The idea

The waits in our engines are long and mostly invisible: a cuRobo plan (0.5 to 1 s), a SAM 3
Detect (a few hundred ms to a few s), an arm move (seconds), a scan (5 to 10 s). A screen that
doesn't change for three seconds looks frozen, and a bar stuck at 100 % while the arm is still
working looks broken. This example shows how far an action has got in both places RammpUI offers,
and how to keep that honest.

![One frame at full size, mid-detect](out/loading.png)

The pieces are in `ramms_ui_tools.progress` (not re-exported from the package root):

| Name                                                    | What it is                                                                                 |
| ------------------------------------------------------- | ------------------------------------------------------------------------------------------ |
| `panel_progress(fraction, scale=, phase=, message=, pausable=)` | the panel's `progress` dict, from a validated fraction, on an explicit scale        |
| `FRACTION`, `PERCENT`                                   | the two scales: 0-1 (the bridge schema) and 0-100 (the `fridge_ui_demo` mock's widget)     |
| `Steps(names, expected_s)`                              | a multi-step action: `label(i)` "2 of 4: Detecting", `fraction(i, within)`, `panel(i, scale=)` |
| `eased`, `estimate`                                     | pure: elapsed time and expected durations to a fraction that never goes back nor hits 1    |
| `StageTimer(steps)`                                     | engine-side: `begin(i)`, `next()`, `finish()`; `fraction()`, `elapsed()`, `total()`        |
| `ProgressBar(fraction, text, detail, place)`            | layer: a determinate bar in the info band (`BAND`) or slim at the image's foot (`IMAGE`)  |
| `Shimmer(phase, text, detail, place)`                   | layer: an indeterminate bar, a highlight sweeping along the track                          |
| `WaitPill(text, elapsed_s)`                             | layer: "Waiting for SAM 3 · 4 s" with a spinner, at the image area's bottom (or `TOP`)    |
| `Checklist(steps, current, spin_s, failed)`             | layer: done (tick), current (spinner, white text), to do (hollow ring), on a card at the top-left |
| `elapsed_label(s)`                                      | "4 s", "1 min 05 s"                                                                        |

![The bar variants: determinate and shimmer, in the band and at the image's foot](out/bars.gif)

Colours follow the [style guide](../../docs/STYLE_GUIDE.md): every fill, spinner and done tick is
`ROLE_PROGRESS` (RammpUI's light blue) on `ROLE_PROGRESS_TRACK`, never yellow, which is the
user's selection. All text is 28 px or more at 720, white on slate, or `ROLE_TEXT_SECONDARY` on
the checklist's backdrop-coloured card for the steps that are not running.

## Which one to use

**The panel's bar** (`RunUI.send(message, [STOP], progress=steps.panel(i, scale=...))`): RammpUI
binds `pct` to a native progress bar beside the buttons. It is always visible, needs no camera,
and is the right place for the coarse story: one send per step, "2 of 4: Detecting". Don't stream
it: every `send` is a ROS call to the bridge, and RammpUI only redraws what changed. It has no
indeterminate mode (`pct` is just a number), so during a wait of unknown length leave `pct` at the
step's start and let the message say what is happening.

**The feed** (layers in the overlay frame): drawn 24 times a second, so it can move smoothly while
`execute()` is blocked inside one call. Use it for everything that has to keep moving:

- `ProgressBar`: when the fraction is known (n of m items, time through a planned trajectory) or
  estimated from expected durations (`StageTimer`). In the info band with "3 of 4 · Detecting",
  or `place=IMAGE` when the band carries hints.
- `Shimmer`: a wait with no length at all and no useful estimate.
- `WaitPill`: any wait with nothing to watch (planning, SAM 3). The seconds start counting after
  1 s, so a short wait shows only the words and a long one never looks frozen.
- `Checklist`: a multi-step action, so the user sees where in it the robot is and which step
  failed (`failed=True` turns the current step into a red cross). It covers the image's top-left
  corner; leave it out when that corner matters (a crop can move the image away from it).
- The scan line (`Overlay.scanning`) stays the "the camera is looking" indicator. Use it during
  a scan alongside the bar; nothing here duplicates it.

Bars in the band repaint the band, so the Overlay's `hints`, `countdown` and band `message` are
covered: leave them empty and put the words in the bar's `text`. A layer's time (a shimmer's
phase, a pill's seconds) is a field, set in the function passed to `feed.set_overlay`; layers stay
pure so they render the same in the worker process.

## The scale gotcha

The bridge schema (rammp-UI-bridge `docs/USER_INPUT_JSON_SCHEMA.md` §6.4) says `pct` is a 0.0-1.0
fraction, bound straight to Unreal's `UProgressBar::Percent`. The orchestrator's `fridge_ui_demo`
mock sends 0-100 instead, for a widget bound to a 0-100 field. Nothing between the engine and the
widget checks or rescales. A fraction sent to a 0-100 widget shows an empty bar; a percentage sent
to a 0-1 widget shows a full bar from the first step.

So `panel_progress` takes a fraction (0 to 1) and a **required** `scale=FRACTION` or
`scale=PERCENT`, and refuses anything outside [0, 1] (a value in (1, 100] is named as a likely
percentage). Keep fractions everywhere else, convert once at the panel, and check which widget you
target. `pct` is rounded to 0.1 % so resending an unchanged step sends the same payload.
`ctx.progress()` (the orchestrator's `ExecuteAction` feedback) takes a fraction too.

## The 120 s timeout and Heartbeat

The orchestrator cancels a run whose `ctx.progress()` has been silent for 120 s. That is easy to
hit without doing anything wrong: a long move, a slow scan, or a user who takes a while to answer
blocks the run's loop. `ramms_ui_tools.ros.Heartbeat(ctx)` wraps ctx and re-sends the last
`progress()` every 20 s from its own thread while nothing else has. Call `hb.progress(...)` once
per step and `hb.start()` / `hb.stop()` around the run (in a `finally`).

The heartbeat feeds the orchestrator, not the panel: `ctx.progress()` is never shown to the user.
The panel comes from `RunUI.send`, which `RunUI.motion` re-sends if the bridge drops it.

## Honest progress

- **Never fake 100 %.** The bar reaches 1 only when the work has really ended
  (`StageTimer.finish()`). `estimate()` keeps every step below its end until the next one starts.
- **Estimates come from logs.** `expected_s` are measured durations, not hopes. A step shows 80 %
  of itself at its expected time, then slows down and creeps towards 95 % without reaching it, so
  an overrun looks like "taking longer", not "stuck" or "done". For one 2 s step:

  | elapsed (s) | 0 | 1 | 2 | 3 | 4 | 8 | 20 |
  | ----------- | - | - | - | - | - | - | -- |
  | fraction    | 0.00 | 0.40 | 0.80 | 0.91 | 0.93 | 0.94 | 0.95 |

- **Never backwards.** `estimate()` only grows as steps advance; `StageTimer.fraction()` also
  holds its maximum, so a retried step doesn't pull the bar back. A step that ends early makes the
  bar jump forward to the next step's start: that jump is the truth.
- **No percentages for estimates.** A number like "62 %" claims a precision an estimate doesn't
  have; the bar's `detail` shows elapsed time instead.
- **Failure stays visible.** Mark the failed step on the checklist and show the error notice
  before `execute()` returns (the orchestrator hides the feed when it does).

## Files

- `preview.py`: renders `out/action.gif` (a four-step action, 8 fps, half size), `out/bars.gif`
  (the four bar variants) and `out/loading.png` (720 x 720, mid-detect) through the same `Feed` an
  engine uses, with a fake clock. `--process` draws in a worker process (same pixels).
- `engine_snippet.py`: a reference sketch of the wiring in a `CapabilityEngine.execute()`:
  `Steps` and a `StageTimer`, one panel send and one `hb.progress` per step under `RunUI.motion`
  (Stop works while a step blocks), the feed's overlay function building the checklist, bar and
  wait pill, the scan line during the scan, a failure marked before the error notice. The step
  bodies are stubs. It needs the RAMMP stack and is not run by the tests.

```bash
uv run --python 3.10 --with-editable . python examples/03_loading_bars/preview.py --process
```
