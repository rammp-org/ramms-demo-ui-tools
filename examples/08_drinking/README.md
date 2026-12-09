# 08: Drinking

![A drink: find the cup, grip and lift it, Give me a sip, the drink comes over level, no face, a face, an open mouth, closer, the sip with its countdown, Done sipping, back, put the cup down by the stick, let go, driving](out/drinking.gif)

The arm brings a cup to the user's mouth, holds it for a sip and takes it back. As in
[07](../07_feeding/README.md) the screen's first job is that **the user is never surprised**,
with two more for a drink: say that the cup **stays level**, and say exactly when it will be
**taken back**.

![Six states: the cup found, gripping the handle, the sip choice, no face yet, the sip with its countdown, stopped near the face](out/drinking.png)

The phases and the user's signals are rammp-drinking's (`rammp-org/rammp-drinking` `main`,
40697ba, v0.2.27): its `drink` action, `actions.py`'s steps, `ui_text.py`'s words, and the open-
mouth test it calls in rammp-feeding. Where this design adds something, the tables say **new**.

## What rammp-drinking does today

| | rammp-drinking (main) |
| --- | --- |
| Finding the cup | The user taps the cup in RammpUI (classes `drink cup`, `cup`, `mug`); the arm looks at it (`gaze`), SAM 3 finds the handle (`blue handle`, `cup handle`, ...) |
| The go signal | Two: the panel's Give me a sip (the sip choice, `drinking.sip.choice`), then an open mouth at the look pose (rammp-feeding's MediaPipe test on the wrist camera, `delivery.wait_open`) |
| The approach | One straight move at 0.10 m/s, the cup's tip stopping 10 cm short of the mouth (`stop_m`): the user leans in |
| Done sipping | `sip_s` 5 s, or the panel's Done sipping / Not now (`drinking.sip.panel`, off by default); a push at the mouth stops the sip |
| Level | Every carry with the cup is planned level (`HOLD_LEVEL`), at most 15 degrees off vertical (`mug.max_tilt_deg`). Nothing tells the user |
| Cancel sip / Stop | Cancel sip (panel mode) takes the drink back along the path it came. Stop holds where it is: "Stopped. The arm is holding still where it was."; Put the drink down backs away from the user first |
| The joystick, face state | Neither: no stick, nothing published about the face |
| The feed | `wrist_view.py` (off by default): the handle's mask and opening while it picks the cup; nothing at the mouth |

## Phase by phase

| Phase | The feed | The arm (rammp-drinking's step) | What it needs from the user | The panel |
| --- | --- | --- | --- | --- |
| Find | "Finding the cup", the scan line, a sweeping bar "Looking for the cup" | `gaze`, `find` | nothing; hold the stick to stop | "Give a drink: the arm is moving." "Looking for the cup", "Finding the cup's handle" |
| Grip | "Getting the cup": the cup the user tapped boxed yellow, the camera easing in on the handle, a bar with the step words, "3 of 4" | `grasp`, `hold`: in front of the handle, in, grip, lift | nothing; hold to stop | "Moving in front of the handle", "Reaching into the handle", "Gripping the handle", "Lifting the cup" |
| Sip choice | "Cup in hand"; "Press Give me a sip on the panel ▼"; the dial: exit every way | at the hold pose, still | Give me a sip, or Put the cup down (button, or hold the stick) | "The cup is in the gripper. Would you like a sip, or should the arm put the cup down?" [Give me a sip] [Put the cup down] [Stop] |
| Carry | "Drink coming"; the band: » Coming over, level, the cup moving along the track | `swing`: a level, planned carry to the look pose | nothing; Cancel sip or hold to stop | "Bringing the drink over." **new**: "The cup stays level. Tap Cancel sip to take it back." [Cancel sip] [Stop] |
| Wait | "Open when ready"; the face pill: ● No face, ● Face seen, ● Mouth open; ‖ Waiting for you | `look`: still, the wrist camera on the user | **the go signal: open your mouth** | **new**: "Open your mouth when you're ready: the arm then comes closer and stops about 10 cm away. Tap Cancel sip to take it back." |
| Approach | "Coming to you"; » Coming to you | `approach`: straight, stopping 10 cm short | nothing; hold to stop | **new**: "Coming closer. It stops about 10 cm from your mouth: lean in to sip." |
| Sip | "Take a sip"; ‖ Back in 4 s, the cup at the person | `sip`: holds still 5 s | sip; Done sipping to end it sooner (or just wait) | "Holding the drink at your mouth. Tap Done sipping when you are ready." **new**: "It takes the drink back after 5 s." [Done sipping] [Not now] [Stop] |
| Back | "Taking it back"; « Moving away | `back`: straight back, then the swing retraced | nothing; hold to stop | "Taking the drink back" |
| Again | "Another sip?" | at the hold pose | Another sip, or Put the cup down (button or the stick held) | "Would you like another sip, or should the arm put the cup down?" |
| Put down | "Putting it down", a bar with the step words; the dial shows nothing | `place`, `home` | nothing (the panel's Stop still works) | "Taking the cup back to the table", "Lowering the cup onto the table", "Letting go of the cup", "Going home" |
| Let go (**new**) | "Let go of the joystick to drive" | home | let go of the stick | **new**: "Let go of the joystick to drive." |
| Stopped | "Stopped"; ‖ Stopped, cup level, the cup where it stopped; the dial: exit | holds where it is, the cup level | Put the drink down (button, or hold the stick) | "Stopped. The arm is holding still where it was." **new**: "The cup stays level." "Tap Put the drink down: the arm backs away from you first, then puts the cup on the table." |

## A stop mid-transfer: the arm holds

![The stick held left while the drink comes closer: Hold ◀ to stop fills, the arm holds, the cup level; let go, Put the drink down, it backs away](out/stop.gif)

- **The arm holds where it is.** A Stop (the panel's, or the stick held 0.5 s) cancels the move:
  the cup stays at the face, level, until the user chooses. The band says ‖ Stopped, cup level,
  and the track keeps where it stopped. Never draw the cup going back by itself.
- **Getting it away** is the user's choice: Put the drink down (or the stick held 1.5 s) backs
  away from the user first ("Moving back from your face"), then puts the cup on the table.
- **A stick still held from the stop does nothing.** The stopped phase is new, so the stick is
  disarmed until it is let go: holding on after stopping doesn't also send the cup away. The dial
  shows the push in blue, not yellow, until a new hold starts.
- **Cancel sip** (panel) is different: it takes the drink back now, along the path it came.
- **A physical e-stop** cuts power and the arm drops with the cup (rammp-drinking's runbook): the
  guide's red "Stopped: e-stop" band shows (it wins over the approach band in `compose`).

## Spill-safe wording

- Say **level** where the user might worry: the carry ("Coming over, level"), the panel ("The
  cup stays level"), a stop ("Stopped, cup level"). It is true: every carry with the cup is
  planned level, within 15 degrees.
- Say **when** the cup goes: "Back in 4 s" counts down the sip's 5 s, so the cup never leaves the
  lips unannounced.
- Say **where it stops**: 10 cm from the mouth, "lean in to sip". The user moves to the cup, not
  the other way.
- Don't say tip, tilt, pour or spill on screen: the arm never tips the cup, and the words worry.

## The shared parts

The approach band, the face pill, the open-mouth test, the stick's stop and `compose` are
`ramms_ui_tools.transfer`, shared with feeding: see [07's README](../07_feeding/README.md) for
the cue, the face pill and who has the stick, and [docs/api.md](../../docs/api.md#bringing-it-to-the-mouth-transfer)
for the API. Drinking uses the cup glyph
(`item=CUP`), its own words in `Approach.text` ("Coming over, level", "Back in 4 s", "Stopped,
cup level") and the same stick: ◀ ▶ ▲ ▼ held 0.5 s stops any move; at the sip choice and after a
stop, held 1.5 s exits (puts the cup down).

## Pitfalls

- **The countdown must match the engine's timer.** Start it when `sip` begins (the engine's step
  callback), not when the approach ends on screen.
- **No face is normal at first.** The user is often turned aside when the cup arrives; the pill
  says No face without alarm (a grey dot, not red), and the panel says what to do.
- **The cup is the user's choice, not the engine's.** It is boxed yellow from the start (they
  tapped it in RammpUI); there is nothing else to pick in the feed.

## What isn't verified

- Nothing has run on the robot or against rammp-drinking. The previews are drawn stand-ins.
- The stick, the face pill, the countdown, the level wording and the callbacks (`on_step`,
  `on_face`) don't exist in rammp-drinking. Its panel mode (Cancel sip, Done sipping) is off by
  default and not yet rehearsed there.
- Whether the face pill should show for drinking at all: rammp-drinking waits for an open mouth
  through rammp-feeding's test; its own thresholds were not read here (feeding's are used).
- How long the feed stays up after a Stop (the orchestrator closes it when the action ends).
- Done sipping by the stick: not offered (a hold stops); the 5 s timer ends the sip anyway.

## Files

- `preview.py`: the run-through and the stop, through `Feed`, two `GuideModel`s and the layers,
  with a fake clock, a scripted stick and panel, a simulated face (leaning into view, then an
  open mouth) fed to `OpenMouth`. Prints the panel's sentence at each phase. `--process` draws in
  a worker process.
- `engine_snippet.py`: the wiring into `drink`: the pick's steps on the feed, the sip choice,
  `actions.py`'s sip steps into the band, the face pill, the sip's countdown, the Stopped frame.
  Needs the RAMMP stack.
- The package: `ramms_ui_tools.transfer`, shared with 07 ([docs/api.md](../../docs/api.md#bringing-it-to-the-mouth-transfer)).
- The tests are in `tests/test_transfer.py`.

```bash
uv run --python 3.10 --with-editable . python examples/08_drinking/preview.py --process
```
