# 07: Feeding

![One bite: the fork picked up, a piece chosen by flick and tap, picked up, brought over, an open mouth, closer, the bite, back to the bowl, Done eating by the stick, let go, driving](out/feeding.gif)

The arm brings food to the user's mouth. This is the most personal thing the robot does, so the
screen has one job above the others: **the user is never surprised.** At every moment the feed
says what the arm is doing (moving toward you, waiting, holding still, moving away, stopped),
what it is waiting for from the user, and how to stop it.

![Six states: choose a bite, picking it up, waiting for an open mouth, coming to you, at the mouth, stopped near the face](out/feeding.png)

The phases and the user's signals are rammp-feeding's (`rammp-org/rammp-feeding` `main`,
5ce2a4c, 2026-12-07): its `start_meal` action, `deliver.py`'s stages, `face.py`'s open-mouth
test, `ui_text.py`'s words. Where this design adds something the engine doesn't do today, the
tables say **new**.

## What rammp-feeding does today

| | rammp-feeding (main) |
| --- | --- |
| Choosing a bite | Automatic: `perception.rank` takes the highest piece SAM 3 finds (`"piece of food"`). The user only presses Feed a bite, New bite or Same bite again |
| The go signal | An open mouth, seen by MediaPipe FaceLandmarker on the **wrist camera** (no face camera): inner-lip gap / mouth width (`\|L13-L14\| / \|L61-L291\|`) above 0.20 for 0.30 s; frames with no face skipped up to 0.30 s; 25 s to open, else "No open mouth was seen" and the arm goes back |
| Bite taken | Force at the tool (from joint torques) above 2.0 N for 0.10 s, or the panel's Got it; Not now ends it with no bite; 25 s, else "No bite was felt" |
| Stop | The panel's Stop cancels where the arm is: "Stopped. The arm is holding still where it was." No retreat; Put the fork back backs away first |
| The joystick | Not used. The runbook: never drive the chair while the fork is in the gripper |
| The feed | `wrist_view.py`: 800 x 500 at 4 Hz while a bite is found and picked up (green mask tint, a yellow ring on the chosen piece, no words); hidden for the carry, the mouth and the retract |
| Face state | Not published. The user sees "Waiting for an open mouth" and nothing about whether a face is seen |

## Phase by phase

| Phase | The feed | The arm (rammp-feeding's step) | What it needs from the user | The panel (`RunUI.send`) |
| --- | --- | --- | --- | --- |
| Fork | "Getting ready", a bar "Picking up the fork" | `pick_up_fork`, about 30 s | nothing; hold the stick to stop | "Start the meal: the arm is moving." then "Picking up the fork" |
| Choose (**new**) | "Pick a bite": every piece outlined blue, the engine's own pick filled yellow with its label; the dial: ◀ ▶ piece, ▲ ▼ exit; the band "Press Feed a bite on the panel ▼" | over the bowl, still (`wait_tap`) | a piece: tap it on the feed, or flick ◀ ▶ (left to right); then Feed a bite. Or Done eating (button, or hold ▲ or ▼) | **new**: "The arm will take the yellow piece. Tap another piece or flick the joystick to change it, then tap Feed a bite. Tap Done eating to finish." [Feed a bite] [Done eating] [Stop] |
| Pick up | "Getting your bite": the camera eases in on the chosen piece (still yellow, the others gone), a bar with rammp-feeding's step words, "2 of 3" | `over`, `perceive`, `acquire` and the food check | nothing; hold the stick to stop | "Moving over the bowl", "Picking up the food", "Checking the food is on the fork" |
| Carry | "Bite coming"; the approach band: » Coming over, the fork moving along the track toward the person | `swing`: one planned path to the look pose in front of the user | nothing; hold to stop | "Bringing the food over" [No food] [Stop] |
| Wait | "Open when ready"; the face pill: ● No face / ● Face seen / ● Mouth open; the band: ‖ Waiting for you, the fork at the look pose | `present`, still, looking for an open mouth (25 s) | **the go signal: open your mouth** | **new**: "Open your mouth when you're ready: the arm then comes closer and stops about 8 cm away. Tap Not now to skip this bite." [Not now] [No food] [Stop] |
| Approach | "Coming to you"; » Coming to you, the fork reaching the end of the track | `approach`: a straight move, stopping 8 cm short of the mouth | nothing; hold to stop | **new**: "Coming closer. It stops about 8 cm from your mouth." |
| At the mouth | "Take the bite", then "Bite taken"; ‖ Holding still, the fork at the person | `bite`: holds still until the force says a bite (or 25 s) | take the bite (the force is the signal), or Got it / Not now | "Take the bite when you're ready. Tap Got it if you took it, or Not now." [Got it] [Not now] [No food] [Stop] |
| Back | "Back to the bowl"; « Moving away, the fork going back | `retract`: straight back, then a planned path over the bowl | nothing; hold to stop | "Going back to the bowl" |
| Next | "Next bite?", "Bite taken" on the image, the bowl again | over the bowl, still | New bite / Same bite again / Done eating, or a new piece first | "Bite taken. Ready for the next one? The arm is back over the bowl. Tap New bite, Same bite again or Done eating." |
| Finish | "Finishing", a bar "Putting the fork back"; the dial shows nothing (the user chose to leave) | `put_down_fork` | nothing (the panel's Stop still works) | "Putting the fork back" |
| Let go (**new**) | "Let go of the joystick to drive", filling while the stick is centred | home | let go of the stick | **new**: "Let go of the joystick to drive." |
| Stopped | "Stopped"; ‖ Stopped, the fork where it stopped on the track; the dial: exit | holds where it is | Put the fork back (button, or hold the stick) | "Stopped. The arm is holding still where it was. The fork is still in the gripper. Tap Put the fork back: the arm moves back over the bowl first, then returns the fork." |

The title band says what the user can do or where they are ("Open when ready", "Take the
bite"); the info band says what the arm is doing ("Coming to you"). The panel says both in a
sentence and holds every button.

## The arm is coming toward you (shared with 08)

`transfer.Approach` is the info band from the carry to the return, the same in feeding and
drinking:

- **An icon for the arm's motion**: two chevrons toward the user while it comes (carry,
  approach), away while it leaves, a pause sign while it is still (waiting, at the mouth,
  stopped). Never colour alone: the words say it too.
- **Words**: Coming over, Waiting for you, Coming to you, Holding still, Moving away, Stopped.
- **A track** from the bowl to a person glyph, the fork (or the cup) on it, filled behind it in
  `ROLE_PROGRESS` blue. The carry fills the first 60 % (to the look pose), the approach the rest,
  so the user sees how close the arm will come before it starts. It ends short of the person: it
  stops short of the mouth.
- **No yellow**: the arm moving is the system working. Yellow appears only when the user holds
  the stick to stop (the guide's countdown, "Hold ◀ to stop").

## The face camera, without a face mesh

While the arm waits for an open mouth, a pill at the top of the image says what the engine sees:
**● No face** (`OFF` dot), **● Face seen**, **● Mouth open** (`SUCCESS` dot). Nothing is drawn
on the face: no landmarks, no box, no mouth outline. The user sees the wrist camera's own picture
of themselves (useful to get into view), and a word.

`transfer.OpenMouth` is face.py's test, pure (ratio 0.20, held 0.30 s, gaps up to 0.30 s
skipped), so the pill says Mouth open exactly when the engine will act. Its `go` turns True when
the engine would start the approach. The pill shows only while the engine is looking: rammp-
feeding measures the mouth once, then moves without tracking it.

## Who has the stick

The engine takes the stick (base SHARED) for the whole meal (**new**: rammp-feeding doesn't use
the stick). That enforces the runbook's rule that the chair never drives while the fork is in
the gripper, and gives a user who can't reach the touchscreen a way to choose and to stop.

| Phase | The chip | The stick | Held 1.5 s / 0.5 s |
| --- | --- | --- | --- |
| Choose, Next | Robot arm · Feeding | ◀ ▶ step through the pieces, left to right | ▲ ▼ (and ◀ ▶ at the ends): exit, Done eating (1.5 s) |
| Every arm move (fork, pick up, carry, wait, approach, mouth, back) | Robot arm · Feeding | nothing steps | **any direction: stop** (0.5 s), the same as the panel's Stop |
| Stopped | Robot arm · Feeding | nothing steps | any: exit, Put the fork back (1.5 s) |
| Finish | Robot arm · Feeding | nothing (the user chose to leave) | nothing; the panel's Stop |
| Let go | Nobody · base idle | must be centred 0.5 s | |
| After | Driving | drives the chair | |

- **Stop is quicker than exit.** Near the user a stop must be fast, so a second `GuideModel`
  with `GestureParams(exit_hold_s=0.5)` runs during moves. It is still a hold, not a flick, so a
  tremor or a bump doesn't stop the arm at the face.
- **One `stop_phase()` for the whole transfer.** A new `Phase` disarms the stick; with one
  instance a stick pushed during the carry still counts in the approach.
- **The countdown says what the hold does**: `compose` writes the dial's word into the guide's
  band, "Hold ◀ to stop" in a move, "Hold ▼ to exit" at the bowl.
- **The bite and the sip don't need the stick.** The force (feeding) and the timer (drinking)
  end them, so a user who can use only the stick is never stuck at the mouth.

## Event flow

```mermaid
sequenceDiagram
    participant U as User
    participant F as Feed (24 Hz)
    participant E as start_meal
    participant D as deliver.py
    E->>F: Pick a bite: masks, engine's pick yellow
    U->>E: tap (image_tapped) or flick
    E->>F: the new pick yellow
    U->>E: Feed a bite
    E->>F: Getting your bite (bar)
    E->>D: deliver(on_stage, on_face)
    D-->>E: swing (within)
    E->>F: Approach CARRY
    D-->>E: look; each frame: open ratio
    E->>F: Approach WAIT + face pill
    U->>D: opens mouth (0.20 for 0.30 s)
    D-->>E: approach
    E->>F: Approach APPROACH
    D-->>E: bite (holds)
    U->>D: bites (2 N for 0.1 s)
    D-->>E: retract
    E->>F: Approach LEAVING, then the bowl
    U->>E: hold the stick anywhere in a move
    E->>E: cancel_own_run: the arm holds
    E->>F: Approach STOPPED
```

`deliver.py` and `face.py` publish nothing about their stages or the face today; the two
callbacks (`on_stage(stage, within)`, `on_face(ratio, t)`) are what this design needs from them.

## Pitfalls

- **Stop holds, it doesn't retreat.** Never draw the fork going back after a Stop: it stays at
  the face until the user asks (Put the fork back backs away first). The band says Stopped with
  a pause sign; the track keeps where it stopped.
- **Don't track the face in the feed.** A box or mesh on the user's face is the thing that makes
  this feel like surveillance. A word in a pill is enough, and only while the engine is looking.
- **The bite choice must not slow the meal.** The engine's own pick is preselected, so Feed a
  bite alone does what rammp-feeding does today.
- **Labels must not cover neighbours.** In a crowded bowl the picked piece's label ("piece of
  food") goes beside it only where it covers no other piece; otherwise above or below the whole
  group, with a leader line to the piece (`MaskLayer.label_rect`, `boxes.place_labels`). The
  picked outline has a dark edge so it shows on a white bowl. The dial keeps off the masks
  (`MaskLayer.items`) and the label keeps off the dial (`MaskLayer.keep_out`, filled by
  `Guide.apply`).
- **The face pill's dot is tiny in a GIF.** `write_gif(..., keep=(style.SUCCESS, style.OFF))`
  keeps its colours in the palette.

## What isn't verified

- Nothing here has run on the robot or against rammp-feeding. The previews are drawn stand-ins.
- The bite choice, the stick, the face pill and the two callbacks don't exist in rammp-feeding.
- How long the feed stays up after a Stop: the orchestrator closes it when the action ends, so
  the Stopped frame shows only while the run is alive (rammp-feeding's Stop ends the run).
- The 0.5 s hold to stop is a guess: try it with users. A flick would be faster and a hold safer
  against bumps.
- The Put the fork back button id in the snippet is assumed; rammp-feeding offers it as the
  `finish_feeding` action after a Stop.
- The wrist camera sees the user's face during the transfer: whether the user wants their own
  face on the touchscreen is a question for them (the pill works without the picture).

## API added

`ramms_ui_tools.transfer` (new module, shared with example 08):

| Name | What |
| --- | --- |
| `CARRY`, `WAIT`, `APPROACH`, `AT_MOUTH`, `LEAVING`, `STOPPED`, `STAGES`, `MOVING`, `STAGE_TEXT` | The transfer's stages and the band's words for each |
| `track_position(stage, within)`, `LOOK_AT` | Where the item is on the track (0 bowl, 0.6 the look pose, 1 the stop) |
| `closeness(distance_m, start_m, stop_m)` | The approach's fraction from the distance to the mouth |
| `Approach(stage, position, text, item)` | Layer: the info band, "the arm is coming toward you" (`FORK` or `CUP`) |
| `FaceStatus(state)`, `NO_FACE`, `FACE_SEEN`, `MOUTH_OPEN` | Layer: the face camera's state, a dot and a word |
| `OpenMouth(params)`, `OpenMouthParams` | face.py's open-mouth test, pure: `update(ratio, t)` -> state, `go` |
| `stop_phase(text)`, `STOP` | A `guides.Phase` where every direction held stops the arm |
| `compose(guide, overlay, band)` | `Guide.apply` with a band in place of the guide's prompt, the countdown in the dial's word |
| `row_steps(k, n, label)`, `left_to_right(boxes)` | Stepping through items left to right with the stick |

Core changes (small, additive):

- `preview.stand_in_face(width, height, near=, mouth=, item=, loaded=, turn=)`: a drawn face
  for the wrist camera's view of the user.
- `preview.write_gif(..., keep=())`: colours the GIF palette must hold (tiny status dots).
- `taps.MaskLayer.items`: the masks' boxes as `boxes.Item`s, so `guides.avoid_boxes` keeps the
  dial off masks as it does off boxes.
- `guides.StickDial`: an exit direction pushed is yellow only once its hold has started (a
  countdown runs); before that, or with a stick still held from an earlier phase, it gets the
  pressed blue. Example 05's `session.gif` and `exit.gif` change in one frame each (rerun its
  preview).

## Files

- `preview.py`: the run-through through `Feed`, two `GuideModel`s and the layers, with a fake
  clock, a scripted stick, one tap sent the engine's way (`image_tapped` -> `tap_of` ->
  `feed.to_source` -> `MaskPicker.tap`), a simulated open ratio fed to `OpenMouth`. It prints
  the panel's sentence at each phase and the events. `--process` draws in a worker process.
- `engine_snippet.py`: the wiring into `start_meal`: the stick and the base (example 05), the
  bowl's choice with taps and flicks, every move under `stop_phase()`, deliver.py's stages and
  face.py's frames into the band and the pill, the Stopped frame. Needs the RAMMP stack.
- The tests are in `tests/test_transfer.py`.

```bash
uv run --python 3.10 --with-editable . python examples/07_feeding/preview.py --process
```
