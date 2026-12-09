# 05: Control guides

![A joystick session: driving, the engine takes the stick, choose, wait for Grab, hold to exit, let go, driving again](out/session.gif)

## The driver's questions

The person in the chair drives with the HMI joystick. While an engine runs it may take the stick
(the base in SHARED: the stick stops driving the chair and goes to the engine), use it as a
selector, wait for a panel button, or wait for the stick to be let go before it hands driving
back. At every moment the driver must be able to answer four questions from the screen:

| Question                           | Where the guide answers it                                                                                                                                                                                            |
| ---------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Who has the stick now?             | The chip at the right of the title band, an icon and words at 28 px: **Driving** (outlined white, a wheel: the chair), **Robot arm · Fridge view** (filled blue, an arm), **Nobody · base idle** (outlined dim), **Nobody · e-stop** (red, `ROLE_DANGER`). Never yellow: the words say who |
| What does each direction do?       | The stick dial in the image corner that hides the fewest boxes: the live stick as a dot in a small gate with an arrow each way (white: it does something; dimmed: nothing), and each meaning once beside it ("◀▶ item": a flick steps; "▲▼ exit": hold to exit; one meaning is just its word). The row of the direction pushed gets a pill: RammpUI's pressed blue for a step, yellow for an exit once its hold has begun |
| What is the engine waiting for?    | The info band: "Flick the joystick to choose", "Hold still", "Press **Grab** on the panel" with an arrow toward the panel, "Let go of the joystick to drive" with a meter filling while the stick is centred       |
| How do I get out?                  | The "exit" directions on the dial. Held, the band becomes the countdown "Hold ◀ to exit", filling toward the push (left fills leftward, right rightward, up and down outward from the centre), and a ring fills round the dial's gate |

![Six states: choosing, holding down to exit, waiting for Grab, hold still, let go to drive, e-stop](out/states.png)

**Where the dial goes.** The dial's words are 28 px like all text; merging identical words
keeps its card to about 240 x 104 px of the 720 px frame (185 x 104 with one word).
`Guide.apply` passes the overlay's boxes to it (`avoid_boxes`); it takes the bottom corner you
ask for (`dial_corner`) unless another corner (the other bottom one, then the top ones, not when
a message pill is at the top) covers clearly fewer boxes, the selected box weighing 3. Box
labels keep clear of the card: `apply` turns `Overlay.boxes` into a `boxes.Boxes` layer (drawn
the same) and adds the dial to every Boxes layer's `keep_out`. With both shelves boxed, as in
the images, it fits bottom right, beside the lower shelf's cup.

RammpUI has its own on-screen stick widget, which can mirror what the drive is commanded
("Sticks follow the robot"). The guide complements it and does not redraw the chair's drive: it
says what the stick means to the engine right now, which only the engine knows.

## Two safety rules

From fridge_peering_mode's shelf view spec (`docs/shelf_view.md`, rammp-kitchen-capability-engines):

- **R4, never trapped: exit by the stick alone always works.** The pilot may be unable to press the
  stick button or reach the touchscreen. So every phase that waits on the user has a direction
  that exits when held 1.5 s. `Phase.select` and `Phase.press` raise `ValueError` without one;
  by default every direction that does not step exits. Exit is a hold, not a flick, so a flick
  past the last item does not throw the user out: a flick only starts the countdown, and letting
  go, another direction or a lost sample cancels it.
- **R5, safe hand-back: driving comes back only with the stick centred.** The MIB does not check
  the stick when a node ENABLEs driving: a stick held at that moment drives the chair at once. So
  after an exit the arm goes home, then the guide shows "Let go of the joystick to drive" until
  the stick has been within 0.05 of centre for 0.5 s without a break (`Event("centred")`), and the
  ENABLE is sent only while it is still centred. A user who pushed left to exit is usually still
  pushing left when the arm gets home: that is the case this rule is for (see the GIF).

Stop, a cancel, an error, or the base leaving SHARED (the user disabled it from the HMI, an
e-stop) never hand back: the arm holds, the base is released to IDLE, and the guide shows
"Stopped: base idle" or "Stopped: e-stop" with a Nobody chip.

![The exit and the hand-back, close up](out/exit.gif)

## The state model

The engine never assembles the guide by hand. It says what it needs (a `Phase`), passes the
base's state and the stick every loop, and gets back the `Guide` to draw and the stick's events:

```python
from ramms_ui_tools.gestures import FreshStick, LEFT, RIGHT
from ramms_ui_tools.guides import GuideModel, Phase

model = GuideModel("Fridge view", panel_side="down")  # the panel is below the feed
guide, event = model.update(base, Phase.select({LEFT: "item", RIGHT: "item"}), stick, now)
feed.set_overlay(guide.apply(Overlay(title="Top shelf", boxes=boxes)))
if event and event.kind == "step":
    ...  # event.direction
if event and event.kind == "exit":
    ...  # go home, then Phase.let_go()
```

| Phase                                         | The stick                                  | Band                                       |
| --------------------------------------------- | ------------------------------------------ | ------------------------------------------ |
| `Phase.driving(text="")`                      | not the engine's                           | the overlay's own (or `text`)              |
| `Phase.select(steps, exits=None, text=...)`   | flicks step; held exits                    | "Flick the joystick to choose"             |
| `Phase.press(button, steps=None, exits=None)` | flicks may still step; held exits          | "Press [Grab] on the panel" ▸              |
| `Phase.hold_still(text, exits=all)`           | held exits; `exits=()` only on the way out | "Hold still"                               |
| `Phase.let_go()`                              | must be centred 0.5 s                      | "Let go of the joystick to drive" (meter)  |

`guide_for(base, phase, stick, t, ...)` is the same mapping as a pure function: no state, safe to
call from the feed's thread (the snippet does while the loop is blocked in the hand-back).
`GuideModel` adds the gesture state (`gestures.StickInput`, `gestures.Centred`) and its rules:

- Events only while the stick is the engine's (base SHARED, or `NO_BASE` for a setup with no
  base). Otherwise the guide is BLOCKED: no dial, the band says why.
- A new phase disarms the stick: one held through a move, or through the base going SHARED,
  does not fire until it has been let go.
- `Event("centred")` once per let-go phase.

## Wiring the base's states

| MibStatus `system_state` | `base_state()`  | Chip                        | The engine's phase shows    |
| ------------------------ | --------------- | --------------------------- | --------------------------- |
| 5 SHARED                 | `shared`        | Robot arm · engine          | as asked                    |
| 2 ENABLED                | `enabled`       | Driving                     | "The joystick drives the chair" (blocked) |
| 1 IDLE                   | `idle`          | Nobody · base idle          | blocked; let-go still shows |
| 6 ESTOP, 3 ERROR         | `estop`, `error`| Nobody, red                 | "Stopped: e-stop" (blocked) |
| 0, 4, 7                  | `initializing`, `autonomous`, `push_assist` | Nobody · why | blocked              |
| no status for 1.5 s      | `None`          | Nobody · no base status     | blocked                     |

- **Read** `/rammp/mib/status` (`rammp_base_interfaces/MibStatus`, best effort, 2 Hz) with a
  subscription made once when the node starts: subscriptions made and destroyed per run
  sometimes never match the MIB. Pass `base_state(msg.system_state)`, or None once it is stale.
- **Take the stick**: `/base/acquire_control` for a token, then `DriveCommand` REQUEST_SHARED on
  `/rammp/drive_command` (best effort) repeated until MibStatus says SHARED. In SHARED the MIB
  drives only on the token holder's twists and publishes the stick on `/rammp/joystick/xy_twist`
  (`XYTwist`: x right, y up, in [-1, 1], a circular gate, ~30 Hz, best effort).
- **Losing SHARED mid-run** (the user disabled it from the HMI, an e-stop, another node's grant):
  stop and hold the arm; the guide goes BLOCKED by itself. Never ENABLE.
- **Hand back**: `/base/release_control` (from SHARED the base stops and drops to IDLE), then,
  only once `Event("centred")` came and the stick is still centred, `DriveCommand` ENABLE
  repeated until ENABLED. The chip goes Robot arm → Nobody (base idle) → Driving.

fridge_peering_mode's `base_shared.SharedBase` does all of this (`enter`, `check`, `exit`,
`hand_back`); `engine_snippet.py` shows it wired to the guide.

## Files

- `preview.py`: one simulated session through `Feed` and `GuideModel` with a fake clock and a
  scripted stick, into `out/`: `session.gif` (13 s, 8 fps, half size), `exit.gif` (the exit to
  driving again, the bottom of the frame), `states.png` (six states, built with `guide_for`),
  `control_guides.png` (720 x 720). `--process` draws in a worker process (same pixels). It
  prints the session's events.
- `engine_snippet.py`: a reference `execute()` with the XYTwist subscription (best effort) into a
  `FreshStick`, a MibStatus watch, `GuideModel` in a 30 Hz loop, choose-then-Grab, hold to exit,
  home, let go, hand back, and the finally that leaves the base IDLE on any other way out. It
  needs the RAMMP stack and is not imported by the tests.
- The package: `ramms_ui_tools.gestures` (`GestureParams`, `StickInput`, `Centred`,
  `FreshStick`, `direction`) and `ramms_ui_tools.guides` (`Phase`, `GuideModel`, `guide_for`,
  `Guide`, the layers `OwnerChip`, `StickDial`, `FillBand`, `PressBand`, `MessageBand`,
  `MessagePill`).

```bash
uv run --python 3.10 --with-editable . python examples/05_control_guides/preview.py --process
```

Colours follow the [style guide](../../docs/STYLE_GUIDE.md): yellow only for the selected box and
a hold to exit (the countdown band, the ring round the gate, the pill on the held exit's word);
red only for a stop (`ROLE_DANGER`, white text 5.0:1); the arrow toward the panel and the
hold-still icon are white.
