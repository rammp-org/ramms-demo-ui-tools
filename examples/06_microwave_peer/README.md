# 06: Peering into a microwave

![The arm looks in, three items appear, a flick picks the mug (partly hidden), a tap on the edge tab picks the food container, a flick picks the bowl, Grab](out/session.gif)

The door is open (the `microwave` engine opened it, or the user did). The arm moves the wrist
camera to look into the cavity, SAM 3 finds what is inside, the user picks one item with the
joystick or a tap, and presses Grab; the engine takes it out with `microwave_grab`'s brim pinch.
Driving is handed back the way example 05 does it.

The scene in the previews is a drawn stand-in (a dim cavity, a turntable, a food container, a
bowl, a mug cut by the door frame), not a camera image.

## What the user sees, phase by phase

| Phase           | Title band                          | Info band and panel                                                                                   | The engine is doing                                                                                             | It needs from the user                          |
| --------------- | ----------------------------------- | ----------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------- | ----------------------------------------------- |
| Look in         | "Looking inside", Robot arm chip    | "Hold still: the arm is moving"; panel: "Looking inside the microwave. Hold still." [Stop]              | a planned move (cuRobo) to `take_home_joints`; the scan line sweeps; the lift on the whole image                 | nothing; no stick exit mid-move, Stop is on the panel |
| Detect          | "Looking inside"                    | "Hold still: looking inside"                                                                          | one SAM 3 Detect (`"inside of microwave"` plus the item classes) on a pool thread; the guide stays live           | nothing; holding the stick 1.5 s exits (R4)      |
| Choose, several | "Bowl · 2 of 3"                     | "Press Grab on the panel"; panel: "3 items inside. Choose one with the joystick or tap it, then press Grab. ... Hold the joystick up or down to exit." [Grab, Look again, Exit, Stop] | the view pans to the selection and its neighbours; boxes, edge tabs, cut marks; the lift measured on the cavity  | a flick left/right or a tap, then Grab; up or down held exits |
| Choose, one     | "Bowl"                              | panel: "One item inside: the bowl. Press Grab to take it out. ..."                                     | as above; the dial's left and right become exits                                                                 | Grab, or an exit                                  |
| Partly hidden   | "Mug · 3 of 3"                      | panel adds: "The mug is partly hidden: Look again moves the camera to see it."                         | the selected box's edges continue, dashed, past the door frame                                                   | Grab anyway, or Look again                        |
| Nothing inside  | "Nothing inside"                    | "Press Look again on the panel"; panel: "Nothing inside the microwave. Press Look again, or Exit." [Look again, Exit, Stop] | the crop frames the opening; no boxes                                                                            | Look again, Exit, or any direction held           |
| Take out        | "Taking it out"                     | "Hold still: the arm is moving"; panel: "Taking out the bowl. Press Stop to stop the arm." [Stop]       | `microwave_grab`'s `take_out` on the chosen mask; a checklist (Reach in, Pinch the rim, Lift out, Back out)       | nothing; Stop is on the panel                     |
| Exit            | as example 05                       | "Hold still: the arm is moving", then "Let go of the joystick to drive" with its meter                 | back out of the doorway, `go_to_preset("home")`, wait for the stick centred 0.5 s, hand back (R5)                 | let go of the stick                               |

![Six states: looking in, three items, the mug partly hidden, one item, nothing inside, taking it out](out/states.png)

![Grab: the take-out's checklist](out/take_out.gif)

## The design points

**Hot food: a panel warning, never a yellow thing in the image.** The style guide keeps yellow
for the selected item. "It may be hot: the arm holds it by the rim and keeps it level." is a
panel sentence beside the Grab button it is about, and `panel_for` returns `style="warning"`
with it (`RunUI.send(message, buttons, style=...)`). The action's `may_be_hot` parameter
(default True) switches it; nothing measures heat. The sentence says what the arm will do about
it rather than asking the user to judge.

**No message pill while choosing.** Example 05's `Guide.apply` moves a message into a pill at
the top of the image, and a top pill bars the stick dial from the top corners. The cavity's top
is its empty ceiling, which is where the dial should go; with a pill the dial dropped to a
bottom corner onto the turntable and covered items. So "partly hidden" and "may be hot" live in
the panel, and the image carries only boxes, tabs, cut marks and the dial.

**Several items or one.** The items are ordered left to right; the first selected is the one
nearest the opening's centre. With several, left and right step and up and down exit; the
title says "2 of 3". With one, every direction exits. The crop (`pan.crop` through `CropTween`)
frames the selection and its flick neighbours, at most 1.6x, so the user sees where a flick
goes.

**Out of view: edge tabs.** An item wholly outside the crop gets a tab flush with the image's
edge on its side ("◀ food container"): blue with white text, yellow if it is the selection. A
tab is a tap target (at least 64 px) that selects its item. Tabs are placed by a cost search
that keeps them off the on-image boxes and their labels and out of the dial's corners.
`boxes.Boxes`' own off-screen arrow (selected item only, no text) was not enough: an unselected
item's label at the edge read as the neighbouring box's label.

**Cut by the door frame: cut marks.** `cut_sides` finds the sides of an item's box within 6 px
of the opening (SAM 3's cavity box) or the image edge. The selected item's box continues past
each cut side as a dashed yellow line, so the user can see that the item goes on behind the
frame. The crop takes in a strip past a cut side. Look again is the way to see it whole.

**A dim interior: the lift.** A microwave lit by its lamp, or not lit at all, is dark beside
the kitchen. `exposure.levels_of` measures black and white points (1st and 99th percentile)
and a gamma that brings the median to 0.42. The stretch is at most 3x (more amplifies sensor
noise) and gamma is at least 0.5. `Lift` applies them as a LUT to the shown image only (z just
above the image), so the bands, boxes, labels and dial keep their colours. While the camera
moves the levels come from the whole image. Once the cavity is found they come from the cavity's
mask (2 px inside its edge), and the image outside the cavity is shaded toward the backdrop so a
lit room does not blow out.

![The dim cavity as seen, lifted on the whole image, lifted on the cavity](out/lift.png)

`LevelsFollow` eases between measurements (0.1 s) and takes a new one only when its curve
differs by more than 3 grey levels on average: levels that track every frame make the image
pulse and blow up GIF and stream sizes. The snippet measures at most every 0.2 s.

## Event flow

```text
execute(look_inside_microwave, {may_be_hot})
  base.enter (SHARED)                                    fails -> EngineError base_unavailable
  loop:
    go_to_joint_config(TAKE_HOME_JOINTS)                 Phase.hold_still(exits=())
    SAM 3 Detect on the newest wrist frame (pool)        Phase.hold_still: stick held -> exit
    Choice(items, opening=cavity box), Lift region = cavity Shape
    _choose:                                             Phase.press("Grab", steps) / press("Look again")
      stick step -> choice.step;  stick exit -> exit
      tap (overlay stream) -> choice.tap_at (tab, item, or off)
      panel_for -> ui.send(sentence, buttons, style) only on a change
      Grab -> grab;  Look again -> loop;  Exit -> exit;  Stop -> cancel
  grab: take_out(item, StageTimer)                       Checklist; Phase.hold_still(exits=())
        -> {"result": "taken_out", "item", "instance_id"}
  exit: back_out, go_to_preset("home"), Phase.let_go until Event("centred"), hand back (R5)
  finally: base.exit (IDLE unless handed back), feed stopped
```

The base leaving SHARED at any point raises `EngineError("base_lost")`: the arm holds, the base
goes IDLE and is never ENABLEd. A Detect that fails raises `EngineError("refused", ...,
recoverable=True)`, as `microwave_grab` does when it finds nothing.

## Pitfalls

- **Measure levels on the cavity, not the frame.** Whole-image levels are set by the bright room
  and the microwave's body; the interior stays dark (the middle tile above). Measure inside the
  mask, a few px in from its edge: the edge mixes in the bright frame.
- **Smooth backgrounds band when lifted.** A 3x stretch turns an 8-bit gradient into visible
  steps, and lifts sensor noise with it. Dithering hides the steps but doubles a GIF's size.
  Keep `MAX_GAIN` at 3 and check the result on a real camera image.
- **The lift with a region costs about 3.5 ms a frame** (mask and blend at 720: 4.6 ms against
  1.2 ms for the whole image, median, on an M-series Mac). `levels_of` is 0.2 ms; measure it
  at a few Hz, not every frame.
- **A cut item may be the wrong grasp.** The box ends at the frame; the mask's centroid and
  `take_out`'s fitted mouth are biased toward the visible part. Look again before Grab.
- **Re-send the panel only when it changes.** An open RammpUI panel re-sent every loop flashes.
- **The stick is not the selector during moves.** Every move uses `exits=()`; Stop is on the
  panel. A held exit is armed only after the stick has been let go once in the new phase.

## Not verified

- No robot run, no RammpUI run: this is the offline preview and a reference snippet.
- SAM 3 with `"inside of microwave"` and the item prompts on the wrist camera, looking in from
  `take_home_joints`. `microwave_grab` uses the cavity prompt but its masks were not seen here.
- `take_out` on dev picks SAM 3's best mask itself; the snippet assumes a version that takes the
  chosen item as its target. `back_out` and the Look again re-aim toward a cut item (a sideways
  peek, as PR #146 shifts the view to follow the mouth) are elided: Look again repeats the same
  pose.
- How RammpUI shows `style="warning"`; whether the panel puts the sentence near Grab.
- Heat: `may_be_hot` is a parameter, not a measurement. Steam in front of the camera (the
  stills draw some) was not tested against detection.
- The turntable's stopping angle, a door that is only partly open, and glare from the lamp.
- The lift's numbers (target 0.42, 3x, gamma 0.5) were tuned on the stand-in scene only.

## API added

`ramms_ui_tools.exposure` (new):

- `Levels(black, white, gamma)`: a tone curve; `lut()`, `apply(image)`, `mix(other, a)`.
- `levels_of(image, region=None, bgr=False, ...)`: the levels that lift a region (a `taps.Shape`,
  a 2D mask or a box) to `TARGET`, within `MAX_GAIN` and `MIN_GAMMA`.
- `lut_distance(a, b)`: mean absolute difference of two curves, in grey levels.
- `LevelsFollow(tau, deadband)`: `at(levels, now, key=None)` eases toward new levels and ignores
  changes under the deadband.
- `Lift(levels, region=None, outside=OUTSIDE)`: a layer that applies the curve to the shown image
  only, inside `region` when given, shading the rest.

`ramms_ui_tools.peer` (new):

- `Found(box, label, mask=None, key="")`: one item seen inside.
- `cut_sides(box, opening, margin=6)`: which sides the opening or the image cuts.
- `Choice(items, size, opening=...)`: selection, `step`, `steps()`, `tap`, `tap_at(layout, xy,
  ...)` (tab or item), `cut()`, `crop_target()`, `layers(now)`.
- `edge_tabs(layout, items, selected)` and the `EdgeTabs` layer: tappable tabs for items out of
  view.
- `CutMarks(box, sides)`: a layer, the selected box's edges continued past a cut side.
- `title_for(choice)`, `panel_for(choice, hot) -> (sentence, style)`: the title band and the
  panel's words.

No change to existing modules.

## Files

- `preview.py`: one simulated session through `Feed`, `GuideModel`, `Choice` and `Lift` with a
  fake clock, a scripted stick and scripted taps, into `out/`: `session.gif` (to Grab, 6 fps,
  half size), `take_out.gif` (from Grab), `exit.gif` (nothing inside, hold to exit, let go,
  driving), `states.png`, `lift.png`, `microwave_peer.png` (720 x 720). `--process` draws in a
  worker process.
- `engine_snippet.py`: a reference `execute()` with the wrist camera, SAM 3 on a pool thread,
  the choice loop, the take-out checklist and the hand-back. It needs the RAMMP stack and is not
  imported by the tests.

```bash
uv run --python 3.10 --with-editable . python examples/06_microwave_peer/preview.py --process
```

Prior art: `microwave_grab` (`take_home_joints`, the cavity prompt, `take_out`'s brim pinch),
`fridge_peering_mode`'s shelf view (`SharedBase`, the stick as a selector, R4 and R5) and
example 05's guides. Colours follow the [style guide](../../docs/STYLE_GUIDE.md): yellow only for
the selected item (its box, its tab, its cut marks), the scan line and a hold to exit.
