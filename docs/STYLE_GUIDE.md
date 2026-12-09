# Style guide: engine frames on the RammpUI overlay feed

Every engine that draws its own frame on RammpUI's camera overlay follows these rules, so the
user sees one UI, not one per team. The look is the fridge shelf view's feed (styled from the
live RammpUI on 2026-12-08), checked against RammpUI's source.

- Draw with `ramms_ui_tools` and the `style.ROLE_*` names, never raw colours.
- All sizes are px of a 720 px square frame (`render(..., aspect=1.0, height=720)`).
- The images here are drawn by the package's own renderer (`tools/render_style_guide.py`). If
  the code changes, rerun it and the guide changes with it.

Contents: [Rules in one screen](#rules-in-one-screen) · [Colour](#colour) · [Yellow](#yellow-means-one-thing) ·
[Text](#text) · [Font](#font) · [Layout](#the-frame) · [Components](#components) ·
[Do and don't](#do-and-dont) · [Motion](#motion) · [Wording](#wording) ·
[Accessibility](#accessibility) · [Sources](#sources-and-what-was-not-adopted)

## Rules in one screen

1. **Yellow marks the one thing the user's input acts on**: the selected item, or a hold they are
   doing. Nothing else is yellow.
2. **Blue is for things the user could choose.** Status colours only mean status, and always
   sit beside a word.
3. **Text is at least 28 px** at 720, white on slate or blue, dark on yellow. No other pairs.
4. **The frame is square**: a 78 px title band, the camera, a 78 px info band.
5. **Few words in the feed** (`< > item`, `hold at an end to exit`). Sentences go in the panel
   (`RunUI.send`), which also holds every button.
6. **Keep it moving**: 24 Hz, no blinking, never a frozen image that looks live.

## Colour

![Every token: swatch, hex, token, role, source, and the text that goes on it with its contrast](img/palette.png)

Use a role; the token behind it may change.

| Role                  | Token            | Hex       | Use                                                        |
| --------------------- | ---------------- | --------- | ---------------------------------------------------------- |
| `ROLE_SURFACE`        | `BAND`           | `#49546E` | title and info bands, message pills                        |
| `ROLE_BACKDROP`       | `LETTERBOX`      | `#2E3445` | behind the image where it doesn't fill the area            |
| `ROLE_TEXT`           | `WHITE`          | `#FFFFFF` | text on slate, letterbox, blue, `DANGER`                   |
| `ROLE_TEXT_SECONDARY` | `TEXT_SECONDARY` | `#B7C0D6` | quieter text, on the letterbox only                        |
| `ROLE_TEXT_ON_ACCENT` | `DARK_TEXT`      | `#303748` | text on yellow (and on `SUCCESS`, `WARNING`)               |
| `ROLE_ITEM`           | `ITEM_BLUE`      | `#4B6AB3` | something the user could choose: boxes, their pills        |
| `ROLE_SELECTED`       | `ACCENT_YELLOW`  | `#F4B231` | the one selected item                                      |
| `ROLE_EXIT`           | `ACCENT_YELLOW`  | `#F4B231` | the fill of a hold-to-exit countdown, while held           |
| `ROLE_PROGRESS`       | `ACCENT_HOVER`   | `#6080CC` | a progress bar's fill: the system working                  |
| `ROLE_PROGRESS_TRACK` | `LETTERBOX`      | `#2E3445` | its track                                                  |
| `ROLE_SCAN`           | `SCAN_GOLD`      | `#FFC23D` | the scanning line, only while nothing is selectable        |
| `ROLE_DANGER`         | `DANGER`         | `#C83C3C` | a red fill with white text (rare in a feed; see below)     |

All tokens and where each comes from (the code comments in `src/ramms_ui_tools/style.py` say the
same):

| Token            | Hex       | Source                                                                    |
| ---------------- | --------- | ------------------------------------------------------------------------- |
| `BAND`           | `#49546E` | sampled from the live RammpUI (fridge feed)                               |
| `LETTERBOX`      | `#2E3445` | sampled                                                                   |
| `ITEM_BLUE`      | `#4B6AB3` | sampled; the same as `RammsSettingsTheme.h` `Accent()` (RAMMS_Button)     |
| `ACCENT_YELLOW`  | `#F4B231` | sampled                                                                   |
| `DARK_TEXT`      | `#303748` | sampled                                                                   |
| `WHITE`          | `#FFFFFF` | sampled; `RammsSettingsTheme.h` `TextPrimary()`                           |
| `SCAN_GOLD`      | `#FFC23D` | the fridge feed's scan line                                               |
| `ACCENT_HOVER`   | `#6080CC` | `RammsSettingsTheme.h` `AccentHover()`                                    |
| `ACCENT_PRESSED` | `#3E5998` | `RammsSettingsTheme.h` `AccentPressed()`                                  |
| `TEXT_SECONDARY` | `#B7C0D6` | `RammsSettingsTheme.h` `TextSecondary()`                                  |
| `TEXT_MUTED`     | `#8C96B0` | `RammsSettingsTheme.h` `TextMuted()` (not for text in a feed: 2.6:1 on `BAND`) |
| `PANEL_NAVY`     | `#2E3959` | `RammsSettingsTheme.h` `CardTint()` (linear) as sRGB; the panel beside the feed |
| `SUCCESS` (`ACTIVE`) | `#4CC278` | `RammsSettingsTheme.h` `StatusActive()`                               |
| `WARNING` (`IDLE`)   | `#E8B240` | `RammsSettingsTheme.h` `StatusIdle()`                                 |
| `ERROR`          | `#EB5757` | `RammsSettingsTheme.h` `StatusError()`                                    |
| `OFF`            | `#76809A` | `RammsSettingsTheme.h` `StatusOff()`                                      |
| `DANGER`         | `#C83C3C` | `RammsSettingsTheme.h` `Danger()` (RammpUI's Quit button)                 |

RammpUI paths are in the `ramms-ui` repo under `Source/RammsUI/Private/UI/`.

### Status colours

`SUCCESS`, `WARNING`, `ERROR`, `OFF` mean state and nothing else, as RammpUI's Connections rows
use them: a dot, always beside words that say the same.

- **In the feed, a status is a dot and a word** in a band (`● No depth`), or words in the
  message pill. Never a status-coloured box, fill or outline on the image.
- **`WARNING` is the same colour as the selection** (`#E8B240` vs `#F4B231`: 1.04:1). Never put
  it in the image area. A warning the user must read belongs in the panel
  (`RunUI.notice(..., style="warning")`).
- **`ERROR` is a dot, not a fill**: white on it is 3.5:1. For a red fill with white text use
  `DANGER` (5.0:1). Red buttons (Stop, Quit) are RammpUI's, in the panel; a feed has no buttons.

## Yellow means one thing

Yellow marks **the thing the user's input acts on now**. At any moment there is one:

| Yellow                                | When                                                    |
| ------------------------------------- | ------------------------------------------------------- |
| the selected box and its pill         | the user is choosing (`Box(..., selected=True)`)        |
| the countdown's fill in the info band | the user is holding to exit or confirm (`Countdown`)    |
| the scan line (`SCAN_GOLD`), and its sparkles if on | scanning, while there is nothing to select |

- One selected box per frame. If two things look selectable, neither is selected.
- Not yellow: titles, hints, progress bars, warnings, decoration, a "new" highlight.
- During a hold, the selected box stays yellow: the hold acts on that selection (exit from it,
  or grab it). That is the one time two yellows share the frame.
- Blue (`ROLE_ITEM`) is everything else the user could pick. Slate is chrome. The camera image
  supplies every other colour, so keep the overlay's palette this small.

RammpUI draws its selected object amber too (`SelectedColour` `#FFCE40`, see
[Sources](#sources-and-what-was-not-adopted)), so a selection looks the same in the 3D view and in
the feed.

## Text

| Text                     | px at 720 | Colour on background                | `style` name          |
| ------------------------ | --------- | ----------------------------------- | --------------------- |
| title                    | 40        | white on `BAND`                     | `TEXT_TITLE`          |
| countdown words          | 36        | white on `BAND`, dark on the fill   | `TEXT_COUNTDOWN`      |
| hints                    | 34        | white on `BAND`                     | `TEXT_HINT`           |
| message pill             | 32        | white on `BAND`                     | `TEXT_MESSAGE`        |
| selected label pill      | 32        | `DARK_TEXT` on yellow               | `TEXT_LABEL_SELECTED` |
| label pill               | 28        | white on `ITEM_BLUE`                | `TEXT_LABEL`          |
| **minimum**              | **28**    |                                     | `TEXT_MIN`            |

**Why 28 px.** The user sits about 60 cm from the screen. ISO 9241-303 asks for capitals of at
least 16 arcmin, 20 to 22 preferred. RammpUI shows the frame in a square panel 980 px wide on a
1080 x 1920 portrait screen. The screen's physical size isn't in any source we found, so here are
three (Lexend's capitals are 0.70 of the font size, as are Quicksand's):

| Screen (1080 x 1920) | Frame side | 28 px capital   | 34 px capital   | 16' needs | 22' needs |
| -------------------- | ---------- | --------------- | --------------- | --------- | --------- |
| 10.1 inch            | 114 mm     | 3.2 mm, 18'     | 3.8 mm, 22'     | 25 px     | 34 px     |
| 13.3 inch            | 150 mm     | 4.1 mm, 24'     | 5.0 mm, 29'     | 19 px     | 26 px     |
| 15.6 inch            | 176 mm     | 4.9 mm, 28'     | 5.9 mm, 34'     | 16 px     | 22 px     |

So 28 px is readable on any of them, and 34 px (the hints) is the preferred size even on a 10 inch
screen. The user may have low vision and the chair moves: don't go below 28 for anything the user
reads. Measure the panel on the real screen and redo this table before a demo depends on it.

- `render()` shrinks hints and titles to fit. If they shrink below 28 px, the words are too many:
  cut words, don't accept the shrink.
- Labels are the class name, lower case, as SAM 3 gives it (`food container`).
- One line per text. No paragraphs in the frame.

## Font

![The same frame in Lexend SemiBold (the default) and in Quicksand Bold, and the three sizes](img/fonts.png)

| | Lexend SemiBold | Quicksand Bold |
| --- | --- | --- |
| Used by | RammpUI's HUD (`RammsSettingsTheme.h` `Lexend()`, `RichTextDataTable_Default`); **the default** | the fridge feed as first built |
| Look | plainer, letter shapes made for reading ease | rounded geometric, matches the round pills |
| Width | 364 px for `hold at an end to exit` at 34 px (3% wider: long hints shrink sooner) | 352 px |
| Licence | SIL OFL 1.1, `fonts/OFL-Lexend.txt` ([googlefonts/lexend](https://github.com/googlefonts/lexend) `fonts/lexend/ttf`, 7894f02) | SIL OFL 1.1, `fonts/OFL.txt` |

Both are bundled. Lexend is the default (the owner's decision, 2026-12-08), so the feed reads as
part of RammpUI's HUD. Every example and image here is drawn in it, and all their text still fits
at 28 px or more. Quicksand stays selectable:

```python
from ramms_ui_tools import style

style.set_font("quicksand")  # before make_renderer(): a worker started later draws in it too
```

or `RAMMS_UI_FONT=quicksand` in the engine's environment. A worker already running keeps its font.
All engines on a robot must use the same one: this is the owner's choice, made once.

## The frame

```text
 0 ┌────────────────────────────────┐
   │ Title band (78 px, BAND)       │  where the user is or what to do: "Top shelf", "Row 1 of 2"
78 ├────────────────────────────────┤
   │                                │  the camera, letterboxed in LETTERBOX
   │ Image area (564 px)            │  boxes and label pills, the message pill (top centre),
   │                                │  the scan line
642├────────────────────────────────┤
   │ Info band (78 px, BAND)        │  one of: hints, a countdown, a progress bar, a message
720└────────────────────────────────┘
   720 px square (aspect=1.0, height=720)
```

- The frame is square: RammpUI's camera panel is.
- Buttons are never in the frame: they go in RammpUI's panel (`RunUI.send(message, buttons)`).
- The info band shows one thing at a time. A countdown replaces the hints while it runs.
- A small tag at the right of the title band (a layer) is fine for a camera name or a status
  dot with its word; keep the title short enough for both.
- Taps on the feed arrive in frame pixels; anything the user taps should be at least 64 px at 720
  (10 mm on a 10 inch screen, 13 mm on a 13 inch one).

## Components

![The core components, each drawn by render(), and the control guide: the owner chip and the stick dial](img/components.png)

| Component        | How                                                   | Rules                                                                  |
| ---------------- | ----------------------------------------------------- | ---------------------------------------------------------------------- |
| Bands            | `Overlay(title_band=78, info_band=78)`                | `BAND`, full width, square corners. 0 removes one; keep both normally. |
| Label pill       | `Box(xyxy, label, selected)`, `canvas.pill`           | round ends, padding 14 x 5; above the box, or inside its top; never off the image |
| Box              | `Box(...)`                                            | radius 10, 4 px blue; selected 6 px yellow and drawn on top            |
| Hints and arrows | `Overlay(hints=("< > item", "^ v row", ...))`         | `<` `>` `^` `v` as separate words are drawn as triangles; 2 or 3 hints |
| Countdown        | `Overlay(countdown=Countdown(fraction, "Hold > to exit"))` | fills yellow from the left with the hold; its words go dark where filled |
| Scan line        | `Overlay(scanning=phase, scan_text="Looking at the shelf")` | only while nothing is selectable; one sweep per 1.5 s (`SCAN_PERIOD_S` in the fridge feed)       |
| Scan sparkles    | `Overlay(scanning=phase, scan_sparkles=True)` (example 11) | optional, with the scan line only: the outlines the line passes glow `ROLE_SCAN` and shed a few glints that fade within 0.4 s; never with a selected box or a countdown (render() drops them); `ScanSparkles(reduced_motion=True)` for a still glow, no particles |
| Message pill     | `Overlay(message="Hold still")`                       | `BAND` pill at the top of the image; in the info band when there are no hints |
| Progress bar     | a layer above `Z_BANDS` (docs/api.md, example 03)     | `ROLE_PROGRESS` on `ROLE_PROGRESS_TRACK`, 16 px tall, a word before it |
| Checklist        | `progress.Checklist` (example 03)                     | backdrop card; done a tick, running a spinner (both `ROLE_PROGRESS`), white text for the running step; never yellow |
| Leader line      | drawn by `Boxes` when a label is set away from its box | the label's colour, a dark edge, a dot on the box; under every label   |
| Owner chip       | `guides.OwnerChip` (example 05)                       | right of the title band, icon + words at 28 px; arm blue, driving outlined, nobody dim, e-stop `ROLE_DANGER`; never yellow |
| Stick dial       | `guides.StickDial` (example 05)                       | a small gate and each meaning once beside it (`◀▶ item`, `▲▼ exit`; one meaning: just its word), on a slate card about 240 x 104 in the corner hiding fewest boxes and masks; labels keep clear of it; words 28 px; yellow only on a held exit |

RammpUI's own panels use large radii (card 44, section 28, control 22 Slate units,
`RammsSettingsTheme.h`). The feed's pills are fully round, so they match without copying those.

## Do and don't

![Side-by-side frames: do on the left of each pair, don't on the right](img/do_dont.png)

| Do                                                          | Don't                                                       |
| ----------------------------------------------------------- | ----------------------------------------------------------- |
| one yellow thing, the selected item                         | two selected boxes, a yellow title                          |
| `DARK_TEXT` on yellow (6.4:1)                               | white on yellow (1.9:1)                                     |
| 2 or 3 short hints in the band; the sentence in the panel   | the panel's sentence in the band, shrunk to 15 px            |
| let `render()` place labels: it keeps them on the image     | draw a pill at a fixed position, off the image or on a band |
| a status dot with its word                                  | a red dot alone                                             |
| progress in `ROLE_PROGRESS` (blue)                          | progress in yellow: it reads as a selection                 |

## Motion

- **24 Hz feed** (`ros.overlay_feed(ctx, hz=24.0)`). Draw in a worker process
  (`make_renderer(process=True)`) so the engine's other threads never stall it
  ([performance.md](performance.md)).
- **Anything that moves by itself is a function of time** (`feed.set_overlay(fn)`), with time in
  the Overlay's fields: a scan phase, a countdown fraction, a pan.
- **Ease.** The pan eases over 0.25 s (sine in-out, `pan.CropTween`), or follows with a deadband
  (`pan.CropFollow`). RammpUI's own panels ease out over 0.18 s (`RammsSettingsTheme.h`
  `AnimSeconds`). Nothing in the frame takes longer than about 0.3 s to settle.
- **The selection jumps; the camera eases.** Yellow moves to the new item at once, the pan follows.
- **Scan sparkles twinkle, they don't flash.** Each glint lives 0.15 to 0.4 s (at a 1.5 s
  sweep) and twinkles about 1.5 times a second: a bright point a few px wide with thin rays to
  about 15 px. They are sparse (at most 160 at once; 10 to 40 on the drawn scenes) and all
  behind the line. For a user who should not see moving particles, pass
  `ScanSparkles(reduced_motion=True)`: the outlines glow, still, while the line sweeps.
- **No flicker.** Nothing blinks or flashes (and never faster than 3 per second: WCAG 2.3.1).
  Boxes don't appear and vanish frame to frame: hold a detection until it is clearly gone.
  Hints don't change while the user is mid-gesture.
- **Never freeze.** `set_source` and `set_overlay` only store a reference, so a slow callback can't
  stop the feed. When the engine is busy (planning, moving), say so in the frame (a message or a
  progress bar) rather than showing a still image. If the camera stops, say so
  (`Camera paused`) rather than leave its last frame looking live.

## Wording

| Where                       | What                                          | Example                                                    |
| --------------------------- | --------------------------------------------- | ---------------------------------------------------------- |
| title band                  | where the user is, or what to do; 1 to 4 words | `Top shelf`, `Row 1 of 2`, `Pick an item`                  |
| hints                       | input, then verb or noun; 2 to 5 words each   | `< > item`, `^ v row`, `hold at an end to exit`            |
| message pill                | a state, 1 to 4 words                         | `Hold still`, `Going home`, `Nothing to grab`              |
| label                       | the object's name, lower case                 | `food container`, `can`                                    |
| RammpUI panel (`RunUI.send`) | full sentences with a full stop; name the buttons | `Choose an item with the joystick, then press Grab. Hold the joystick at an end to exit.` |

- Use the user's words: item, shelf, row, grab, home. Not detection, instance, mask, bbox, pose,
  planner, IK.
- Verbs for what the user does (`hold`, `press`, `let go`); states for what the robot does
  (`Going home`, `Planning`).
- The feed and the panel say the same thing: the feed in a few words, the panel in a sentence.
  The panel's button names (`Grab`, `Exit`, `Stop`) are the words the hints and sentences use.
- Sentence case. No exclamation marks, no "please", no error codes on screen (log them).

## Accessibility

**Contrast** (WCAG 2; `style.contrast(a, b)`; the tests check every pair below):

| Text on background                  | Ratio  | Use it for                                |
| ----------------------------------- | ------ | ----------------------------------------- |
| `WHITE` on `LETTERBOX`              | 12.4   | text on the backdrop                      |
| `WHITE` on `PANEL_NAVY`             | 11.4   | (RammpUI's panel)                         |
| `WHITE` on `BAND`                   | 7.6    | titles, hints, messages                   |
| `TEXT_SECONDARY` on `LETTERBOX`     | 6.8    | quieter text on the backdrop              |
| `WHITE` on `ACCENT_PRESSED`         | 6.8    |                                           |
| `DARK_TEXT` on `ACCENT_YELLOW`      | 6.4    | the selected pill, a countdown's fill     |
| `TEXT_SECONDARY` on `PANEL_NAVY`    | 6.3    |                                           |
| `DARK_TEXT` on `WARNING`            | 6.2    |                                           |
| `DARK_TEXT` on `SUCCESS`            | 5.3    |                                           |
| `WHITE` on `ITEM_BLUE`              | 5.2    | label pills                               |
| `WHITE` on `DANGER`                 | 5.0    | a red fill                                |

**Under 4.5:1: never text on these** (`style.NOT_TEXT_PAIRS`):

| Pair                             | Ratio | Instead                                        |
| -------------------------------- | ----- | ---------------------------------------------- |
| `TEXT_SECONDARY` on `BAND`       | 4.15  | `WHITE` on the band                            |
| `TEXT_MUTED` on `LETTERBOX`      | 4.20  | `TEXT_SECONDARY`                               |
| `WHITE` on `OFF`                 | 3.94  | `OFF` is a dot only                            |
| `WHITE` on `ACCENT_HOVER`        | 3.85  | `ACCENT_PRESSED` or `ITEM_BLUE` under text     |
| `WHITE` on `ERROR`               | 3.48  | `DANGER`                                       |
| `TEXT_MUTED` on `BAND`           | 2.56  | `WHITE`                                        |
| `WHITE` on `SUCCESS`             | 2.26  | `DARK_TEXT`                                    |
| `WHITE` on `ACCENT_YELLOW`       | 1.87  | `DARK_TEXT`                                    |

**Marks** (WCAG 1.4.11 asks 3:1 for a mark that carries meaning):

| Mark on background               | Ratio | Note                                                         |
| -------------------------------- | ----- | ------------------------------------------------------------ |
| `ACCENT_YELLOW` on `LETTERBOX`   | 6.7   |                                                              |
| `ACCENT_YELLOW` on `BAND`        | 4.1   | the countdown's fill against the band                        |
| `WARNING` on `BAND`              | 3.9   |                                                              |
| `SUCCESS` on `BAND`              | 3.4   |                                                              |
| `ACCENT_HOVER` on `LETTERBOX`    | 3.2   | why progress is the lighter blue                             |
| `ITEM_BLUE` on `LETTERBOX`       | 2.4   | too low for a progress fill                                  |
| `ERROR` on `BAND`                | 2.2   | under 3:1: the word beside the dot carries the meaning       |
| `OFF` on `BAND`                  | 1.9   | under 3:1: the same                                          |

**Colour is never the only signal:**

- The selected box is also thicker (6 px vs 4) and its label larger (32 px vs 28).
- A status dot always has its word.
- A countdown has its words (`Hold > to exit`) as well as the fill.
- A hint names what the input does (`< > item`), not just an arrow.

Also: text at least 28 px ([Text](#text)), nothing flashing, tap targets at least 64 px, and
everything the feed says is also said in the panel, which RammpUI's own settings can enlarge.

## Sources and what was not adopted

RammpUI runs with no `URammsUIStyle` theme set; its HUD is styled by its own assets, and
`Source/RammsUI/Private/UI/RammsSettingsTheme.h` copies those values. That header is the source
for every RammpUI token above. Considered and not adopted:

| Value                                                                                          | Why not                                                                                           |
| ---------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------- |
| RammpUI's selected object, `SelectedColour` `#FFCE40` (`Public/RammsDetectionWorldMarkers.h`, `Public/UI/RammsDetectionMarker.h`), dark text on it (8.0:1) | The feed keeps the sampled `ACCENT_YELLOW` `#F4B231` (owner's direction: the fridge's colours). The two read as the same amber; `SelectedColour` is not in the feed. |
| RammpUI dims the other markers to 50% while one is selected (`UnselectedOpacity`)              | The fridge feed keeps them full blue so the user can see what else is there. An option for a busy scene. |
| RammpUI's 3D labels are upper case (`RammsDetectionWorldLabels.h` `bUppercaseLabels`)          | The feed's labels are lower case, as SAM 3 gives them.                                            |
| The Classic palette (`FRammsColorPalette` defaults in `Public/UI/RammsUIStyle.h`) and the Sim look (`Private/UI/RammsUIStyle.cpp` `ApplySimLook`: Primary `#0B6FA4`, Warning `#F2B93B`, Error `#C93A3A`, ...) | Neither is what RammpUI shows: it runs with no theme.                                             |
| The old provisional `WARNING` `#E88A2E` and `ERROR` `#D94A4A`                                  | Replaced by RammpUI's `StatusIdle` and `StatusError`.                                             |

Not confirmed from source (assets, not code):

- **The panel's navy**: `PANEL_NAVY` is `CardTint()`, the brush colour; the panel itself is drawn
  by the `MUI_Panel` gradient material.
- **RammpUI's progress bar colour**: `RAMMS_ProgressBar` is a Blueprint. `ROLE_PROGRESS` is
  chosen for contrast (3.2:1 on its track), not matched.
- **The HUD's Lexend weight**: `RichTextDataTable_Default` is an asset; the settings panel uses
  Lexend Regular for body text. SemiBold is bundled because it matches Quicksand Bold's stroke
  at feed sizes.
- **The touchscreen's physical size**: see [Text](#text).
