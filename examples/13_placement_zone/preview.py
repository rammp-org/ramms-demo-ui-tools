"""Example 13, offline: where to park, from the success data. A simulated driver parks the chair
at a drawn fridge and microwave, guided by the region the kitchen placement grids give
(data/*.json), into examples/13_placement_zone/out/:

The floor box (the main design: kitchen.py, gen_1_5's scene camera in example 10's kitchen)

    floorbox_fridge.gif     the whole approach, 4 fps, half size: looking, the roomy box on the
                            floor, the map carrying the last metre, parked off-centre, press
    floorbox_microwave.gif  no spot for all five tasks, the snug box for the other four, stop
                            within 30 cm, the arm to the view pose, the wrist camera's ghost
                            for the last centimetres, lined up
    states_floorbox.png     nine states (280 px each): the fridge's box and the microwave's from
                            far, the fridge near (the map), 9 cm right and 4 deg turned (the
                            fridge parked, the microwave told to correct), the hand-off, the
                            ghost, lined up, no zone
    floorbox.png            one full-size (720 x 720) frame: the fridge's box from 1.6 m

The wrist camera's designs (sim.py: at the view pose), the alternatives

    wrist_fridge.gif, wrist_microwave.gif  design A "zone" (left) and B "gauges" (right)
    states_zone.png, states_gauges.png     six states (300 px each): far, near, an insensitive
                            axis ignored, inside but not centred ("Lined up"), the microwave
                            near, no zone
    zone.png, gauges.png    one full-size frame of each: the insensitive axis state

    uv run --python 3.10 --with-editable . python examples/13_placement_zone/preview.py [--out DIR]

No ROS. It prints the zone numbers and each run's panel sentences.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import kitchen  # noqa: E402  (the example's own modules, beside this file)
import sim  # noqa: E402

from ramms_ui_tools.parking import Pose2D  # noqa: E402
from ramms_ui_tools.placement import RegionSpot, describe  # noqa: E402
from ramms_ui_tools.preview import write_gif, write_png  # noqa: E402
from ramms_ui_tools.style import PANEL_NAVY, ROLE_SELECTED, SUCCESS  # noqa: E402

OUT = Path(__file__).resolve().parent / "out"


def _mix(a, b, k):
    return tuple(int(round(x * (1 - k) + y * k)) for x, y in zip(a, b, strict=True))


# colours the GIF's palette must hold: the tick, and the zone's tint on the From above card
KEEP = (SUCCESS, _mix(PANEL_NAVY, ROLE_SELECTED, 0.35), _mix(PANEL_NAVY, SUCCESS, 0.35))

# The key states: (name, appliance, placement (x, y, yaw deg), tasks or None for the run's)
STATES = (
    ("far", "fridge", (1.12, -0.14, 9.0), None),
    ("near", "fridge", (0.97, -0.14, 9.0), None),
    ("insensitive", "fridge", (1.00, -0.24, -10.0), None),
    ("inside", "fridge", (0.80, -0.33, -7.0), None),
    ("precise", "microwave", (0.835, -0.215, 4.0), ("mw_open", "mw_grab", "mw_place", "mw_button")),
    ("no_zone", "microwave", (0.90, -0.20, 0.0), None),
)


DEG = math.pi / 180.0
# The floor box's still states: (name, place, base_link from the box's goal, tasks or None)
BOX_STATES = (
    ("fridge_far", "fridge", Pose2D(-2.0, 0.40, 0.15), None),
    ("microwave_far", "microwave", Pose2D(-2.0, 0.40, -0.10), kitchen.FOUR),
    ("fridge_near", "fridge", Pose2D(-0.45, 0.05, 0.05), None),
    ("fridge_9cm_4deg", "fridge", Pose2D(0.0, -0.09, 4 * DEG), None),
    ("microwave_9cm_4deg", "microwave", Pose2D(0.0, -0.09, 4 * DEG), kitchen.FOUR),
)


def box_sheet(micro_shots) -> tuple[np.ndarray, np.ndarray]:
    """The floor box's nine states (280 px tiles) and the 720 frame of the fridge from 1.6 m."""
    tiles = []
    for _, name, rel, tasks in BOX_STATES:
        place = kitchen.PLACES[name]
        tiles.append(kitchen.frame_image(place, kitchen.still(place, rel, tasks=tasks)))
    mw = kitchen.PLACES["microwave"]

    def first(state, after=0):
        return next(k for k, s in enumerate(micro_shots) if s.state == state and k >= after)

    hand = first("handoff")
    ghost = first("near", first("arm"))
    lined = first("parked", ghost) + 2
    for k in (hand, ghost, lined, first("no_zone")):
        tiles.append(kitchen.frame_image(mw, micro_shots[k]))
    fr = kitchen.PLACES["fridge"]
    big = kitchen.frame_image(fr, kitchen.still(fr, Pose2D(-1.6, 0.25, 0.12)))
    return sheet(tiles, side=280), big


def box_gif(place_name: str, path: Path) -> tuple[Path, list]:
    place = kitchen.PLACES[place_name]
    shots = kitchen.run(place)
    frames = [kitchen.frame_image(place, s) for s in shots]
    far = next(k for k, s in enumerate(shots) if s.state == "far") + 4
    parked = next(k for k, s in enumerate(shots) if s.state == "parked")
    pal = (far, parked)
    if any(s.wrist is not None for s in shots):
        pal += (next(k for k, s in enumerate(shots) if s.wrist is not None and s.state == "near"),)
    gif = write_gif(frames, path, fps=sim.FPS, scale=0.5, palette=pal, keep=KEEP)
    return gif, shots


def state_frames(design: str) -> dict:
    out = {}
    for name, app_name, q, tasks in STATES:
        app = sim.APPLIANCES[app_name]
        view, _ = sim.still(app, q, tasks=tasks)
        out[name] = sim.frame_image(app, view, q, design)
    return out


def sheet(frames, side=300) -> np.ndarray:
    tiles = [cv2.resize(f, (side, side), interpolation=cv2.INTER_AREA) for f in frames]
    rows = [np.hstack(tiles[i : i + 3]) for i in range(0, len(tiles), 3)]
    return np.vstack(rows)


def run_gif(app_name: str, path: Path) -> tuple[Path, list]:
    app = sim.APPLIANCES[app_name]
    frames = sim.run(app)
    pairs = []
    for f in frames:
        a = sim.frame_image(app, f.view, f.q, "zone")
        b = sim.frame_image(app, f.view, f.q, "gauges")
        pairs.append(np.hstack([a, b]))
    lined = next(k for k, f in enumerate(frames) if f.state == "parked")
    near = next(k for k, f in enumerate(frames) if f.state in ("near", "far"))
    gif = write_gif(pairs, path, fps=sim.FPS, scale=0.5, palette=(near, lined), keep=KEEP)
    return gif, frames


def _log(what, frames) -> None:
    said = None
    print(f"{what}: {len(frames)} frames ({len(frames) / sim.FPS:.1f} s)")
    for f in frames:
        if f.panel != said:
            said = f.panel
            print(f"  {f.t:5.2f}  {f.panel[0]}  {f.panel[1]}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)
    made = []
    micro = None
    for place_name in ("fridge", "microwave"):
        gif, shots = box_gif(place_name, args.out / f"floorbox_{place_name}.gif")
        made.append(gif)
        micro = shots
        _log(f"floor box, {place_name}", shots)
    states, big = box_sheet(micro)
    made.append(write_png(states, args.out / "states_floorbox.png"))
    made.append(write_png(big, args.out / "floorbox.png"))
    for design in ("zone", "gauges"):
        fr = state_frames(design)
        made.append(write_png(sheet(list(fr.values())), args.out / f"states_{design}.png"))
        made.append(write_png(fr["insensitive"], args.out / f"{design}.png"))
    for app_name in ("fridge", "microwave"):
        gif, frames = run_gif(app_name, args.out / f"wrist_{app_name}.gif")
        made.append(gif)
        _log(f"wrist camera, {app_name}", frames)
    for app_name, tasks in (
        ("fridge", None),
        ("microwave", None),
        ("microwave", ("mw_open", "mw_grab", "mw_place", "mw_button")),
    ):
        r = sim.region_for(sim.APPLIANCES[app_name], tasks)
        d = describe(r)
        if d.get("empty"):
            print(
                f"{app_name} {list(r.tasks)}: no zone; excluded by {d['excluded_by']}; "
                f"best partial {d['partial']} ({d['partial_cells']} cells)"
            )
            continue
        s, rng = d["slack_at_robust"], d["ranges"]
        cm = [v * 100 for v in (*s.ahead, *s.left)]
        print(
            f"{app_name} {list(r.tasks)}: {d['cells']} cells; robust "
            f"{np.round(d['robust'], 3)} (depth {d['robust_depth']}); slack there: "
            f"forward/back {cm[0]:+.1f}/{cm[1]:+.1f} cm, sideways {cm[2]:+.1f}/{cm[3]:+.1f} cm, "
            f"turn {s.yaw[0]:+.1f}/{s.yaw[1]:+.1f} deg"
        )
        print(
            f"  zone x {rng['x'][0]:.2f}..{rng['x'][1]:.2f}, y {rng['y'][0]:.2f}.."
            f"{rng['y'][1]:.2f}, yaw {rng['yaw'][0]:+.1f}..{rng['yaw'][1]:+.1f}; good "
            f"{d['good_fraction'] * 100:.0f}% of the feasible volume"
        )
        b = RegionSpot(r).box_footprint
        fp = r.chair.footprint
        print(
            f"  floor box {b.front - b.back:.3f} x {b.left - b.right:.3f} m (the chair "
            f"{fp.front - fp.back:.2f} x {fp.left - fp.right:.2f}): back {fp.back - b.back:.3f}, "
            f"front {b.front - fp.front:.3f}, right {fp.right - b.right:.3f}, left "
            f"{b.left - fp.left:.3f} m beyond the chair"
        )
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
