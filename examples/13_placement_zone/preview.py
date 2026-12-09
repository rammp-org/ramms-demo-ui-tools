"""Example 13, offline: where to park, from the success data. A simulated driver lines the chair
up with a drawn fridge and microwave, seen by the wrist camera at the view pose, guided by the
region the kitchen placement grids give (data/*.json), in both proposed designs, into
examples/13_placement_zone/out/:

    fridge.gif          the fridge run, design A "zone" (left) and B "gauges" (right), 4 fps,
                        half size: looking, drive forward, lined up (not centred), press
    microwave.gif       the microwave: no spot for all five tasks (the close plans nowhere), the
                        rest offered, then lining up to a zone 2 cm deep
    states_zone.png     design A at six states (300 px each): far, near, an insensitive axis
                        ignored, inside but not centred ("Lined up"), the microwave near, no zone
    states_gauges.png   the same six in design B
    zone.png, gauges.png  one full-size (720 x 720) frame of each: the insensitive axis state

    uv run --python 3.10 --with-editable . python examples/13_placement_zone/preview.py [--out DIR]

No ROS. It prints the zone numbers and each run's panel sentences.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import sim  # noqa: E402  (the example's own module, beside this file)

from ramms_ui_tools.placement import describe  # noqa: E402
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


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)
    made = []
    for design in ("zone", "gauges"):
        fr = state_frames(design)
        made.append(write_png(sheet(list(fr.values())), args.out / f"states_{design}.png"))
        made.append(write_png(fr["insensitive"], args.out / f"{design}.png"))
    for app_name in ("fridge", "microwave"):
        gif, frames = run_gif(app_name, args.out / f"{app_name}.gif")
        made.append(gif)
        said = None
        print(f"{app_name}: {len(frames)} frames ({len(frames) / sim.FPS:.1f} s)")
        for f in frames:
            if f.panel != said:
                said = f.panel
                print(f"  {f.t:5.2f}  {f.panel[0]}  {f.panel[1]}")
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
    for p in made:
        print(f"{p}  {p.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
