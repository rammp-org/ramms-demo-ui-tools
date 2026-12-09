"""Example 13's run-throughs as numbered frames for the touchscreen test on RammpUI (abra):
for each design (floorbox: the scene camera's box on the floor, the microwave's ending in the
wrist camera's ghost; zone, gauges: the wrist camera's alternatives) and appliance, a directory
`<design>_<appliance>/` of 720 x 720 frames
`NNNN.png` and, beside each, `NNNN.panel.json` ({"message": str, "buttons": [str]}: what the
engine would send with RunUI.send for that frame). Meant to play at 4 fps (sim.FPS).

    uv run --python 3.10 --with-editable . python examples/13_placement_zone/abra_frames.py OUT
        [--design floorbox zone gauges] [--appliance fridge microwave]
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import kitchen  # noqa: E402
import sim  # noqa: E402

from ramms_ui_tools.lineup import ALL_DESIGNS, FLOORBOX  # noqa: E402
from ramms_ui_tools.preview import write_png  # noqa: E402


def write_frames(out: Path, design: str, app_name: str) -> Path:
    app = sim.APPLIANCES[app_name]
    d = out / f"{design}_{app_name}"
    d.mkdir(parents=True, exist_ok=True)
    for old in list(d.glob("*.png")) + list(d.glob("*.panel.json")):
        old.unlink()
    if design == FLOORBOX:
        place = kitchen.PLACES[app_name]
        frames = [(kitchen.frame_image(place, s), s.panel) for s in kitchen.run(place)]
    else:
        frames = [(sim.frame_image(app, f.view, f.q, design), f.panel) for f in sim.run(app)]
    for k, (img, panel_) in enumerate(frames):
        write_png(img, d / f"{k:04d}.png")
        panel = {"message": panel_[0], "buttons": list(panel_[1])}
        (d / f"{k:04d}.panel.json").write_text(json.dumps(panel) + "\n")
    return d


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("out", type=Path)
    ap.add_argument("--design", nargs="*", default=list(ALL_DESIGNS), choices=ALL_DESIGNS)
    ap.add_argument(
        "--appliance", nargs="*", default=list(sim.APPLIANCES), choices=list(sim.APPLIANCES)
    )
    args = ap.parse_args(argv)
    for design in args.design:
        for app_name in args.appliance:
            d = write_frames(args.out, design, app_name)
            n = len(list(d.glob("*.png")))
            print(f"{d}: {n} frames ({n / sim.FPS:.1f} s at {sim.FPS:g} fps)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
