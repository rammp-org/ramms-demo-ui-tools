"""The examples' previews still run (into a temporary directory, not over the committed ones)."""

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_example_00_preview_renders(tmp_path):
    script = ROOT / "examples" / "00_canvas" / "preview.py"
    subprocess.run([sys.executable, str(script), "--out", str(tmp_path)], check=True, timeout=120)
    assert (tmp_path / "canvas.gif").stat().st_size > 10_000
    assert (tmp_path / "canvas.png").stat().st_size > 10_000


def test_example_05_preview_renders(tmp_path):
    script = ROOT / "examples" / "05_control_guides" / "preview.py"
    subprocess.run([sys.executable, str(script), "--out", str(tmp_path)], check=True, timeout=120)
    for name in ("session.gif", "exit.gif", "states.png", "control_guides.png"):
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 300_000, (name, size)
