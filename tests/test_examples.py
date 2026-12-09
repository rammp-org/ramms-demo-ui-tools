"""The examples' previews still run (into a temporary directory, not over the committed ones)."""

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_example_00_preview_renders(tmp_path):
    script = ROOT / "examples" / "00_canvas" / "preview.py"
    subprocess.run([sys.executable, str(script), "--out", str(tmp_path)], check=True, timeout=120)
    assert (tmp_path / "canvas.gif").stat().st_size > 10_000
    assert (tmp_path / "canvas.png").stat().st_size > 10_000


def test_example_04_preview_renders(tmp_path):
    script = ROOT / "examples" / "04_bounding_boxes" / "preview.py"
    out = subprocess.run(
        [sys.executable, str(script), "--out", str(tmp_path)],
        check=True,
        timeout=120,
        capture_output=True,
        text=True,
    )
    assert "0 after" in out.stdout  # the crowded scene: no label pair overlaps
    for name in ("moving.gif", "latency.gif", "before_after.gif", "boxes.png", "crowded.png"):
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 320_000, (name, size)


def test_example_05_preview_renders(tmp_path):
    script = ROOT / "examples" / "05_control_guides" / "preview.py"
    subprocess.run([sys.executable, str(script), "--out", str(tmp_path)], check=True, timeout=120)
    for name in ("session.gif", "exit.gif", "states.png", "control_guides.png"):
        size = (tmp_path / name).stat().st_size
        assert 10_000 < size < 300_000, (name, size)


# ---------------------------------------------------------------- every example, the images

EXAMPLES = sorted(p.parent.name for p in (ROOT / "examples").glob("*/preview.py"))


def test_every_examples_preview_is_run_by_a_test():
    """00, 04 and 05 run above; the others in their module's tests (test_taps for 01 and 02,
    test_progress 03, test_peer 06, test_transfer 07 and 08, test_place 09, test_parking 10)."""
    tests = "\n".join(p.read_text() for p in (ROOT / "tests").glob("test_*.py"))
    assert len(EXAMPLES) == 11, EXAMPLES
    missing = [name for name in EXAMPLES if f'"{name}"' not in tests]
    assert not missing, missing


def test_committed_images_are_small():
    files = [*(ROOT / "examples").glob("*/out/*"), *(ROOT / "docs" / "img").glob("*")]
    files = [f for f in files if f.suffix in (".png", ".gif")]
    assert len(files) > 40
    big = [(f.relative_to(ROOT).as_posix(), f.stat().st_size) for f in files]
    assert not [b for b in big if b[1] > 300_000], big


def test_every_image_a_readme_shows_exists():
    docs = [
        ROOT / "README.md",
        *(ROOT / "docs").glob("*.md"),
        *(ROOT / "examples").glob("*/README.md"),
    ]
    missing = []
    for doc in docs:
        for target in re.findall(r"!\[[^\]]*\]\(([^)\s]+)\)", doc.read_text()):
            if not (doc.parent / target).is_file():
                missing.append((doc.relative_to(ROOT).as_posix(), target))
    assert not missing, missing
