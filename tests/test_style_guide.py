"""tools/render_style_guide.py still runs (into a temporary directory, not over docs/img/) and its
images stay small."""

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_style_guide_images_render(tmp_path):
    script = ROOT / "tools" / "render_style_guide.py"
    subprocess.run([sys.executable, str(script), "--out", str(tmp_path)], check=True, timeout=120)
    for name in ("palette", "components", "do_dont", "fonts"):
        size = (tmp_path / f"{name}.png").stat().st_size
        assert 10_000 < size < 300_000, (name, size)


def test_the_guide_links_its_images():
    guide = (ROOT / "docs" / "STYLE_GUIDE.md").read_text()
    for name in ("palette", "components", "do_dont", "fonts"):
        assert f"img/{name}.png" in guide
        assert (ROOT / "docs" / "img" / f"{name}.png").is_file()


def test_the_showcase_renders(tmp_path):
    script = ROOT / "tools" / "render_showcase.py"
    subprocess.run([sys.executable, str(script), "--out", str(tmp_path)], check=True, timeout=120)
    readme = (ROOT / "README.md").read_text()
    for name in ("showcase.png", "showcase_tasks.png", "showcase_more.png"):
        size = (tmp_path / name).stat().st_size
        assert 30_000 < size < 300_000, (name, size)
        assert f"docs/img/{name}" in readme
