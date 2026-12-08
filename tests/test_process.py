"""ProcessRenderer: the same pixels as render() in-process, shared memory that grows, a clean close,
and the in-process fallback."""

from dataclasses import dataclass

import numpy as np
import pytest

from ramms_ui_tools import (
    Box,
    Countdown,
    InProcessRenderer,
    Overlay,
    ProcessRenderer,
    make_renderer,
    render,
)
from ramms_ui_tools.preview import stand_in


@dataclass(frozen=True)
class Diagonal:
    """A test layer, picklable: a line across the shown image."""

    rgb: tuple = (0, 255, 0)
    z: float = 26.0

    def draw(self, canvas, layout):
        import cv2

        x0, y0, x1, y1 = layout.shown
        cv2.line(canvas.img, (x0, y0), (x1 - 1, y1 - 1), canvas.c(self.rgb), canvas.px(3))


@dataclass(frozen=True)
class Broken:
    z: float = 25.0

    def draw(self, canvas, layout):
        raise ZeroDivisionError("a bug in a layer")


def overlays(boxes):
    sel = tuple(Box(b, label, i == 2) for i, (b, label) in enumerate(boxes))
    yield Overlay()
    yield Overlay(title="Title", boxes=sel, hints=("< > item", "^ v row", "hold to exit"))
    yield Overlay(scanning=0.37, scan_text="Looking", layers=(Diagonal(),))
    yield Overlay(boxes=sel, countdown=Countdown(0.6), message="A message", crop=(80, 60, 400, 260))
    yield Overlay(title_band=0, info_band=100, layers=(Diagonal((255, 0, 0)),), message="m")


@pytest.fixture(scope="module")
def worker():
    with ProcessRenderer(timeout_s=10.0) as r:
        assert r.alive, r.fallback_reason
        yield r


def test_the_worker_draws_the_same_pixels(worker):
    for bgr in (False, True):
        img, boxes = stand_in(640, 360, bgr=bgr)
        for ov in overlays(boxes):
            for kw in ({"aspect": 1.0, "height": 720}, {"aspect": 0.75, "height": 480}, {}):
                want = render(img, ov, bgr=bgr, **kw)
                got = worker.render(img, ov, bgr=bgr, **kw)
                assert got.shape == want.shape and np.array_equal(got, want)


def test_sources_of_other_sizes_and_grey_grow_the_buffers(worker):
    for shape in ((120, 160, 3), (720, 1280, 3), (480, 640), (1080, 1920, 3), (60, 80, 3)):
        img = np.random.default_rng(len(shape)).integers(0, 256, shape, dtype=np.uint8)
        ov = Overlay(title="T", boxes=(Box((5, 5, 50, 40), "x", True),))
        assert np.array_equal(
            worker.render(img, ov, bgr=True, aspect=1.0, height=720),
            render(img, ov, bgr=True, aspect=1.0, height=720),
        )
    assert worker.alive


def test_the_result_is_a_new_array_and_the_source_untouched(worker):
    img, _ = stand_in()
    before = img.copy()
    a = worker.render(img, Overlay(title="A"), bgr=False, aspect=1.0, height=720)
    b = worker.render(img, Overlay(title="B"), bgr=False, aspect=1.0, height=720)
    assert not np.array_equal(a, b)  # a is not overwritten by the next frame
    assert np.array_equal(img, before)


def test_a_layer_error_is_raised_and_the_worker_lives_on(worker):
    img, _ = stand_in()
    with pytest.raises(RuntimeError, match="a bug in a layer"):
        worker.render(img, Overlay(layers=(Broken(),)), bgr=False, aspect=1.0, height=720)
    assert worker.alive
    worker.render(img, Overlay(), bgr=False, aspect=1.0, height=720)


def test_an_unpicklable_overlay_is_the_callers_error(worker):
    class Local:  # not importable in the worker
        def draw(self, canvas, layout):
            pass

    img, _ = stand_in()
    with pytest.raises(Exception):  # noqa: B017 -- pickle's error type varies by version
        worker.render(img, Overlay(layers=(Local(),)), bgr=False, aspect=1.0, height=720)
    assert worker.alive


def test_non_uint8_is_refused(worker):
    with pytest.raises(ValueError):
        worker.render(np.zeros((10, 10, 3), np.float32), Overlay(), bgr=False)


def test_close_is_clean_and_twice_is_fine():
    r = ProcessRenderer(timeout_s=10.0)
    img, _ = stand_in()
    r.render(img, Overlay(), bgr=False, aspect=1.0, height=720)
    proc, src, out = r._proc, r._src, r._out
    r.close()
    r.close()
    assert not proc.is_alive() and not r.alive
    from multiprocessing import shared_memory

    for shm in (src, out):
        with pytest.raises(FileNotFoundError):
            shared_memory.SharedMemory(name=shm.name)


def test_a_dead_worker_falls_back_to_in_process():
    r = ProcessRenderer(timeout_s=10.0)
    img, _ = stand_in()
    r._proc.kill()
    r._proc.join()
    ov = Overlay(title="after")
    got = r.render(img, ov, bgr=False, aspect=1.0, height=720)
    assert np.array_equal(got, render(img, ov, bgr=False, aspect=1.0, height=720))
    assert not r.alive and r.fallback_reason
    r.close()


def test_no_fallback_raises():
    r = ProcessRenderer(timeout_s=10.0, fallback=False)
    r._proc.kill()
    r._proc.join()
    img, _ = stand_in()
    with pytest.raises(RuntimeError):
        r.render(img, Overlay(), bgr=False, aspect=1.0, height=720)
    r.close()


def test_make_renderer_and_the_in_process_one():
    r = make_renderer(process=False)
    assert isinstance(r, InProcessRenderer) and r.in_process
    img, _ = stand_in()
    with r:
        assert np.array_equal(
            r.render(img, Overlay(), bgr=False, aspect=1.0, height=720),
            render(img, Overlay(), bgr=False, aspect=1.0, height=720),
        )
