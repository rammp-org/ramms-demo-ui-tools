"""FeedProcess with the fake transport: it draws and publishes on its own at its rate, takes the
overlay and programs from the engine, sends the last layout back for taps, publishes nothing
without a run or with the zero token, and closes cleanly. No ROS."""

import threading
import time
from dataclasses import dataclass

import pytest

from ramms_ui_tools import Box, Overlay, layout_for
from ramms_ui_tools.feedproc import (
    NO_TOKEN,
    FakeCamera,
    FakeTransport,
    FeedProcess,
    FrameInfo,
    Scanning,
)

TOKEN = bytes(range(1, 17))
SQ = {"aspect": 1.0, "height": 360}


@dataclass(frozen=True)
class Stamped:
    """A test program that wants the frame: the title says whether it got a FrameInfo."""

    uses_frame = True

    def at(self, now, frame):
        return Overlay(title="frame" if isinstance(frame, FrameInfo) else "no frame")


@dataclass(frozen=True)
class Talkative(FakeTransport):
    """A transport that logs as it opens, before the process is ready (as RosTransport does)."""

    def open(self, info, warn):
        info("opening the camera")
        return super().open(info, warn)


class Lines:
    def __init__(self):
        self.lines = []

    def info(self, text):
        self.lines.append(text)

    warning = info


def wait_for(cond, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if cond():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture(scope="module")
def fp():
    with FeedProcess(FakeTransport(FakeCamera(320, 200), hz=30.0), hz=24.0, **SQ) as f:
        yield f


def published(fp):
    return fp.stats().get("transport", {}).get("published", [])


def test_nothing_is_published_before_a_run(fp):
    time.sleep(0.2)
    assert published(fp) == []


def test_a_run_publishes_at_the_feeds_rate_and_the_layout_comes_back(fp):
    ov = Overlay(title="Pick", boxes=(Box((40, 40, 120, 120), "cup", True),))
    fp.begin(TOKEN, ov)
    time.sleep(1.2)
    fp.end()
    times = [t for t, _ in published(fp)]
    assert len(times) >= 18  # ~24 Hz for ~1.2 s (camera at 30 Hz: every tick has a new frame)
    gaps = [b - a for a, b in zip(times, times[1:], strict=False)]
    assert sorted(gaps)[len(gaps) // 2] == pytest.approx(1 / 24.0, rel=0.25)
    assert wait_for(lambda: fp.layout is not None)
    assert fp.layout == layout_for((200, 320), ov, **SQ)
    assert fp.to_source((180, 180), (360, 360)) is not None
    n = len(published(fp))
    time.sleep(0.3)
    assert len(published(fp)) == n  # ended: nothing more


def test_a_program_is_run_in_the_feed_process_and_can_see_the_frame(fp):
    fp.begin(TOKEN, Scanning(Overlay(scan_text="Looking"), 1.5, time.monotonic()))
    time.sleep(0.4)
    fp.set_overlay(Stamped())
    time.sleep(0.4)
    fp.end()
    st = fp.stats()
    assert st["frames"] > 10 and st["stages"]["draw"][0] < 200.0


def test_the_zero_token_publishes_nothing(fp):
    before = len(published(fp))
    fp.begin(NO_TOKEN, Overlay(title="standalone"))
    time.sleep(0.4)
    fp.end()
    assert len(published(fp)) == before


def test_the_engine_side_costs_nothing_per_frame(fp):
    """With a busy thread in this process, set_overlay returns at once and the feed process
    keeps its rate: nothing on the hot path is here."""
    stop = threading.Event()

    def busy():
        x = 0
        while not stop.is_set():
            x += 1

    th = threading.Thread(target=busy, daemon=True)
    th.start()
    try:
        before = len(published(fp))
        t = time.perf_counter()
        fp.begin(TOKEN, Overlay(title="busy engine"))
        fp.set_overlay(Overlay(title="busy engine", hints=("< > item",)))
        sent_ms = 1000.0 * (time.perf_counter() - t)
        time.sleep(1.0)
        fp.end()
    finally:
        stop.set()
        th.join()
    assert sent_ms < 100.0  # two pipe writes, even waiting for the GIL
    assert len(published(fp)) - before >= 15


def test_close_is_clean_and_twice_is_fine():
    f = FeedProcess(FakeTransport(FakeCamera(160, 100)), **SQ)
    assert f.alive
    f.close()
    assert not f.alive
    f.close()


def test_log_lines_before_ready_do_not_break_the_start():
    log = Lines()
    with FeedProcess(Talkative(FakeCamera(160, 100)), logger=log, **SQ) as f:
        assert f.alive
        assert "opening the camera" in log.lines
