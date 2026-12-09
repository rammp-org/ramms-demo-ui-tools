"""Feed: what is drawn when, the stage timings, the thread, and taps on the last frame."""

import threading
import time

import numpy as np

from ramms_ui_tools import Feed, InProcessRenderer, Overlay, ProcessRenderer, layout_for, render
from ramms_ui_tools.preview import stand_in

SQ = {"aspect": 1.0, "height": 720}
IN = {**SQ, "renderer": InProcessRenderer()}  # a Feed drawing in this thread


def test_a_tick_draws_the_newest_source_with_the_overlay():
    sent = []
    feed = Feed(sent.append, **IN)
    assert not feed.tick()  # no source yet
    img, _ = stand_in()
    ov = Overlay(title="Hello")
    feed.set_source((img, False))
    feed.set_overlay(ov)
    assert feed.tick()
    assert np.array_equal(sent[-1], render(img, ov, bgr=False, **SQ))
    assert feed.layout == layout_for(img.shape, ov, **SQ)


def test_nothing_new_is_not_redrawn_but_a_new_source_or_overlay_is():
    sent = []
    feed = Feed(sent.append, **IN)
    img, _ = stand_in()
    feed.set_source(img)  # a bare array: RGB
    assert feed.tick() and not feed.tick()
    feed.set_overlay(Overlay(title="new"))
    assert feed.tick() and not feed.tick()
    feed.set_source(img.copy())
    assert feed.tick() and len(sent) == 3


def test_an_animated_overlay_is_drawn_every_tick_at_the_feeds_clock():
    now = [100.0]
    seen = []

    def overlay(t):
        seen.append(t)
        return Overlay(scanning=(t % 1.5) / 1.5)

    feed = Feed(lambda m: None, clock=lambda: now[0], **IN)
    feed.set_source(stand_in()[0])
    feed.set_overlay(overlay)
    for _ in range(3):
        assert feed.tick()
        now[0] += 0.04
    assert len(seen) == 3 and seen[0] == 100.0


def test_decode_and_encode_wrap_the_frames():
    sent = []
    img, _ = stand_in()

    feed = Feed(
        sent.append,
        decode=lambda s: (s["pixels"], s["bgr"]) if s["ok"] else (None, False),
        encode=lambda f, bgr, s: {"frame": f, "bgr": bgr, "stamp": s["stamp"]},
        **IN,
    )
    feed.set_source({"pixels": img, "bgr": True, "stamp": 7, "ok": False})
    assert not feed.tick()
    feed.set_source({"pixels": img, "bgr": True, "stamp": 8, "ok": True})
    assert feed.tick()
    assert sent[0]["stamp"] == 8 and sent[0]["bgr"] and sent[0]["frame"].shape == (720, 720, 3)


def test_stage_times_are_kept_and_logged():
    lines = []
    feed = Feed(lambda m: None, log=lines.append, **IN)
    feed.set_source(stand_in()[0])
    feed.tick()
    st = feed.stats()
    assert set(st) == {"decode", "overlay", "draw", "encode", "publish", "total"}
    assert all(med >= 0 and mx >= med and n == 1 for med, mx, n in st.values())
    assert "median/max ms over 1 frames" in feed.stages_line()


def test_the_thread_publishes_at_its_rate_and_stops():
    got = threading.Event()
    count = [0]
    lines = []

    def publish(msg):
        count[0] += 1
        if count[0] >= 5:
            got.set()

    feed = Feed(publish, hz=50.0, log=lines.append, **IN)
    feed.set_source(stand_in()[0])
    feed.set_overlay(lambda t: Overlay(scanning=t % 1.0))
    with feed:
        assert got.wait(5.0)
    n = count[0]
    time.sleep(0.1)
    assert count[0] == n  # stopped
    assert any("per stage" in line for line in lines)  # the final stats line


def test_a_failing_frame_is_logged_not_raised():
    warns = []

    def publish(msg):
        raise OSError("bridge down")

    feed = Feed(publish, hz=50.0, warn=warns.append, **IN)
    feed.set_source(stand_in()[0])
    feed.set_overlay(lambda t: Overlay())
    feed.start()
    deadline = time.monotonic() + 5.0
    while not warns and time.monotonic() < deadline:
        time.sleep(0.01)
    feed.stop()
    assert warns and "bridge down" in warns[0]


def test_a_tap_maps_through_the_last_published_frame():
    feed = Feed(lambda m: None, **IN)
    assert feed.to_source((360, 360), (720, 720)) is None  # nothing shown yet
    img, _ = stand_in(640, 360)
    feed.set_source(img)
    feed.set_overlay(Overlay(crop=(160, 90, 480, 270)))
    feed.tick()
    # RammpUI says: a tap at the centre of a 1000 x 1000 view of our frame
    x, y = feed.to_source((500, 500), (1000, 1000))
    assert abs(x - 320) < 1.0 and abs(y - 180) < 1.0
    assert feed.to_source((500, 10), (1000, 1000)) is None  # the title band


def test_the_feed_with_a_process_renderer():
    sent = []
    img, _ = stand_in()
    ov = Overlay(title="via the worker")
    with ProcessRenderer(timeout_s=10.0) as r:
        feed = Feed(sent.append, renderer=r, **SQ)
        feed.set_source(img)
        feed.set_overlay(ov)
        assert feed.tick()
    assert np.array_equal(sent[0], render(img, ov, bgr=False, **SQ))


def test_by_default_the_feed_draws_in_its_own_worker_and_closes_it():
    sent = []
    img, _ = stand_in()
    ov = Overlay(title="default")
    feed = Feed(sent.append, aspect=1.0, height=720, log=lambda m: None)
    feed.set_source(img)
    feed.set_overlay(ov)
    feed.start()
    worker = feed.renderer
    assert isinstance(worker, ProcessRenderer) and worker.alive, worker.fallback_reason
    deadline = time.monotonic() + 10.0
    while not sent and time.monotonic() < deadline:
        time.sleep(0.02)
    feed.stop()
    assert sent and np.array_equal(sent[0], render(img, ov, bgr=False, aspect=1.0, height=720))
    assert not worker.alive  # closed with the feed
    feed.stop()  # twice is fine


def test_a_source_is_decoded_once_however_many_ticks_draw_it():
    decoded = []

    def decode(src):
        decoded.append(src)
        return src, False

    feed = Feed(lambda m: None, decode=decode, **IN)
    img, _ = stand_in()
    feed.set_source(img)
    feed.set_overlay(lambda t: Overlay(scanning=(t % 1.5) / 1.5))
    for _ in range(4):
        assert feed.tick()
    assert len(decoded) == 1
    feed.set_source(img.copy())
    feed.tick()
    assert len(decoded) == 2
