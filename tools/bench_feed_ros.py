"""The feed over real ROS 2, old path against the feed process, under a busy engine. Run it in a
ROS 2 Humble container that has rclpy and rammp_ui_bridge_interfaces (any RAMMP capability image),
with this repo on PYTHONPATH:

    docker run --rm -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=87 -v "$PWD":/ws:ro \\
      --entrypoint bash <image> -c 'source /opt/ros/humble/setup.bash && \\
      source /ros2_ws/install/setup.bash && PYTHONPATH=/ws/src python3 /ws/tools/bench_feed_ros.py'

Three processes per cell, each its own rclpy context:
  camera   publishes sensor_msgs/Image, 640 x 400 rgb8 (the drawn shelf, fresh noise) at 30 Hz,
           stamped with the time it was sent
  engine   the capability's process: an rclpy node spun by a MultiThreadedExecutor, a Python
           thread that never sleeps ("busy"; or none, "idle"), and the overlay state sent every
           0.5 s (a new Overlay or program object each time), drawn one of three ways:
             in-process    Feed + InProcessRenderer, camera subscription and publisher on the
                           engine's node (the old default)
             worker        the same with the Feed's own ProcessRenderer (this branch's default)
             feed process  FeedProcess(RosTransport(camera)): subscribed, drawn and published in
                           a process of its own; the engine only sends the state
  meter    subscribes to /engine_overlay/image_raw (EngineOverlayImage): the received rate, the
           gaps between frames, the latency from the camera's stamp to receipt

Frame time is the drawing process's own (Feed stats: decode to publish). "kept" is how much of
the busy thread's work is left with the feed running, against the same thread with none.

    python3 tools/bench_feed_ros.py [--seconds 8] [--only feedproc,inproc]
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time

CAMERA_TOPIC = "/wrist_camera/color/image_raw"
OUT_TOPIC = "/engine_overlay/image_raw"


def camera(seconds: float) -> None:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    from ramms_ui_tools.feedproc import FakeCamera
    from ramms_ui_tools.ros import image_msg

    rclpy.init()
    node = rclpy.create_node("fake_wrist_camera")
    pub = node.create_publisher(Image, CAMERA_TOPIC, qos_profile_sensor_data)
    frames = FakeCamera(640, 400).frames()
    end = time.monotonic() + seconds
    due = time.monotonic()
    while time.monotonic() < end and rclpy.ok():
        due += 1.0 / 30.0
        time.sleep(max(0.0, due - time.monotonic()))
        msg = image_msg(next(frames), False)
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "wrist_camera_color_optical_frame"
        try:
            pub.publish(msg)
        except Exception:  # noqa: BLE001 -- terminated (rclpy's signal handler shut it down)
            return


def meter(seconds: float, warm: float) -> None:
    import numpy as np
    import rclpy
    from rammp_ui_bridge_interfaces.msg import EngineOverlayImage

    rclpy.init()
    node = rclpy.create_node("overlay_meter")
    got = []

    def on(msg):
        now = node.get_clock().now().nanoseconds * 1e-9
        st = msg.image.header.stamp
        got.append((time.monotonic(), now - (st.sec + st.nanosec * 1e-9), any(msg.token)))

    node.create_subscription(EngineOverlayImage, OUT_TOPIC, on, 10)
    t0 = time.monotonic()
    while time.monotonic() - t0 < warm + seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    keep = [g for g in got if g[0] >= t0 + warm]
    out = {"n": len(keep)}
    if len(keep) > 2:
        t = np.array([g[0] for g in keep])
        lat = 1000.0 * np.array([g[1] for g in keep])
        gaps = 1000.0 * np.diff(t)
        out.update(
            rate=(len(t) - 1) / (t[-1] - t[0]),
            lat=[float(np.median(lat)), float(np.percentile(lat, 95)), float(lat.max())],
            gap=[float(np.percentile(gaps, 95)), float(gaps.max())],
            token=all(g[2] for g in keep),
        )
    print("METER " + json.dumps(out), flush=True)
    node.destroy_node()
    rclpy.shutdown()


class Busy:
    def __init__(self):
        self.n = 0
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self._stop.is_set():
            for i in range(100):
                self.n += i & 1

    def start(self):
        self._th.start()

    def stop(self):
        self._stop.set()
        self._th.join()


def state(scene: str, k: int):
    """The overlay state the engine sends, a new object every time (k: the update number)."""
    from ramms_ui_tools import Box, Overlay
    from ramms_ui_tools.feedproc import Scanning

    if scene == "sparkles":
        return Scanning(Overlay(scan_text=f"Looking inside {k}", scan_sparkles=True), 1.5, 0.0)
    boxes = tuple(
        Box((60 + 140 * i, 120 + 10 * i, 160 + 140 * i, 300), "food container", i == k % 4)
        for i in range(4)
    )
    return Overlay(title="Pick an item", boxes=boxes, hints=("< > item", "^ v row", "hold: exit"))


def engine(mode: str, scene: str, busy: bool, seconds: float, warm: float) -> None:
    import numpy as np
    import rclpy
    from rammp_ui_bridge_interfaces.msg import EngineOverlayImage
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    from ramms_ui_tools import Feed, InProcessRenderer
    from ramms_ui_tools.feedproc import FeedProcess, RosTransport
    from ramms_ui_tools.ros import image_array, image_msg

    rclpy.init()
    node = rclpy.create_node("engine")
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    token = os.urandom(16)
    b = Busy()
    if busy:  # the thread's rate alone, for "kept"
        b.start()
        time.sleep(2.0)
        n0 = b.n
        time.sleep(2.0)
        alone = (b.n - n0) / 2.0
    fp = feed = None
    if mode == "feedproc":
        fp = FeedProcess(RosTransport(CAMERA_TOPIC))
        fp.begin(token, state(scene, 0))
        send = fp.set_overlay
    else:
        pub = node.create_publisher(EngineOverlayImage, OUT_TOPIC, 10)

        def at(x):
            return x.at if hasattr(x, "at") else x

        feed = Feed(
            lambda img: pub.publish(EngineOverlayImage(image=img, token=list(token))),
            hz=24.0,
            aspect=1.0,
            height=720,
            renderer=InProcessRenderer() if mode == "inproc" else None,
            decode=image_array,
            encode=lambda f, bgr, src: image_msg(f, bgr, getattr(src, "header", None)),
            log_every_s=1e9,
        )
        node.create_subscription(Image, CAMERA_TOPIC, feed.set_source, qos_profile_sensor_data)
        feed.set_overlay(at(state(scene, 0)))
        feed.start()

        def send(x):
            feed.set_overlay(at(x))

    print("ENGINE ready", flush=True)
    t0 = time.monotonic()
    k, n_at, send_ms = 0, None, []
    while time.monotonic() - t0 < warm + seconds:
        time.sleep(0.5)
        k += 1
        s = time.perf_counter()
        send(state(scene, k))
        send_ms.append(1000.0 * (time.perf_counter() - s))
        if n_at is None and time.monotonic() - t0 >= warm:
            n_at = (b.n, time.monotonic())
    out = {"send_ms": [float(np.median(send_ms)), float(max(send_ms))]}
    if busy:
        out["kept"] = (b.n - n_at[0]) / (time.monotonic() - n_at[1]) / alone
    if fp is not None:
        st = fp.stats()
        samples = st.get("samples_ms", {})
        fp.end()
        fp.close()
    else:
        samples = {k: [1000.0 * v for v in q] for k, q in feed.stage_s.items()}
        feed.stop()
    total = samples.get("total") or samples.get("frame") or []
    if total:
        out["frame"] = [float(np.median(total)), float(np.percentile(total, 95))]
    out["stages"] = {k: float(np.median(v)) for k, v in samples.items() if v}
    if busy:
        b.stop()
    print("ENGINE " + json.dumps(out), flush=True)
    ex.shutdown()
    node.destroy_node()
    rclpy.shutdown()


def run_cell(mode, scene, busy, seconds, warm):
    me = [sys.executable, os.path.abspath(__file__)]
    eng = subprocess.Popen(
        [*me, "engine", mode, scene, "busy" if busy else "idle", str(seconds), str(warm)],
        stdout=subprocess.PIPE,
        text=True,
    )
    for line in eng.stdout:  # wait for the engine (and a feed process) to be up
        if line.startswith("ENGINE ready"):
            break
    met = subprocess.Popen(
        [*me, "meter", str(seconds), str(warm)], stdout=subprocess.PIPE, text=True
    )
    m = e = {}
    for line in met.stdout:
        if line.startswith("METER "):
            m = json.loads(line[6:])
    for line in eng.stdout:
        if line.startswith("ENGINE "):
            e = json.loads(line[7:])
    met.wait()
    eng.wait()
    return m, e


def main(argv=None) -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--warm", type=float, default=3.0)
    ap.add_argument("--only", default="inproc,worker,feedproc")
    args = ap.parse_args(argv)
    cells = [
        (mode, scene, busy)
        for mode in args.only.split(",")
        for scene in ("sparkles", "boxes")
        for busy in (False, True)
    ]
    total = len(cells) * (args.seconds + args.warm + 12) + 10
    cam = subprocess.Popen([sys.executable, os.path.abspath(__file__), "camera", str(total)])
    time.sleep(2.0)
    print(
        f"{'mode':9} {'scene':8} {'load':4} | {'Hz':>5} {'lat med/p95/max ms':>20} "
        f"{'gap p95/max':>12} | {'frame med/p95':>14} {'kept':>5} {'send med/max':>13}"
    )
    try:
        for mode, scene, busy in cells:
            m, e = run_cell(mode, scene, busy, args.seconds, args.warm)
            lat = "/".join(f"{x:.0f}" for x in m.get("lat", []))
            gap = "/".join(f"{x:.0f}" for x in m.get("gap", []))
            fr = "/".join(f"{x:.1f}" for x in e.get("frame", []))
            kept = f"{100 * e['kept']:.0f}%" if "kept" in e else "-"
            snd = "/".join(f"{x:.2f}" for x in e.get("send_ms", []))
            print(
                f"{mode:9} {scene:8} {'busy' if busy else 'idle':4} | "
                f"{m.get('rate', 0):5.1f} {lat:>20} {gap:>12} | {fr:>14} {kept:>5} {snd:>13}"
                + ("" if m.get("token", True) else "  (zero token seen)"),
                flush=True,
            )
            print("   stages ms: " + json.dumps(e.get("stages", {})), flush=True)
    finally:
        cam.send_signal(signal.SIGINT)
        cam.wait()


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "camera":
        try:
            camera(float(sys.argv[2]))
        except KeyboardInterrupt:  # the run is over
            pass
    elif len(sys.argv) > 1 and sys.argv[1] == "meter":
        meter(float(sys.argv[2]), float(sys.argv[3]))
    elif len(sys.argv) > 1 and sys.argv[1] == "engine":
        engine(
            sys.argv[2], sys.argv[3], sys.argv[4] == "busy", float(sys.argv[5]), float(sys.argv[6])
        )
    else:
        main()
