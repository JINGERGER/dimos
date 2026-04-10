# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from dimos.msgs.sensor_msgs.Image import Image
from dimos.protocol.pubsub.impl.lcmpubsub import LCM, Topic


def _terminate(proc: subprocess.Popen[str] | None, name: str) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=3)
    except Exception:
        try:
            proc.kill()
            proc.wait(timeout=2)
        except Exception:
            pass
    print(f"[{name}] stopped")


def main() -> int:
    parser = argparse.ArgumentParser(description="End-to-end test: ROS2 topics -> TCP -> dimos streams")
    parser.add_argument("--duration", type=float, default=6.0, help="Sampling duration in seconds")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9966)
    parser.add_argument("--rgb-topic", default="/camera/camera/color/image_raw")
    parser.add_argument("--depth-topic", default="/camera/camera/aligned_depth_to_color/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/camera/aligned_depth_to_color/camera_info")
    parser.add_argument(
        "--bridge-python",
        default=sys.executable,
        help="Python executable for TCP bridge process (default: current python)",
    )
    parser.add_argument(
        "--forwarder-python",
        default="/usr/bin/python3",
        help="Python executable for ROS2 forwarder process (default: /usr/bin/python3)",
    )
    args = parser.parse_args()

    go2_dir = Path(__file__).resolve().parent
    bridge_script = go2_dir / "demo_realsense_tcp_bridge_only.py"
    forwarder_script = go2_dir / "demo_ros2_to_realsense_tcp_forwarder.py"

    if not bridge_script.exists() or not forwarder_script.exists():
        print("Required scripts not found.")
        return 2

    print("Starting TCP bridge...")
    bridge_proc = subprocess.Popen(
        [args.bridge_python, str(bridge_script)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.STDOUT,
        text=True,
        env=os.environ.copy(),
    )

    time.sleep(2.0)
    if bridge_proc.poll() is not None:
        print("Bridge process exited early.")
        return 2

    print("Starting ROS2->TCP forwarder...")
    fwd_proc = subprocess.Popen(
        [
            args.forwarder_python,
            str(forwarder_script),
            "--host",
            args.host,
            "--port",
            str(args.port),
            "--rgb-topic",
            args.rgb_topic,
            "--depth-topic",
            args.depth_topic,
            "--camera-info-topic",
            args.camera_info_topic,
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.STDOUT,
        text=True,
        env=os.environ.copy(),
    )

    time.sleep(2.0)
    if fwd_proc.poll() is not None:
        print("Forwarder process exited early.")
        _terminate(bridge_proc, "bridge")
        return 2

    counts = {"color": 0, "depth": 0}
    lcm = LCM()
    lcm.start()

    un_color = lcm.subscribe(
        Topic("/color_image", Image),
        lambda _m, _t: counts.__setitem__("color", counts["color"] + 1),
    )
    un_depth = lcm.subscribe(
        Topic("/depth_image", Image),
        lambda _m, _t: counts.__setitem__("depth", counts["depth"] + 1),
    )

    t_end = time.time() + args.duration
    try:
        while time.time() < t_end:
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("Interrupted")

    un_color()
    un_depth()
    lcm.stop()

    _terminate(fwd_proc, "forwarder")
    _terminate(bridge_proc, "bridge")

    print(f"counts={counts}")

    ok = counts["color"] > 0 and counts["depth"] > 0
    if ok:
        print("PASS: color/depth stream received")
        return 0

    print("FAIL: no color/depth stream received")
    return 1


if __name__ == "__main__":
    signal.signal(signal.SIGINT, signal.default_int_handler)
    raise SystemExit(main())
