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

"""Demo sender for GO2RealSenseTCPBridge.

Protocol:
- 4-byte big-endian length prefix
- UTF-8 JSON payload with fields described in GO2RealSenseTCPBridge
"""

from __future__ import annotations

import argparse
import base64
import json
import socket
import struct
import time

import numpy as np


def _pack_msg(obj: dict) -> bytes:
    payload = json.dumps(obj).encode("utf-8")
    return struct.pack(">I", len(payload)) + payload


def _to_b64(arr: np.ndarray) -> str:
    return base64.b64encode(arr.tobytes()).decode("ascii")


def main() -> None:
    parser = argparse.ArgumentParser(description="Send synthetic RGBD frames to GO2 TCP bridge")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9966)
    parser.add_argument("--width", type=int, default=320)
    parser.add_argument("--height", type=int, default=240)
    parser.add_argument("--fps", type=float, default=10.0)
    args = parser.parse_args()

    h, w = args.height, args.width
    period = 1.0 / max(args.fps, 1.0)

    k = [300.0, 0.0, w / 2.0, 0.0, 300.0, h / 2.0, 0.0, 0.0, 1.0]
    p = [300.0, 0.0, w / 2.0, 0.0, 0.0, 300.0, h / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]

    with socket.create_connection((args.host, args.port), timeout=5.0) as s:
        cam_info = {
            "type": "camera_info",
            "ts": time.time(),
            "height": h,
            "width": w,
            "distortion_model": "plumb_bob",
            "D": [0.0, 0.0, 0.0, 0.0, 0.0],
            "K": k,
            "R": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            "P": p,
        }
        s.sendall(_pack_msg(cam_info))

        t0 = time.time()
        while True:
            ts = time.time()
            x = int((ts - t0) * 30) % w

            rgb = np.zeros((h, w, 3), dtype=np.uint8)
            rgb[:, :, 1] = 64
            rgb[:, x : min(x + 20, w), 0] = 255

            depth = np.full((h, w), 1200, dtype=np.uint16)
            depth[:, x : min(x + 20, w)] = 800

            rgb_msg = {
                "type": "rgb",
                "ts": ts,
                "dtype": "uint8",
                "shape": [h, w, 3],
                "data_b64": _to_b64(rgb),
            }
            depth_msg = {
                "type": "depth",
                "ts": ts,
                "dtype": "uint16",
                "shape": [h, w],
                "data_b64": _to_b64(depth),
            }

            s.sendall(_pack_msg(rgb_msg))
            s.sendall(_pack_msg(depth_msg))
            time.sleep(period)


if __name__ == "__main__":
    main()
