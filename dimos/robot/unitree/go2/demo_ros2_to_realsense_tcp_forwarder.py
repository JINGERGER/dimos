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
import base64
import json
import socket
import struct
import threading
import time
from typing import Any

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo as ROSCameraInfo
from sensor_msgs.msg import Image as ROSImage
from tf2_msgs.msg import TFMessage as ROSTFMessage


def _pack_msg(obj: dict[str, Any]) -> bytes:
    payload = json.dumps(obj).encode("utf-8")
    return struct.pack(">I", len(payload)) + payload


def _to_b64(arr: np.ndarray) -> str:
    return base64.b64encode(arr.tobytes()).decode("ascii")


def _stamp_to_ts(msg: Any) -> float:
    stamp = msg.header.stamp
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _ros_image_to_numpy(msg: ROSImage) -> np.ndarray:
    h = int(msg.height)
    w = int(msg.width)
    enc = str(msg.encoding).lower()

    if enc in ("rgb8", "bgr8"):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
        if enc == "bgr8":
            arr = arr[:, :, ::-1]
        return arr

    if enc in ("mono8", "8uc1"):
        return np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w)

    if enc in ("16uc1", "mono16"):
        return np.frombuffer(msg.data, dtype=np.uint16).reshape(h, w)

    if enc == "32fc1":
        return np.frombuffer(msg.data, dtype=np.float32).reshape(h, w)

    raise ValueError(f"Unsupported ROS image encoding: {msg.encoding}")


def _is_camera_tf_frame(frame: str) -> bool:
    return frame == "camera_link" or frame.startswith("camera_")


class ROS2ToTCPForwarder(Node):
    def __init__(self, host: str, port: int, rgb_topic: str, depth_topic: str, cam_topic: str) -> None:
        super().__init__("go2_ros2_tcp_forwarder")
        self._sock = self._connect_with_retry(host, port)
        self._sock_lock = threading.Lock()

        self.create_subscription(ROSImage, rgb_topic, self._on_rgb, 10)
        self.create_subscription(ROSImage, depth_topic, self._on_depth, 10)
        self.create_subscription(ROSCameraInfo, cam_topic, self._on_camera_info, 10)

        tf_static_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(ROSTFMessage, "/tf_static", self._on_tf_static, tf_static_qos)

        self.get_logger().info(
            f"Forwarding {rgb_topic}, {depth_topic}, {cam_topic}, /tf_static -> {host}:{port}"
        )

    def _connect_with_retry(self, host: str, port: int) -> socket.socket:
        deadline = time.time() + 20.0
        last_err: Exception | None = None
        while time.time() < deadline:
            try:
                return socket.create_connection((host, port), timeout=2.0)
            except OSError as exc:
                last_err = exc
                time.sleep(0.5)
        if last_err is None:
            raise RuntimeError("TCP connection retry failed without explicit error")
        raise last_err

    def destroy_node(self) -> bool:
        try:
            self._sock.close()
        except OSError:
            pass
        return super().destroy_node()

    def _send(self, obj: dict[str, Any]) -> None:
        frame = _pack_msg(obj)
        with self._sock_lock:
            self._sock.sendall(frame)

    def _on_rgb(self, msg: ROSImage) -> None:
        try:
            arr = _ros_image_to_numpy(msg)
        except Exception as exc:
            self.get_logger().warn(f"RGB parse failed: {exc}")
            return

        payload = {
            "type": "rgb",
            "ts": _stamp_to_ts(msg),
            "dtype": str(arr.dtype),
            "shape": list(arr.shape),
            "data_b64": _to_b64(arr),
        }
        self._send(payload)

    def _on_depth(self, msg: ROSImage) -> None:
        try:
            arr = _ros_image_to_numpy(msg)
        except Exception as exc:
            self.get_logger().warn(f"Depth parse failed: {exc}")
            return

        payload = {
            "type": "depth",
            "ts": _stamp_to_ts(msg),
            "dtype": str(arr.dtype),
            "shape": list(arr.shape),
            "data_b64": _to_b64(arr),
        }
        self._send(payload)

    def _on_camera_info(self, msg: ROSCameraInfo) -> None:
        payload = {
            "type": "camera_info",
            "ts": _stamp_to_ts(msg),
            "height": int(msg.height),
            "width": int(msg.width),
            "distortion_model": str(msg.distortion_model),
            "D": [float(x) for x in msg.d],
            "K": [float(x) for x in msg.k],
            "R": [float(x) for x in msg.r],
            "P": [float(x) for x in msg.p],
        }
        self._send(payload)

    def _on_tf_static(self, msg: ROSTFMessage) -> None:
        transforms: list[dict[str, Any]] = []
        for t in msg.transforms:
            frame_id = str(t.header.frame_id).strip()
            child_frame_id = str(t.child_frame_id).strip()

            if not (_is_camera_tf_frame(frame_id) or _is_camera_tf_frame(child_frame_id)):
                continue

            transforms.append(
                {
                    "frame_id": frame_id,
                    "child_frame_id": child_frame_id,
                    "ts": float(t.header.stamp.sec) + float(t.header.stamp.nanosec) * 1e-9,
                    "translation": {
                        "x": float(t.transform.translation.x),
                        "y": float(t.transform.translation.y),
                        "z": float(t.transform.translation.z),
                    },
                    "rotation": {
                        "x": float(t.transform.rotation.x),
                        "y": float(t.transform.rotation.y),
                        "z": float(t.transform.rotation.z),
                        "w": float(t.transform.rotation.w),
                    },
                }
            )

        if not transforms:
            return

        self._send(
            {
                "type": "tf_static",
                "ts": time.time(),
                "transforms": transforms,
            }
        )


def main() -> None:
    parser = argparse.ArgumentParser(description="Forward ROS2 RGBD topics to GO2 TCP bridge")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9966)
    parser.add_argument("--rgb-topic", default="/camera/camera/color/image_raw")
    parser.add_argument("--depth-topic", default="/camera/camera/aligned_depth_to_color/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/camera/aligned_depth_to_color/camera_info")
    args = parser.parse_args()

    rclpy.init()
    node = ROS2ToTCPForwarder(
        host=args.host,
        port=args.port,
        rgb_topic=args.rgb_topic,
        depth_topic=args.depth_topic,
        cam_topic=args.camera_info_topic,
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
