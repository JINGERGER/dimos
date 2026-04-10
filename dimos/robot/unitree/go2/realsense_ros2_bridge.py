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

import base64
import json
import socket
import struct
import threading
import time
import uuid
from typing import TYPE_CHECKING, Any

import numpy as np

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.pubsub.impl.rospubsub_conversion import ros_to_dimos
from dimos.spec import perception
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

try:
    import cv2

    CV2_AVAILABLE = True
except Exception:
    CV2_AVAILABLE = False
    cv2 = None  # type: ignore[assignment]

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo as ROSCameraInfo
    from sensor_msgs.msg import CompressedImage
    from sensor_msgs.msg import Image as ROSImage

    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False
    rclpy = None  # type: ignore[assignment]
    SingleThreadedExecutor = None  # type: ignore[assignment, misc]
    Node = None  # type: ignore[assignment, misc]
    ROSCameraInfo = None  # type: ignore[assignment, misc]
    CompressedImage = None  # type: ignore[assignment, misc]
    ROSImage = None  # type: ignore[assignment, misc]

if TYPE_CHECKING:
    from rclpy.executors import SingleThreadedExecutor as SingleThreadedExecutorT
    from rclpy.node import Node as NodeT
    from sensor_msgs.msg import CameraInfo as ROSCameraInfoT
    from sensor_msgs.msg import CompressedImage as CompressedImageT
    from sensor_msgs.msg import Image as ROSImageT
else:
    SingleThreadedExecutorT = Any
    NodeT = Any
    ROSCameraInfoT = Any
    CompressedImageT = Any
    ROSImageT = Any


class _GO2RealSenseROS2BaseConfig(ModuleConfig):
    enabled: bool = True
    node_name: str = "go2_realsense_ros2_bridge"
    rgb_topic: str = "/camera/camera/color/image_raw"
    depth_topic: str = "/camera/camera/aligned_depth_to_color/image_raw"
    camera_info_topic: str = "/camera/camera/aligned_depth_to_color/camera_info"
    color_frame_id: str = "realsense_color_optical_frame"
    depth_frame_id: str = "realsense_depth_optical_frame"
    depth_scale_meters_per_unit: float = 0.001
    enable_pointcloud: bool = False
    pointcloud_fps: float = 5.0
    max_depth_meters: float = 5.0


class GO2RealSenseROS2RawBridgeConfig(_GO2RealSenseROS2BaseConfig):
    node_name: str = "go2_realsense_ros2_raw_bridge"


class GO2RealSenseROS2CompressedBridgeConfig(_GO2RealSenseROS2BaseConfig):
    node_name: str = "go2_realsense_ros2_compressed_bridge"
    rgb_topic: str = "/camera/camera/color/image_raw_compressed"
    depth_topic: str = "/camera/camera/aligned_depth_to_color/image_raw_compressed"
    warn_on_uint8_depth: bool = True


class GO2RealSenseTCPBridgeConfig(_GO2RealSenseROS2BaseConfig):
    node_name: str = "go2_realsense_tcp_bridge"
    tcp_host: str = "0.0.0.0"
    tcp_port: int = 9966
    accept_timeout_sec: float = 0.5
    base_frame_id: str = "base_link"
    realsense_frame_id: str = "realsense_link"
    # Native camera_link is at x=0.30 m in base_link; D455 is 0.25 m behind it -> x=0.05 m.
    realsense_mount_x_m: float = 0.05
    realsense_mount_y_m: float = 0.0
    realsense_mount_z_m: float = 0.21


class _GO2RealSenseROS2Base(
    Module[_GO2RealSenseROS2BaseConfig], perception.DepthCamera, perception.Pointcloud
):
    # Use realsense_* prefixed streams to avoid topic collision with Go2 native camera streams.
    realsense_color_image: Out[Image]
    realsense_depth_image: Out[Image]
    realsense_camera_info: Out[CameraInfo]
    realsense_depth_camera_info: Out[CameraInfo]
    depth_camera_info: Out[CameraInfo]
    pointcloud: Out[PointCloud2]
    tf_static: Out[TFMessage]

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self._lock = threading.Lock()
        self._node: NodeT | None = None
        self._executor: SingleThreadedExecutorT | None = None
        self._spin_thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._latest_color: Image | None = None
        self._latest_depth: Image | None = None
        self._latest_depth_camera_info: CameraInfo | None = None
        self._last_pointcloud_ts: float = 0.0

    @rpc
    def start(self) -> None:
        super().start()

        if not self.config.enabled:
            logger.info("GO2RealSenseROS2Bridge disabled by config")
            return

        if not ROS2_AVAILABLE:
            logger.warning("ROS2 dependencies not available, skipping RealSense ROS2 bridge")
            return

        assert rclpy is not None
        assert Node is not None
        assert SingleThreadedExecutor is not None
        assert ROSCameraInfo is not None

        if not rclpy.ok():
            rclpy.init()

        node_name = f"{self.config.node_name}_{uuid.uuid4().hex[:8]}"
        self._node = Node(node_name)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)

        self._register_image_subscriptions(self._node)
        self._node.create_subscription(
            ROSCameraInfo,
            self.config.camera_info_topic,
            self._on_camera_info,
            10,
        )

        self._stop_event.clear()
        self._spin_thread = threading.Thread(target=self._spin, daemon=True)
        self._spin_thread.start()

        logger.info(
            "GO2RealSenseROS2Bridge started",
            rgb_topic=self.config.rgb_topic,
            depth_topic=self.config.depth_topic,
            camera_info_topic=self.config.camera_info_topic,
        )

    @rpc
    def stop(self) -> None:
        self._stop_event.set()

        if self._executor is not None:
            self._executor.shutdown()

        if self._spin_thread is not None:
            self._spin_thread.join(timeout=1.0)
            self._spin_thread = None

        if self._node is not None:
            self._node.destroy_node()
            self._node = None

        self._executor = None
        super().stop()

    def _spin(self) -> None:
        while not self._stop_event.is_set() and self._executor is not None:
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception as exc:
                logger.warning("ROS2 spin loop stopped", error=str(exc))
                break

    def _on_rgb(self, msg: Any) -> None:
        img, ts = self._decode_rgb(msg)
        if img is None:
            return

        self._publish_color(img, ts)

    def _on_depth(self, msg: Any) -> None:
        img, ts = self._decode_depth(msg)
        if img is None:
            return

        self._publish_depth(img, ts)

    def _on_camera_info(self, msg: ROSCameraInfoT) -> None:
        ts = self._stamp_to_ts(msg)
        cam_info = ros_to_dimos(msg, CameraInfo)
        self._publish_camera_info(cam_info, ts)

    def _publish_color(self, img: Image, ts: float) -> None:
        img.ts = ts
        img.frame_id = self.config.color_frame_id
        self.realsense_color_image.publish(img)
        with self._lock:
            self._latest_color = img

    def _publish_depth(self, img: Image, ts: float) -> None:
        img.ts = ts
        img.frame_id = self.config.depth_frame_id
        self.realsense_depth_image.publish(img)
        with self._lock:
            self._latest_depth = img
        if not self.config.enable_pointcloud:
            return
        self._maybe_publish_pointcloud(ts)

    def _publish_camera_info(self, cam_info: CameraInfo, ts: float) -> None:
        cam_info.ts = ts
        cam_info.frame_id = self.config.color_frame_id

        depth_cam_info = cam_info.with_ts(ts)
        depth_cam_info.frame_id = self.config.depth_frame_id

        self.realsense_camera_info.publish(cam_info)
        self.realsense_depth_camera_info.publish(depth_cam_info)
        self.depth_camera_info.publish(depth_cam_info)

        with self._lock:
            self._latest_depth_camera_info = depth_cam_info

    def _maybe_publish_pointcloud(self, ts: float) -> None:
        min_period = 1.0 / max(self.config.pointcloud_fps, 0.1)
        if ts - self._last_pointcloud_ts < min_period:
            return

        with self._lock:
            color = self._latest_color
            depth = self._latest_depth
            depth_info = self._latest_depth_camera_info

        if color is None or depth is None or depth_info is None:
            return

        depth_scale = 1.0
        if depth.format == ImageFormat.DEPTH16:
            depth_scale = self.config.depth_scale_meters_per_unit

        try:
            pcd = PointCloud2.from_rgbd(
                color_image=color,
                depth_image=depth,
                camera_info=depth_info,
                depth_scale=depth_scale,
                depth_trunc=self.config.max_depth_meters,
            )
        except Exception as exc:
            logger.warning("Pointcloud generation failed", error=str(exc))
            return

        self.pointcloud.publish(pcd)
        self._last_pointcloud_ts = ts

    def _register_image_subscriptions(self, node: NodeT) -> None:
        raise NotImplementedError

    def _decode_rgb(self, msg: Any) -> tuple[Image | None, float]:
        raise NotImplementedError

    def _decode_depth(self, msg: Any) -> tuple[Image | None, float]:
        raise NotImplementedError

    @staticmethod
    def _decode_bytes(data: bytes) -> np.ndarray | None:
        if len(data) == 0:
            return None
        return np.frombuffer(data, dtype=np.uint8)

    @staticmethod
    def _stamp_to_ts(msg: object) -> float:
        header = getattr(msg, "header", None)
        if header is None:
            return time.time()

        stamp = getattr(header, "stamp", None)
        if stamp is None:
            return time.time()

        sec = getattr(stamp, "sec", None)
        nanosec = getattr(stamp, "nanosec", None)
        if sec is None or nanosec is None:
            return time.time()

        return float(sec) + float(nanosec) * 1e-9


class GO2RealSenseROS2RawBridge(_GO2RealSenseROS2Base):
    default_config = GO2RealSenseROS2RawBridgeConfig

    def _register_image_subscriptions(self, node: NodeT) -> None:
        assert ROSImage is not None
        node.create_subscription(ROSImage, self.config.rgb_topic, self._on_rgb, 10)
        node.create_subscription(ROSImage, self.config.depth_topic, self._on_depth, 10)

    def _decode_rgb(self, msg: ROSImageT) -> tuple[Image | None, float]:
        ts = self._stamp_to_ts(msg)
        img = ros_to_dimos(msg, Image)
        if img.format != ImageFormat.RGB:
            img = img.to_rgb()
        return img, ts

    def _decode_depth(self, msg: ROSImageT) -> tuple[Image | None, float]:
        ts = self._stamp_to_ts(msg)
        img = ros_to_dimos(msg, Image)
        return img, ts


class GO2RealSenseROS2CompressedBridge(_GO2RealSenseROS2Base):
    default_config = GO2RealSenseROS2CompressedBridgeConfig

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self._warned_uint8_depth: bool = False

    @rpc
    def start(self) -> None:
        if not CV2_AVAILABLE:
            logger.warning("OpenCV is not available, skipping RealSense compressed bridge")
            return
        super().start()

    def _register_image_subscriptions(self, node: NodeT) -> None:
        assert CompressedImage is not None
        node.create_subscription(CompressedImage, self.config.rgb_topic, self._on_rgb, 10)
        node.create_subscription(CompressedImage, self.config.depth_topic, self._on_depth, 10)

    def _decode_rgb(self, msg: CompressedImageT) -> tuple[Image | None, float]:
        ts = self._stamp_to_ts(msg)
        if not CV2_AVAILABLE or cv2 is None:
            return None, ts

        data = self._decode_bytes(msg.data)
        if data is None:
            return None, ts

        bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
        if bgr is None:
            logger.warning("Failed to decode RGB compressed image")
            return None, ts

        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        return Image(data=rgb, format=ImageFormat.RGB), ts

    def _decode_depth(self, msg: CompressedImageT) -> tuple[Image | None, float]:
        ts = self._stamp_to_ts(msg)
        if not CV2_AVAILABLE or cv2 is None:
            return None, ts

        data = self._decode_bytes(msg.data)
        if data is None:
            return None, ts

        decoded = cv2.imdecode(data, cv2.IMREAD_UNCHANGED)
        if decoded is None:
            logger.warning("Failed to decode depth compressed image")
            return None, ts

        if decoded.dtype.name == "uint16":
            return Image(data=decoded, format=ImageFormat.DEPTH16), ts

        if decoded.dtype.name == "float32":
            return Image(data=decoded, format=ImageFormat.DEPTH), ts

        if decoded.dtype.name == "uint8":
            cfg = self.config
            if (
                isinstance(cfg, GO2RealSenseROS2CompressedBridgeConfig)
                and cfg.warn_on_uint8_depth
                and not self._warned_uint8_depth
            ):
                logger.warning(
                    "Depth decoded as uint8; pointcloud quality may be degraded",
                    topic=self.config.depth_topic,
                )
                self._warned_uint8_depth = True
            depth_float = decoded.astype("float32")
            return Image(data=depth_float, format=ImageFormat.DEPTH), ts

        logger.warning(
            "Unsupported depth dtype",
            dtype=str(decoded.dtype),
            topic=self.config.depth_topic,
        )
        return None, ts


class GO2RealSenseTCPBridge(_GO2RealSenseROS2Base):
    """TCP ingress for RGB-D + camera info.

    Protocol: each frame is a 4-byte big-endian length prefix + UTF-8 JSON body.

    Supported JSON messages:
    - RGB/Depth:
      {
        "type": "rgb" | "depth",
        "ts": 1712048701.123,
        "dtype": "uint8" | "uint16" | "float32",
        "shape": [H, W, C] | [H, W],
        "data_b64": "..."
      }
    - CameraInfo:
      {
        "type": "camera_info",
        "ts": 1712048701.123,
        "height": 480,
        "width": 848,
        "distortion_model": "plumb_bob",
        "D": [...],
        "K": [...],
        "R": [...],
        "P": [...]
      }
    """

    default_config = GO2RealSenseTCPBridgeConfig

    def __init__(self, *args, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(*args, **kwargs)
        self._server_sock: socket.socket | None = None
        self._tcp_thread: threading.Thread | None = None

    @rpc
    def start(self) -> None:
        super().start()

        if not self.config.enabled:
            logger.info("GO2RealSenseTCPBridge disabled by config")
            return

        cfg = self.config
        if not isinstance(cfg, GO2RealSenseTCPBridgeConfig):
            logger.warning("Invalid config type for GO2RealSenseTCPBridge")
            return

        self._stop_event.clear()
        self._server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server_sock.bind((cfg.tcp_host, cfg.tcp_port))
        self._server_sock.listen(1)
        self._server_sock.settimeout(cfg.accept_timeout_sec)

        self._tcp_thread = threading.Thread(target=self._tcp_loop, daemon=True)
        self._tcp_thread.start()

        logger.info(
            "GO2RealSenseTCPBridge started",
            tcp_host=cfg.tcp_host,
            tcp_port=cfg.tcp_port,
        )

    @rpc
    def stop(self) -> None:
        self._stop_event.set()

        if self._server_sock is not None:
            try:
                self._server_sock.close()
            except OSError:
                pass
            self._server_sock = None

        if self._tcp_thread is not None:
            self._tcp_thread.join(timeout=1.0)
            self._tcp_thread = None

        super().stop()

    def _register_image_subscriptions(self, node: NodeT) -> None:
        del node

    def _decode_rgb(self, msg: Any) -> tuple[Image | None, float]:
        del msg
        return None, time.time()

    def _decode_depth(self, msg: Any) -> tuple[Image | None, float]:
        del msg
        return None, time.time()

    def _tcp_loop(self) -> None:
        while not self._stop_event.is_set():
            sock = self._server_sock
            if sock is None:
                return

            try:
                conn, addr = sock.accept()
            except socket.timeout:
                continue
            except OSError:
                return

            logger.info("TCP bridge client connected", peer=f"{addr[0]}:{addr[1]}")
            with conn:
                conn.settimeout(1.0)
                self._handle_client(conn)

            logger.info("TCP bridge client disconnected")

    def _handle_client(self, conn: socket.socket) -> None:
        while not self._stop_event.is_set():
            try:
                header = self._recv_exact(conn, 4)
            except socket.timeout:
                continue
            except (ConnectionError, OSError):
                return

            if header is None:
                return

            msg_len = struct.unpack(">I", header)[0]
            if msg_len <= 0 or msg_len > 256 * 1024 * 1024:
                logger.warning("Invalid TCP frame length", frame_len=msg_len)
                return

            try:
                payload = self._recv_exact(conn, msg_len)
            except socket.timeout:
                continue
            except (ConnectionError, OSError):
                return

            if payload is None:
                return

            self._handle_payload(payload)

    def _handle_payload(self, payload: bytes) -> None:
        try:
            obj = json.loads(payload.decode("utf-8"))
        except Exception as exc:
            logger.warning("Failed to parse TCP JSON payload", error=str(exc))
            return

        if not isinstance(obj, dict):
            logger.warning("TCP payload must be JSON object")
            return

        msg_type = str(obj.get("type", "")).lower()
        ts = float(obj.get("ts", time.time()))

        if msg_type == "camera_info":
            cam_info = self._parse_camera_info(obj, ts)
            if cam_info is not None:
                self._publish_camera_info(cam_info, ts)
            return

        if msg_type == "rgb":
            img = self._parse_image(obj, default_format=ImageFormat.RGB)
            if img is not None:
                self._publish_color(img, ts)
            return

        if msg_type == "depth":
            img = self._parse_depth_image(obj)
            if img is not None:
                self._publish_depth(img, ts)
            return

        if msg_type == "tf_static":
            self._publish_tf_static_from_tcp(obj)
            return

        logger.warning("Unsupported TCP message type", msg_type=msg_type)

    @staticmethod
    def _map_camera_frame(frame: str) -> str:
        if frame == "camera_link":
            return "realsense_link"
        if frame.startswith("camera_"):
            suffix = frame[len("camera_") :]
            return f"realsense_{suffix}"
        return frame

    def _publish_tf_static_from_tcp(self, obj: dict[str, Any]) -> None:
        raw_transforms = obj.get("transforms")
        if not isinstance(raw_transforms, list):
            return

        transforms: list[Transform] = []
        has_base_to_realsense = False
        ts_now = float(obj.get("ts", time.time()))

        for item in raw_transforms:
            if not isinstance(item, dict):
                continue

            frame_id = str(item.get("frame_id", "")).strip()
            child_frame_id = str(item.get("child_frame_id", "")).strip()
            if not frame_id or not child_frame_id:
                continue

            mapped_frame_id = self._map_camera_frame(frame_id)
            mapped_child_frame_id = self._map_camera_frame(child_frame_id)

            # base_link → realsense_link must use the configured D455 mount offset,
            # not whatever ROS2 sends (which reflects the built-in camera_link position).
            if mapped_frame_id == self.config.base_frame_id and mapped_child_frame_id == self.config.realsense_frame_id:
                has_base_to_realsense = True
                transforms.append(
                    Transform(
                        translation=Vector3(
                            self.config.realsense_mount_x_m,
                            self.config.realsense_mount_y_m,
                            self.config.realsense_mount_z_m,
                        ),
                        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
                        frame_id=self.config.base_frame_id,
                        child_frame_id=self.config.realsense_frame_id,
                        ts=float(item.get("ts", ts_now)),
                    )
                )
                continue

            translation = item.get("translation", {})
            rotation = item.get("rotation", {})

            try:
                tf = Transform(
                    translation=Vector3(
                        float(translation.get("x", 0.0)),
                        float(translation.get("y", 0.0)),
                        float(translation.get("z", 0.0)),
                    ),
                    rotation=Quaternion(
                        float(rotation.get("x", 0.0)),
                        float(rotation.get("y", 0.0)),
                        float(rotation.get("z", 0.0)),
                        float(rotation.get("w", 1.0)),
                    ),
                    frame_id=mapped_frame_id,
                    child_frame_id=mapped_child_frame_id,
                    ts=float(item.get("ts", ts_now)),
                )
            except Exception:
                continue

            transforms.append(tf)

        # If ROS2 /tf_static didn't include base_link → camera_link at all, add it.
        if not has_base_to_realsense:
            transforms.append(
                Transform(
                    translation=Vector3(
                        self.config.realsense_mount_x_m,
                        self.config.realsense_mount_y_m,
                        self.config.realsense_mount_z_m,
                    ),
                    rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
                    frame_id=self.config.base_frame_id,
                    child_frame_id=self.config.realsense_frame_id,
                    ts=ts_now,
                )
            )

        if not transforms:
            return

        self.tf_static.publish(TFMessage(*transforms))

    def _parse_camera_info(self, obj: dict[str, Any], ts: float) -> CameraInfo | None:
        try:
            return CameraInfo(
                height=int(obj.get("height", 0)),
                width=int(obj.get("width", 0)),
                distortion_model=str(obj.get("distortion_model", "")),
                D=[float(x) for x in obj.get("D", [])],
                K=[float(x) for x in obj.get("K", [0.0] * 9)],
                R=[float(x) for x in obj.get("R", [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])],
                P=[float(x) for x in obj.get("P", [0.0] * 12)],
                ts=ts,
            )
        except Exception as exc:
            logger.warning("Invalid camera_info payload", error=str(exc))
            return None

    def _parse_image(self, obj: dict[str, Any], default_format: ImageFormat) -> Image | None:
        try:
            dtype = np.dtype(str(obj["dtype"]))
            shape = tuple(int(x) for x in obj["shape"])
            data = base64.b64decode(str(obj["data_b64"]))
            arr = np.frombuffer(data, dtype=dtype)
            arr = arr.reshape(shape)
        except Exception as exc:
            logger.warning("Invalid image payload", error=str(exc))
            return None

        return Image(data=arr, format=default_format)

    def _parse_depth_image(self, obj: dict[str, Any]) -> Image | None:
        img = self._parse_image(obj, default_format=ImageFormat.DEPTH)
        if img is None:
            return None

        if img.data.dtype == np.uint16:
            img.format = ImageFormat.DEPTH16
        else:
            img.format = ImageFormat.DEPTH
        return img

    @staticmethod
    def _recv_exact(conn: socket.socket, n: int) -> bytes | None:
        buf = bytearray()
        while len(buf) < n:
            chunk = conn.recv(n - len(buf))
            if not chunk:
                return None
            buf.extend(chunk)
        return bytes(buf)


go2_realsense_ros2_bridge = GO2RealSenseROS2RawBridge.blueprint
go2_realsense_ros2_raw_bridge = GO2RealSenseROS2RawBridge.blueprint
go2_realsense_ros2_compressed_bridge = GO2RealSenseROS2CompressedBridge.blueprint
go2_realsense_tcp_bridge = GO2RealSenseTCPBridge.blueprint
