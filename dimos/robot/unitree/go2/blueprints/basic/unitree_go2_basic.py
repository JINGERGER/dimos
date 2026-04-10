#!/usr/bin/env python3

# Copyright 2025-2026 Dimensional Inc.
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

import platform
import os
from typing import Any

from dimos.constants import DEFAULT_CAPACITY_COLOR_IMAGE
from dimos.core.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.core.transport import pSHMTransport
from dimos.msgs.sensor_msgs.Image import Image
from dimos.protocol.pubsub.impl.lcmpubsub import LCM
from dimos.protocol.service.system_configurator.clock_sync import ClockSyncConfigurator
from dimos.robot.unitree.go2.connection import go2_connection
from dimos.robot.unitree.go2.realsense_ros2_bridge import (
    go2_realsense_ros2_compressed_bridge,
    go2_realsense_ros2_raw_bridge,
    go2_realsense_tcp_bridge,
)
from dimos.web.websocket_vis.websocket_vis_module import websocket_vis

# Mac has some issue with high bandwidth UDP, so we use pSHMTransport for color_image
# actually we can use pSHMTransport for all platforms, and for all streams
# TODO need a global transport toggle on blueprints/global config
_mac_transports: dict[tuple[str, type], pSHMTransport[Image]] = {
    ("color_image", Image): pSHMTransport(
        "color_image", default_capacity=DEFAULT_CAPACITY_COLOR_IMAGE
    ),
}

_transports_base = (
    autoconnect() if platform.system() == "Linux" else autoconnect().transports(_mac_transports)
)


def _select_realsense_bridge() -> Any:
    mode = os.getenv("DIMOS_GO2_REALSENSE_INPUT", "raw").strip().lower()
    if mode == "compressed":
        return go2_realsense_ros2_compressed_bridge()
    if mode == "tcp":
        return go2_realsense_tcp_bridge()
    return go2_realsense_ros2_raw_bridge()


def _select_visual_backend_for_foxglove_mode() -> str:
    """Pick one visualization backend when viewer=foxglove.

    DIMOS_GO2_VIS_BACKEND supports:
    - foxglove (default)
    - rerun
    """
    backend = os.getenv("DIMOS_GO2_VIS_BACKEND", "foxglove").strip().lower()
    if backend in {"foxglove", "rerun"}:
        return backend
    return "foxglove"


def _convert_camera_info(camera_info: Any) -> Any:
    return camera_info.to_rerun(
        image_topic="/world/color_image",
        optical_frame="camera_optical",
    )


def _convert_realsense_camera_info(camera_info: Any) -> Any:
    return camera_info.to_rerun(
        image_topic="/world/realsense_color_image",
        optical_frame="realsense_color_optical_frame",
    )


def _convert_realsense_depth_camera_info(camera_info: Any) -> Any:
    return camera_info.to_rerun(
        image_topic="/world/realsense_depth_image",
        optical_frame="realsense_depth_optical_frame",
    )


def _convert_global_map(grid: Any) -> Any:
    return grid.to_rerun(voxel_size=0.1, mode="boxes")


def _convert_navigation_costmap(grid: Any) -> Any:
    return grid.to_rerun(
        colormap="Accent",
        z_offset=0.015,
        opacity=0.2,
        background="#484981",
    )


def _static_base_link(rr: Any) -> list[Any]:
    return [
        rr.Boxes3D(
            half_sizes=[0.35, 0.155, 0.2],
            colors=[(0, 255, 127)],
            fill_mode="wireframe",
        ),
        rr.Transform3D(parent_frame="tf#/base_link"),
    ]


def _go2_rerun_blueprint() -> Any:
    """Split layout: camera feed + 3D world view side by side."""
    import rerun.blueprint as rrb

    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial2DView(origin="world/color_image", name="Camera"),
            rrb.Spatial3DView(origin="world", name="3D"),
            column_shares=[1, 2],
        ),
    )


rerun_config = {
    "blueprint": _go2_rerun_blueprint,
    # any pubsub that supports subscribe_all and topic that supports str(topic)
    # is acceptable here
    "pubsubs": [LCM()],
    # Static TF transforms must be logged with static=True in Rerun so they persist
    # across the entire timeline. Without this, the transforms only exist at the
    # timestamp when they were first received, and the RealSense camera (or any
    # other static-TF-anchored entity) will not follow the robot as it moves.
    "static_globs": ["world/tf_static"],
    # Custom converters for specific rerun entity paths
    # Normally all these would be specified in their respectative modules
    # Until this is implemented we have central overrides here
    #
    # This is unsustainable once we move to multi robot etc
    "visual_override": {
        "world/camera_info": _convert_camera_info,
        "world/realsense_camera_info": _convert_realsense_camera_info,
        "world/realsense_depth_camera_info": _convert_realsense_depth_camera_info,
        "world/global_map": _convert_global_map,
        "world/navigation_costmap": _convert_navigation_costmap,
    },
    # slapping a go2 shaped box on top of tf/base_link
    "static": {
        "world/tf/base_link": _static_base_link,
    },
}


if global_config.viewer == "foxglove":
    from dimos.robot.foxglove_bridge import foxglove_bridge

    # shm_channels is for SHM-transport topics only (Mac pSHMTransport).
    # On Linux all topics use LCMTransport — listing them in shm_channels
    # causes the SHM thread to claim the topic first, which prevents the
    # LCM auto-discovery from subscribing, so images never reach Foxglove.
    _shm_ch = ["/color_image#sensor_msgs.Image"] if platform.system() != "Linux" else []
    _vis_backend = _select_visual_backend_for_foxglove_mode()
    if _vis_backend == "rerun":
        from dimos.visualization.rerun.bridge import rerun_bridge

        with_vis = autoconnect(
            _transports_base,
            rerun_bridge(viewer_mode="web", **rerun_config),
        )
    else:
        with_vis = autoconnect(
            _transports_base,
            foxglove_bridge(shm_channels=_shm_ch),
        )
elif global_config.viewer.startswith("rerun"):
    from dimos.visualization.rerun.bridge import _resolve_viewer_mode, rerun_bridge

    with_vis = autoconnect(
        _transports_base, rerun_bridge(viewer_mode=_resolve_viewer_mode(), **rerun_config)
    )
else:
    with_vis = _transports_base

unitree_go2_basic = (
    autoconnect(
        with_vis,
        go2_connection(),
        _select_realsense_bridge(),
        websocket_vis(),
    )
    .global_config(n_workers=4, robot_model="unitree_go2")
    .configurators(ClockSyncConfigurator())
)

__all__ = [
    "unitree_go2_basic",
]
