## Plan: Go2外接深度相机回传全链路（Phase 1: RealSense优先）

目标是在现有dimOS框架内，为Go2栈接入外接RealSense，打通深度图、相机内参、点云三类数据的发布与回传，并同时支持内部模块消费、Foxglove可视化与远端服务转发。方案优先复用现有相机模块与桥接模块，避免在Go2连接层重复造轮子。

当前约束（你已确认）：
- Phase 1 只做 RealSense，不做 ZED。
- 数据通过 ROS2 读取，固定使用以下 3 个 topic：
	- rgb_topic: "/camera/camera/color/image_raw_compressed"
	- depth_topic: "/camera/camera/aligned_depth_to_color/image_raw_compressed"
	- camera_info_topic: "/camera/camera/aligned_depth_to_color/camera_info"

## Phase 1 落地包（已冻结）

### 1) 配置冻结表

| 项目 | 固定值 | 说明 |
|---|---|---|
| 硬件范围 | RealSense only | 本阶段不接入 ZED |
| ROS2 RGB Topic | /camera/camera/color/image_raw_compressed | 彩色输入 |
| ROS2 Depth Topic | /camera/camera/aligned_depth_to_color/image_raw_compressed | 对齐深度输入 |
| ROS2 CameraInfo Topic | /camera/camera/aligned_depth_to_color/camera_info | 内参输入 |
| 回传契约 | color_image, depth_image, camera_info, depth_camera_info（必选）；pointcloud（可选） | dimos 内部统一输出 |
| 帧率目标 | 中等帧率，优先稳定 | 先稳定后提速 |

### 2) 字段映射冻结

| ROS2 输入 | dimos 输出 | 格式/约束 |
|---|---|---|
| rgb_topic | color_image | ImageFormat.RGB |
| depth_topic | depth_image | 优先保持 uint16 深度精度（用于点云） |
| camera_info_topic | camera_info | CameraInfo.K/P/D 保持原始内参 |
| camera_info_topic | depth_camera_info | 与 depth 对齐后的内参 |
| color_image + depth_image + depth_camera_info | pointcloud（可选） | 使用 PointCloud2.from_rgbd()，默认关闭按需开启 |

### 3) 风险结论（Phase 1 必做）

1. 你的 depth_topic 使用 compressed 路径，存在深度精度风险；必须先确认解码后数据类型与单位是否可用于点云。
2. 若解码后不是可用的深度数值（例如被压成不可逆 8-bit 伪彩），则需要在不改总体方案的前提下调整为可保真深度话题。
3. 任何 topic 变更都记录在本文件，不临时口头变更。

### 4) 执行步骤（本周可直接照做）

1. Topic 连通性检查（ROS2 CLI）：
	- ros2 topic list | grep /camera/camera
	- ros2 topic hz /camera/camera/color/image_raw_compressed
	- ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw_compressed
	- ros2 topic hz /camera/camera/aligned_depth_to_color/camera_info
2. 语义检查：
	- RGB 可以稳定解码成彩色图。
	- Depth 解码后仍是可计算深度，不是仅可视化伪彩图。
	- CameraInfo 的分辨率、K 与 depth 对齐。
3. 契约检查：
	- 输出 4 类必选流：color_image/depth_image/camera_info/depth_camera_info；pointcloud 为可选。
4. 验收阈值记录：
	- 记录目标帧率、允许抖动、容忍丢帧率、稳定性观察时长。

### 5) Phase 1 验收记录模板

- [x] RealSense-only 范围冻结
- [x] 三个 ROS2 topic 连通
- [x] RGB 语义正确
- [x] Depth 精度可用于点云
- [x] CameraInfo 对齐正确
- [x] dimos 五类输出契约冻结
- [x] 验收指标冻结（fps/稳定性/失败判定）

执行记录：
- 日期：2026-04-02
- 执行人：steve
- 结论：Phase 1 通过（ROS2 topic 连通性与语义确认通过）。
- 阻塞项：无。
- 下一步：进入 Phase 2（Go2 蓝图集成 RealSense 并输出 4 类必选流，pointcloud 可选）。

### Phase Gate

- Gate P1: PASS
- 允许进入 Phase 2 开发与联调。

## Phase 2 改造清单（已开始实现）

### Latest Progress (2026-04-02)

- 已新增三种可插拔输入模式：raw / compressed / tcp。
- 已实现 ROS2 -> TCP forwarder，并与 dimos TCP bridge 联通。
- 已完成端到端实测：ROS2 topics -> TCP -> dimos color/depth。
- 当前需求已对齐：不需要点云，pointcloud 默认关闭（可配置开启）。
- 快速验证实测结果：`counts={'color': 80, 'depth': 73}`，`PASS`。

### A. 模块改造清单

1. 新增 Go2-RealSense ROS2 适配模块：
	- 订阅固定 3 个 ROS2 topic（rgb/depth/camera_info）。
	- 解码 compressed RGB 与 compressed Depth。
	- 发布 color_image、depth_image、camera_info、depth_camera_info（必选）；pointcloud（可选）。
2. 点云生成策略（可选能力）：
	- 使用 PointCloud2.from_rgbd()。
	- 支持点云发布频率限制与最大深度截断。
    - 默认关闭点云生成（enable_pointcloud=false），按需开启。
3. 风险防护：
	- depth 解码为 uint8 时告警并记录（防止误把可视化深度图当几何深度）。

### B. 蓝图改造清单

1. 在 Go2 基础蓝图接入新模块。
2. Foxglove 通道中补充 depth_image（必选）和 pointcloud（可选）。
3. 增加可插拔开关：
	- DIMOS_GO2_REALSENSE_INPUT=raw（默认，适配 RealSense 原始话题）
	- DIMOS_GO2_REALSENSE_INPUT=compressed（启用压缩解码模块）
	- DIMOS_GO2_REALSENSE_INPUT=tcp（启用 TCP bridge 输入）

### C. 已实现状态（2026-04-02）

- [x] 新增模块文件并完成 ROS2 订阅与消息转换。
- [x] 完成 RGB/Depth 解码、CameraInfo 映射；PointCloud 可选生成。
- [x] 接入 Go2 基础蓝图。
- [x] 补充 Foxglove depth 通道；pointcloud 通道按需启用。
- [x] Raw/Compressed 可插拔切换开关。
- [x] TCP 模式端到端联调通过（color/depth）。
- [x] ROS2 -> TCP forwarder 脚本完成并验证。
- [x] 点云默认关闭（满足当前需求）。
- [ ] 性能调参（fps、带宽、CPU）

### Quick Validation

单命令端到端验证（ROS2 topics -> TCP -> dimos color/depth）：

```sh
source /opt/ros/humble/setup.bash && source .venv/bin/activate && python dimos/robot/unitree/go2/demo_test_realsense_tcp_e2e.py --duration 6 --forwarder-python /usr/bin/python3
```

预期输出包含：
- `counts={'color': N, 'depth': M}` 且 `N > 0, M > 0`
- `PASS: color/depth stream received`

已验证样例（2026-04-02）：
- `counts={'color': 80, 'depth': 73}`
- `PASS: color/depth stream received`

## 当前测试方法

### 方法 A：一键端到端测试（推荐）

适用：验证当前主链路（ROS2 topics -> TCP -> dimos color/depth）。

```sh
source /opt/ros/humble/setup.bash && source .venv/bin/activate && python dimos/robot/unitree/go2/demo_test_realsense_tcp_e2e.py --duration 6 --forwarder-python /usr/bin/python3
```

通过标准：
- 输出包含 `counts={'color': N, 'depth': M}`，且 `N > 0`、`M > 0`
- 输出 `PASS: color/depth stream received`

### 方法 B：分步联调（定位问题用）

1. 启动 TCP bridge：

```sh
source .venv/bin/activate && python dimos/robot/unitree/go2/demo_realsense_tcp_bridge_only.py
```

2. 启动 ROS2 -> TCP forwarder（新终端）：

```sh
source /opt/ros/humble/setup.bash && /usr/bin/python3 dimos/robot/unitree/go2/demo_ros2_to_realsense_tcp_forwarder.py --host 127.0.0.1 --port 9966 --rgb-topic /camera/camera/color/image_raw --depth-topic /camera/camera/aligned_depth_to_color/image_raw --camera-info-topic /camera/camera/aligned_depth_to_color/camera_info
```

3. 统计 dimos 输出 color/depth（新终端）：

```sh
source .venv/bin/activate && python - <<'PY'
import time
from dimos.protocol.pubsub.impl.lcmpubsub import LCM, Topic
from dimos.msgs.sensor_msgs.Image import Image
counts = {"color": 0, "depth": 0}
l = LCM(); l.start()
u1 = l.subscribe(Topic('/color_image', Image), lambda m, t: counts.__setitem__('color', counts['color'] + 1))
u2 = l.subscribe(Topic('/depth_image', Image), lambda m, t: counts.__setitem__('depth', counts['depth'] + 1))
t_end = time.time() + 6.0
while time.time() < t_end:
	time.sleep(0.1)
u1(); u2(); l.stop()
print(counts)
PY
```

通过标准：`color > 0` 且 `depth > 0`。

### 方法 C：可插拔模式回归测试

适用：验证输入模式切换不破坏链路。

1. raw 模式：

```sh
export DIMOS_GO2_REALSENSE_INPUT=raw
```

2. compressed 模式：

```sh
export DIMOS_GO2_REALSENSE_INPUT=compressed
```

3. tcp 模式：

```sh
export DIMOS_GO2_REALSENSE_INPUT=tcp
```

每次切换后，至少执行一次“方法 A”或“方法 B”的统计验证。

### 备注

- 当前需求下 pointcloud 是 optional，默认关闭。
- 如果只验当前目标链路，优先看 color/depth 计数即可。

**Steps**
1. Phase 1 - 需求冻结与接口对齐
1.1 冻结硬件范围：仅接入 RealSense，ZED 延后到 Phase 1 验收后。  
1.2 冻结 ROS2 输入 topic：rgb/depth/camera_info 仅使用上文 3 个固定 topic，不做多源适配。  
1.3 定义回传契约：必选包含 color_image、depth_image、camera_info、depth_camera_info；pointcloud 为可选，并约定中等帧率基线。  
1.4 确认远端回传策略：优先复用现有 WebSocket/Foxglove 桥接，不新增私有协议。  
1.5 风险前置：验证 depth 压缩 topic 的编码和深度单位是否满足点云计算要求（避免精度丢失）。

2. Phase 2 - 蓝图集成外接深度相机（核心改造）
2.1 在Go2蓝图中接入可配置相机模块（RealSense/ZED二选一或可切换），并将输出接入现有总线。  
2.2 为深度与点云流配置合适Transport：本机高带宽优先SHM/pSHM，跨进程/跨机可保留LCM桥接。  
2.3 与Go2现有color_image链路并行运行，避免破坏原生WebRTC彩色流（可通过命名区分外接相机与机身相机）。  
*depends on 1*

3. Phase 3 - Foxglove与远端回传
3.1 在FoxgloveBridge中补齐 RealSense 可视化通道：/realsense_color_image、/realsense_depth_image、/realsense_camera_info、/realsense_depth_camera_info；pointcloud 为可选通道。  
3.2 复用已有WebSocket可视化模块或桥接流程，将必要主题转发给远端服务。  
3.3 增加最小化运行说明（命令、端口、topic清单）以便现场调试。  
*depends on 2*

4. Phase 4 - 点云质量与坐标系一致性
4.1 复用DepthCamera实现中的RGBD->PointCloud2流程，确认内参与深度单位一致（DEPTH16/DEPTH）。  
4.2 校验camera_link、optical_frame、base_link之间TF，保证点云在Go2坐标系下方向与尺度正确。  
4.3 增加点云下采样与发布频率限制，平衡稳定性与带宽。  
*parallel with 3 after 2*

5. Phase 5 - 测试与验收
5.1 单模块验证：相机模块是否稳定产出depth_image与camera_info。  
5.2 集成验证：Go2蓝图启动后，内部模块可消费深度/点云并保持原有能力不回归。  
5.3 可视化验证：Foxglove端可见深度图与点云，远端服务可持续收到数据。  
5.4 压测验证：中等帧率下CPU/带宽/延迟满足预期，必要时调整分辨率、压缩与采样率。  
*depends on 3 and 4*

**Phase 1 Definition of Done（执行清单）**
1. 需求范围签字完成：文档中明确 Phase 1 = RealSense only。
2. ROS2 topic 连通性确认：3 个固定 topic 均可持续读到消息。
3. 话题语义确认：
	- rgb_topic 可解码为彩色图像。
	- depth_topic 可解码并保留可用于点云的深度信息。
	- camera_info_topic 的内参与 depth 对齐关系一致。
4. dimos 输出契约确认：映射到 color_image/depth_image/camera_info/depth_camera_info（必选）与 pointcloud（可选）的字段定义冻结。
5. 验收指标冻结：中等帧率目标、稳定性观测窗口、失败判定条件全部记录。

**Relevant files**
- /home/steve/dimos/dimos/robot/unitree/go2/blueprints/basic/unitree_go2_basic.py — Go2基础蓝图接线入口，新增外接相机与流路由优先在此完成。
- /home/steve/dimos/dimos/robot/unitree/go2/blueprints/smart/unitree_go2.py — 智能蓝图组合层，确认新增流不会破坏mapping/navigation栈。
- /home/steve/dimos/dimos/hardware/sensors/camera/module.py — 通用相机封装层，复用硬件抽象与发布模式。
- /home/steve/dimos/dimos/hardware/sensors/camera/realsense/camera.py — RealSense深度、内参、点云标准实现模板。
- /home/steve/dimos/dimos/msgs/sensor_msgs/Image.py — 深度图编码与格式约束（DEPTH/DEPTH16）。
- /home/steve/dimos/dimos/msgs/sensor_msgs/CameraInfo.py — 相机内参与帧信息消息定义。
- /home/steve/dimos/dimos/msgs/sensor_msgs/PointCloud2.py — RGBD生成点云的核心消息与构造路径。
- /home/steve/dimos/dimos/robot/foxglove_bridge.py — Foxglove桥接配置点，补充深度/点云通道。
- /home/steve/dimos/dimos/web/websocket_vis/websocket_vis_module.py — 远端可视化/WebSocket转发可复用入口。

**Verification**
1. 启动Go2相关蓝图后，检查必选主题（depth_image、camera_info、depth_camera_info）有稳定数据；pointcloud 为可选项按需检查。
2. 在Foxglove订阅对应通道，确认深度图灰阶正确、点云方向与尺度正确、无明显跳变。
3. 对远端服务做端到端检查：连接建立、消息持续、断连重连可恢复。
4. 运行现有快速测试集与相关模块测试，确认未引入基础回归。
5. 在目标机器做15-20分钟稳定性运行，记录CPU、内存、带宽与帧率。

**Decisions**
- Included：RealSense接入、深度+内参必选链路、Foxglove与远端回传、性能调优与验收；pointcloud 为可选能力。
- Excluded：ZED接入（Phase 1 不做）、改造Go2机身WebRTC深度流、重写全新远端传输协议、与任务策略无关的导航算法修改。
- 优先策略：先实现并验收 RealSense 通路，再评估是否扩展 ZED。

**Further Considerations**
1. 设备并存策略：Option A 仅启用单路外接深度相机（推荐，风险低）；Option B 支持双相机热切换（复杂度高）。
2. 回传带宽策略：Option A 本机SHM+pSHM并在桥接层压缩（推荐）；Option B 全量LCM直传（实现快但带宽压力大）。
3. 远端服务接口：Option A 复用现有WebSocket桥接（推荐）；Option B 新增HTTP批量上传（实现简单但实时性差）。

## 启动与可视化操作（当前版本）

### 默认启动命令（按当前偏好）

```sh
dimos --viewer rerun run unitree-go2
```

说明：`viewer` 默认值本来就是 `rerun`，因此可简写为：

```sh
dimos run unitree-go2
```

### 可视化二选一配置（新增）

当前实现是二选一，不会同时启用两种可视化。

- `DIMOS_GO2_VIS_BACKEND=foxglove`：仅启用 Foxglove（默认）
- `DIMOS_GO2_VIS_BACKEND=rerun`：仅启用 Rerun

说明：该二选一开关在 `--viewer foxglove` 路径下生效，用于在同一启动命令中切换可视化后端。

### 一键端到端（推荐）

```sh
source /opt/ros/humble/setup.bash && source .venv/bin/activate && python dimos/robot/unitree/go2/demo_test_realsense_tcp_e2e.py --duration 6 --forwarder-python /usr/bin/python3
```

通过标准：
- 输出包含 `counts={'color': N, 'depth': M}`，且 `N > 0`、`M > 0`
- 输出 `PASS: color/depth stream received`

### 正式联调（Foxglove）

1. 终端 A：启动 dimos（TCP 输入模式 + Foxglove 后端）

```sh
source /home/steve/dimos/.venv/bin/activate
export DIMOS_GO2_REALSENSE_INPUT=tcp
export DIMOS_GO2_VIS_BACKEND=foxglove
dimos --viewer foxglove run unitree-go2-basic --daemon
```

2. 终端 B：启动 ROS2 -> TCP 转发

```sh
source /opt/ros/humble/setup.bash
/usr/bin/python3 /home/steve/dimos/dimos/robot/unitree/go2/demo_ros2_to_realsense_tcp_forwarder.py --host 127.0.0.1 --port 9966 --rgb-topic /camera/camera/color/image_raw --depth-topic /camera/camera/aligned_depth_to_color/image_raw --camera-info-topic /camera/camera/aligned_depth_to_color/camera_info
```

3. 打开 Foxglove 并连接：`ws://127.0.0.1:8765`

4. 在 Foxglove 订阅以下 RealSense 可视化话题：
- `/realsense_color_image`
- `/realsense_depth_image`
- `/realsense_camera_info`
- `/realsense_depth_camera_info`

5. 停止流程：

```sh
dimos stop --force
```

6. 通过标准（Foxglove）：
- Foxglove 可连接 `ws://127.0.0.1:8765`
- `/realsense_color_image`、`/realsense_depth_image`、`/realsense_camera_info`、`/realsense_depth_camera_info` 均有持续更新
- 画面稳定，无明显卡死/跳变

### 正式联调（Rerun）

1. 终端 A：启动 dimos（Rerun）

```sh
dimos --viewer rerun run unitree-go2
```

2. 终端 B：启动 ROS2 -> TCP 转发

```sh
source /opt/ros/humble/setup.bash
/usr/bin/python3 /home/steve/dimos/dimos/robot/unitree/go2/demo_ros2_to_realsense_tcp_forwarder.py --host 127.0.0.1 --port 9966 --rgb-topic /camera/camera/color/image_raw --depth-topic /camera/camera/aligned_depth_to_color/image_raw --camera-info-topic /camera/camera/aligned_depth_to_color/camera_info
```

3. 检查 Rerun 服务是否起来

```sh
ss -tlnp | grep -E "9877|9090|9966"
dimos log -f | grep -i rerun
```

4. 打开 Rerun：
- 浏览器访问：http://127.0.0.1:9090
- 页面加载后，点击左侧 Sources 面板的 **"+"** 按钮
- 选择 **"Open file or URI"**，粘贴以下地址并确认：
  ```
  rerun+http://127.0.0.1:9876/proxy
  ```
- 注意：URL 参数方式（`?url=rerun+grpc://...`）不可用，必须通过 Sources "+" 手动输入

5. 在 Rerun 中检查以下实体有持续更新：
- `world/realsense_color_image`
- `world/realsense_depth_image`
- `world/realsense_camera_info`
- `world/realsense_depth_camera_info`

6. 验证 RealSense TF 关系（新增）：

先看 `/tf_static` 是否有 RealSense 相关帧（当前只需要静态 TF，不需要 `/tf`）：

说明：TF 关系来源为 ROS2 `/tf_static` 透传，不在 dimos 侧额外生成挂载 TF。

```sh
dimos topic echo /tf_static
```

本次外参修正（D455）：
- 到狗背高度：`0.21 m`
- 相对原本相机安装位：沿机体后向偏移 `0.25 m`

通过标准（至少应看到以下链路中的关键关系）：
- `base_link -> realsense_link`
- `realsense_link -> realsense_depth_frame`
- `realsense_depth_frame -> realsense_depth_optical_frame`
- `realsense_link -> realsense_color_frame`
- `realsense_color_frame -> realsense_color_optical_frame`

可选快速过滤（输出较多时使用）：

```sh
dimos topic echo /tf_static | grep -E "realsense_|base_link"
```

7. 停止流程：

```sh
dimos stop --force
```

8. 通过标准（Rerun）：
- Rerun 页面可打开并持续刷新
- `world/realsense_*` 相关实体持续更新
- `/tf_static` 中可观测到 RealSense 的链路关系
- 无明显卡死/崩溃日志（`dimos log -f`）

### Rerun 端口说明（已验证，2026-04-03）

| 端口 | 用途 |
|------|------|
| `9090` | Rerun Web Viewer HTTP 服务 |
| `9876` | Rerun gRPC proxy（数据流端口） |
| `9966` | TCP bridge（RealSense 输入） |

连接地址（固定）：`rerun+http://127.0.0.1:9876/proxy`  
连接方式：浏览器打开 `http://127.0.0.1:9090` → Sources **"+"** → **"Open file or URI"** → 粘贴上方地址。

### 快速切换检查（二选一是否生效）

1. 设置 `DIMOS_GO2_VIS_BACKEND=foxglove` 启动：应只有 Foxglove 通路可用。
2. 设置 `DIMOS_GO2_VIS_BACKEND=rerun` 启动：应只有 Rerun 通路可用。
3. 两次都保持 `DIMOS_GO2_REALSENSE_INPUT=tcp`，确保输入链路一致，仅对比可视化后端。

---

## Phase 2 联调总结（2026-04-02 完成）

### 验收结果

| 话题 | 帧率 | 状态 |
|------|------|------|
| `/color_image` (Go2 WebRTC) | ~14 Hz | ✅ 正常，无冲突 |
| `/realsense_color_image` | ~14 Hz | ✅ 正常 |
| `/realsense_depth_image` | ~11.6 Hz | ✅ 正常 |
| `/realsense_camera_info` | ~6.5 Hz | ✅ 正常 |
| `/realsense_depth_camera_info` | ~6.5 Hz | ✅ 正常 |
| `/lidar` | ~5.4 Hz | ✅ 正常 |
| `/tf_static` | 静态（latched） | ✅ 正常 |

TF 树：`world → base_link → camera_link → camera_optical`，RealSense 帧也已接入。
当前 D455 外参：到狗背高度 `0.21 m`，相对原安装位沿机体后向偏移 `0.25 m`。

### Bug 修复记录

#### Bug 1：Linux 上 shm_channels 阻断 LCM 图像发布

- **现象**：Foxglove 中 `/color_image` 无数据，`5.36 Hz` 消失。
- **根因**：`LCMFoxgloveBridge` 中 `shm_channels` 会让 SHM 线程先注册话题，LCM 自动发现时发现已注册就跳过 → 图像永不转发到 Foxglove。
- **修复**：`unitree_go2_basic.py` 中 Linux 下 `shm_channels=[]`。
- **文件**：`dimos/robot/unitree/go2/blueprints/basic/unitree_go2_basic.py`

#### Bug 2：`/color_image` 被 RealSense bridge 与 Go2 WebRTC 双重发布

- **现象**：Go2 WebRTC 的机身摄像头画面被 RealSense 内容破坏（或互相覆盖）。
- **根因**：`_GO2RealSenseROS2Base` 声明了 `color_image: Out[Image]` 并在 `_publish_color()` 中向 `/color_image` 发布，与 `GO2Connection` 的同名流冲突。`depth_image`、`camera_info` 同理。
- **修复**：
  1. 移除 `_GO2RealSenseROS2Base` 中的 `color_image`、`depth_image`、`camera_info` Out 流声明。
  2. `_publish_color()` 只发布到 `realsense_color_image`。
  3. `_publish_depth()` 只发布到 `realsense_depth_image`。
  4. `_publish_camera_info()` 只发布到 `realsense_camera_info` / `realsense_depth_camera_info` / `depth_camera_info`（保留 `depth_camera_info` 供点云生成使用）。
- **文件**：`dimos/robot/unitree/go2/realsense_ros2_bridge.py`

#### Bug 3：stale dimos forkserver 进程占用端口 8765

- **现象**：`dimos stop --force` 后再启动，Foxglove 提示 Connection failed；port 8765 仍被旧进程占用。
- **根因**：`dimos stop` 只终止 supervisor 进程，forkserver worker 进程（含 FoxgloveBridge 线程）不受控。
- **修复（操作规程）**：每次重启前务必执行：
  ```sh
  ps aux | grep -E "dimos|python3.*forkserver" | grep -v grep | awk '{print $2}' | xargs kill -9 2>/dev/null
  ```

#### Bug 4：`GO2RealSenseTCPBridge` 缺少 `tf_static` Out 流声明

- **现象**：转发器连接后立即崩溃：`AttributeError: 'GO2RealSenseTCPBridge' object has no attribute 'tf_static'`。
- **根因**：`_publish_tf_static_from_tcp` 调用 `self.tf_static.publish(...)` 但 `_GO2RealSenseROS2Base` 从未声明 `tf_static: Out[TFMessage]`。
- **修复**：
  1. 在 `realsense_ros2_bridge.py` 中添加 `from dimos.msgs.tf2_msgs.TFMessage import TFMessage` 导入。
  2. 在 `_GO2RealSenseROS2Base` 的 Out 流组中添加 `tf_static: Out[TFMessage]`。
  3. 将发布调用从 `self.tf_static.publish(*transforms)` 修正为 `self.tf_static.publish(TFMessage(*transforms))`。
- **文件**：`dimos/robot/unitree/go2/realsense_ros2_bridge.py`

#### Bug 5：Rerun 3D 世界中 RealSense 相机不随机器人移动

- **现象**：机器人移动时，Rerun 3D 视图中 RealSense 相机锥体（frustum）保持在原点不动。
- **根因 A**：`/tf_static` 上的 TF 变换在 Rerun 中未使用 `static=True` 记录，导致它们只在接收时刻存在。随着时间推进，Rerun 在当前时间戳找不到这些变换，TF 链断裂，RealSense 与 `base_link` 失去连接。
- **根因 B**：`base_link → realsense_link` 的位移直接透传自 ROS2 `/tf_static`（其中记录的是 Go2 内置摄像头的位置 x=0.30m），而 D455 实际安装位置（x=0.05m, z=0.21m）完全不同。
- **修复 A**：在 `RerunBridgeModule` 配置中新增 `static_globs: list[Glob | str]`。匹配该列表的实体路径在记录时使用 `static=True`，保证变换在整个时间轴上持续生效。在 Go2 蓝图中将 `"world/tf_static"` 加入 `static_globs`。
- **修复 B**：在 `_publish_tf_static_from_tcp` 中，`base_link → realsense_link` 的位移强制使用配置中的 D455 外参（`realsense_mount_x_m=0.05, y=0.0, z=0.21`），忽略 ROS2 原始值。若 ROS2 `/tf_static` 中未包含该变换，也会自动补充注入。
- **文件**：`dimos/visualization/rerun/bridge.py`、`dimos/robot/unitree/go2/blueprints/basic/unitree_go2_basic.py`、`dimos/robot/unitree/go2/realsense_ros2_bridge.py`

### 当前代码状态（已修改文件）

| 文件 | 改动摘要 |
|------|----------|
| `dimos/robot/unitree/go2/blueprints/basic/unitree_go2_basic.py` | Linux 下 `shm_channels=[]`；Rerun 配置中添加 `static_globs: ["world/tf_static"]` |
| `dimos/robot/unitree/go2/realsense_ros2_bridge.py` | 移除冲突的 `color_image`/`depth_image`/`camera_info` Out 流；`_publish_*` 只写 `realsense_*` 话题；添加 `tf_static: Out[TFMessage]`；`_publish_tf_static_from_tcp` 强制使用配置中的 D455 外参覆盖 `base_link → realsense_link` |
| `dimos/visualization/rerun/bridge.py` | 新增 `static_globs` 配置；匹配的实体路径以 `static=True` 记录到 Rerun |

### 标准重启流程

```sh
# 1. 杀掉所有残留进程
ps aux | grep -E "dimos|python3.*forkserver" | grep -v grep | awk '{print $2}' | xargs kill -9 2>/dev/null
sleep 1

# 2. 启动 dimos（终端 A）
source /home/steve/dimos/.venv/bin/activate
export DIMOS_GO2_REALSENSE_INPUT=tcp
dimos --viewer foxglove --robot-ip 192.168.123.161 run unitree-go2-basic --daemon

# 3. 确认端口就绪
ss -tlnp | grep 8765   # Foxglove WS
ss -tlnp | grep 9966   # TCP bridge

# 4. 启动 ROS2 转发（终端 B，需 RealSense 节点在线）
source /opt/ros/humble/setup.bash
/usr/bin/python3 /home/steve/dimos/dimos/robot/unitree/go2/demo_ros2_to_realsense_tcp_forwarder.py \
  --host 127.0.0.1 --port 9966 \
  --rgb-topic /camera/camera/color/image_raw \
  --depth-topic /camera/camera/aligned_depth_to_color/image_raw \
  --camera-info-topic /camera/camera/aligned_depth_to_color/camera_info

# 5. Foxglove 连接 ws://127.0.0.1:8765
```

### Phase Gate

- Gate P2: **PASS**
- `/color_image`（WebRTC）与 `/realsense_*`（RealSense）并行、无冲突、稳定运行。
- Rerun 3D 世界中 RealSense 相机随机器人移动正确更新位置（Tag: 2026-04-03）。
- 允许进入 Phase 3（点云质量与坐标系一致性验证）。