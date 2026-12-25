# AI Segmentation Mask PointCloud ROI Extractor

[English Version](README_en.md) | [中文版本](README.md)

## 1. 仓库定位

这是一个基于 **ROS 2 Humble** 的可组合组件，用于将上游深度图与 AI 分割结果按完全相同的时间戳同步，根据目标类别、置信度、检测框和语义分割掩码生成感兴趣区域（ROI）。

当前版本通过 `enable_removal` 和 `enable_extraction` 独立控制两路功能，默认同时开启：

- **剔除结果**：将膨胀后的 ROI 深度置零并发布剔除深度图；仅 `debug=true` 时额外发布剔除调试点云；
- **提取结果**：仅保留腐蚀后的 ROI 深度，发布提取深度图，并始终以提取点云作为处理终点。

两路分别提供独立耗时：剔除统计到剔除深度图发布完成，提取统计到提取点云发布完成。还可按需发布 YOLO 分割、ROI 剔除和 ROI 提取三路 `rgb8` 图像，供 Foxglove 查看。

## 2. 前置依赖与安装

### 2.1 TROS 前置模块

板端运行依赖由 **TROS Humble** 提供，无需分别克隆 `mipi_cam`、`hobot_stereonet` 或 `hobot_dnn`。统一启动涉及：

```text
mipi_cam
hobot_stereonet
dnn_node
dnn_node_example
hobot_codec
websocket
ai_msgs
hobot_shm
```

检查包是否存在：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash

for pkg in mipi_cam hobot_stereonet dnn_node dnn_node_example \
  hobot_codec websocket ai_msgs hobot_shm foxglove_bridge; do
  ros2 pkg prefix "$pkg"
done
```

### 2.2 模型文件

```bash
ls -l /opt/hobot/model/x5/basic/yolov8_seg_640x640_nv12.bin
ls -l /opt/tros/humble/share/hobot_stereonet/config/DStereoV2.4_int16.bin
```

若缺少 YOLOv8-Seg 模型，可从 [`hobot_model`](https://github.com/D-Robotics/hobot_model/tree/rdkx5) 的 `rdkx5` 分支补齐。

### 2.3 编译本功能包

在包含 `robot_dev_config`、本功能包及依赖的 X5 工作空间根目录执行：

```bash
bash ./robot_dev_config/build.sh -p X5 -s ai_msgs
bash ./robot_dev_config/build.sh -p X5 -s ai_seg_mask_pointcloud_roi_extractor
```

交叉编译环境参考 [RDK 源码安装与交叉编译说明](https://developer.d-robotics.cc/rdk_doc/Robot_development/quick_start/cross_compile)。X5 使用 **Humble + aarch64**，不要混用其他平台或 ROS 版本的产物。

## 3. 使用方式

### 3.1 统一启动（推荐）

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash
source install/local_setup.bash

ros2 launch ai_seg_mask_pointcloud_roi_extractor \
  ai_mask_bringup.launch.py
```

该 Launch 自动启动双 MIPI 相机、StereoNet、YOLOv8-Seg、AI Mask、Web 编码与传输，以及 Foxglove Bridge。默认输入为 `640×352 @ 10 FPS`，模型为 `DStereoV2.4_int16.bin` 和 YOLOv8-Seg；`debug` 和 `enable_rgb_visualization` 默认关闭。

```text
左目图像 ──> YOLOv8-Seg ───────────────┐
左目图像 ──> JPEG → WebSocket           │
双目图像 ──> StereoNet ──> 深度图        │
                                      ▼
                         深度图 + DNN 分割结果
                                      │
                                      ▼
                                  AI Mask
                    ┌───────────────┼────────────────┐
                    ▼               ▼                ▼
              剔除深度/点云     提取深度/点云     按需 RGB 与耗时
```

### 3.2 关键启动参数

| 参数 | 统一 Launch 默认值 | 作用 |
|---|---|---|
| `debug` | `false` | 仅额外发布剔除有效深度掩码和剔除 XYZRGB 调试点云 |
| `enable_removal` | `true` | 独立启用剔除；始终发布剔除深度图，`debug=true` 时额外发布剔除点云 |
| `enable_extraction` | `true` | 独立启用提取；发布提取深度图，并始终生成作为处理终点的提取点云 |
| `enable_web` | `true` | 启动左目 JPEG 编码和 WebSocket 检测/分割显示 |
| `enable_rgb_visualization` | `false` | 允许 RGB 渲染；每一路仍须存在实际订阅者才执行 |
| `web_fps` | `10` | Web 页面图像最大输出帧率 |
| `dilate_iter_num` | `1` | 剔除掩码的膨胀次数；可适当设为 `2` 扩大处理边缘 |
| `erode_iter_num` | `1` | 提取掩码的腐蚀次数，收紧提取边缘；`0` 表示不腐蚀，不影响剔除 |
| `camera_fps` | `10.0` | 双目相机帧率 |
| `camera_device` | `default` | MIPI 相机设备或型号配置 |
| `confidence_threshold_file_path` | `model_classes_config.yaml` | 目标类别与置信度配置 |
| `queue_size` | `10` | 深度图与 DNN 结果同步队列大小 |
| `min_depth` / `max_depth` | `0.0` / `5.0` 米 | 仅限制点云生成的深度范围 |

剔除和提取可独立开关，默认同时开启。`enable_removal`、`enable_extraction`、`dilate_iter_num` 和 `erode_iter_num` 都不是动态参数，修改后需要重启 Launch。剔除使用膨胀后的掩码，提取使用对原始掩码腐蚀后的掩码。

### 3.3 目标类别与置信度

编辑 `config/model_classes_config.yaml`：

```yaml
person: 0.3
bottle: 0.3
cup: 0.3
```

类别名称必须与 DNN 类别列表一致。`config/yolov8segworkconfig.json` 中的 `score_threshold` 也会提前过滤目标，调整灵敏度时应同时检查两处。

### 3.4 Web 查看 YOLOv8-Seg

启动时设置 `enable_web:=true`，然后访问：

```text
http://<板端IP>:8000
```

当前板端地址为：

```text
http://192.168.186.10:8000
```

左目 NV12 图像硬件编码为 `/image` JPEG，网页同时接收 `/hobot_dnn_detection`，叠加检测框和分割 Mask。页面只显示单幅 YOLO-Seg 结果。

如果页面只有检测框，请检查并打开网页中的**分割结果显示开关**。

### 3.5 Foxglove 六宫格可视化

启动时建议设置：

```text
debug:=true
enable_rgb_visualization:=true
```

Foxglove 选择 **Open connection → Foxglove WebSocket**，连接：

```text
ws://192.168.186.10:8765
```

添加三个 **Image** 面板和三个 **3D** 面板，按下表排列：

| 位置 | 显示内容 | Foxglove 话题 |
|---|---|---|
| 上方左侧 | YOLO 检测框与分割渲染 RGB | `/ai_mask/segmentation_rgb` |
| 上方中间 | Mask 剔除 RGB，剔除 ROI 为粉色 | `/ai_mask/roi_removal_rgb` |
| 上方右侧 | Mask 提取 RGB，保留腐蚀后的 ROI，被清除背景为粉色 | `/ai_mask/roi_extraction_rgb` |
| 下方左侧 | StereoNet 原始点云 | `/StereoNetNode/stereonet_pointcloud2` |
| 下方中间 | Mask 剔除点云 | `/filtered_depth_cloud` |
| 下方右侧 | Mask 提取点云 | `/roi/pointclouds` |

六宫格动态效果。上排从左到右：分割 RGB、Mask 剔除 RGB、Mask 提取 RGB；下排从左到右：原始点云、Mask 剔除点云、Mask 提取点云：

![Foxglove 六宫格动图：上排为分割 RGB、Mask 剔除 RGB、Mask 提取 RGB，下排为原始点云、Mask 剔除点云、Mask 提取点云](image/README/foxglove_six_views.gif)

点云设置：

1. 分别展开三个点云话题设置；
2. 将 **Color mode** 设置为 **`BGR (packed)`**；
3. Fixed frame 选择点云消息实际的 `frame_id`，当前通常为 `camera_link`；
4. 三个点云使用独立 3D 面板，便于同时对照原始、剔除和提取结果。

RGB 图像均为 `rgb8`。只有 `enable_rgb_visualization=true` 且对应话题有订阅者时才渲染；无订阅者时不执行该路渲染。


### 3.6 仅启动 AI Mask

若上游深度和 AI 分割节点已经运行：

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash
source install/local_setup.bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor ai_seg_mask_pointcloud_roi_extractor.py
```

## 4. 系统输入与输出

### 输入

| 数据 | 默认话题 | 消息类型 | 说明 |
|---|---|---|---|
| 深度图 | `/StereoNetNode/stereonet_depth` | `sensor_msgs/msg/Image` | `mono16`/`16UC1`，单位毫米 |
| AI 分割结果 | `/hobot_dnn_detection` | `ai_msgs/msg/PerceptionTargets` | 类别、置信度、检测框及语义分割掩码 |
| 模型类别信息 | `/hobot_dnn_detection_info` | `ai_msgs/msg/PerceptionInfo` | 接收首帧后停止订阅 |
| 相机参数 | `/StereoNetNode/stereonet_depth/camera_info` | `sensor_msgs/msg/CameraInfo` | 接收首帧后停止订阅 |
| 左目彩色图 | `/image_left_raw` | `sensor_msgs/msg/Image` | 点云与 RGB 渲染颜色来源，支持 `nv12`、`bgr8`、`rgb8` |

深度图和 DNN 分割结果必须具有完全相同的时间戳，否则不会进入后续处理。

### 输出

| 数据 | 默认话题 | 消息类型 | 发布条件 |
|---|---|---|---|
| ROI 剔除深度图 | `/filtered_depth_img` | `sensor_msgs/msg/Image` | `enable_removal=true`，每帧处理成功后发布 |
| ROI 提取深度图 | `/filtered_depth_img_extraction` | `sensor_msgs/msg/Image` | `enable_extraction=true`，每帧处理成功后发布 |
| 剔除结果有效深度掩码 | `/filtered_depth_mask` | `sensor_msgs/msg/Image` | 剔除开启且 `debug=true` |
| ROI 剔除 XYZRGB 调试点云 | `/filtered_depth_cloud` | `sensor_msgs/msg/PointCloud2` | 剔除开启且 `debug=true` |
| ROI 提取 XYZRGB + 逐点语义点云 | `/roi/pointclouds` | `sensor_msgs/msg/PointCloud2` | `enable_extraction=true`，不受 `debug` 控制 |
| YOLO 分割 RGB | `/ai_mask/segmentation_rgb` | `sensor_msgs/msg/Image` | 参数开启且本话题有订阅者 |
| ROI 剔除 RGB | `/ai_mask/roi_removal_rgb` | `sensor_msgs/msg/Image` | 剔除开启、RGB 参数开启且本话题有订阅者；ROI 为粉色 |
| ROI 提取 RGB | `/ai_mask/roi_extraction_rgb` | `sensor_msgs/msg/Image` | 提取开启、RGB 参数开启且本话题有订阅者；背景为粉色 |
| 剔除 Mask 耗时 | `/ai_mask/removal_latency_ms` | `std_msgs/msg/Float64` | 剔除开启且剔除深度图成功发布 |
| 提取 Mask 耗时 | `/ai_mask/extraction_latency_ms` | `std_msgs/msg/Float64` | 提取开启且提取点云成功发布 |
| Web 左目 JPEG | `/image` | `sensor_msgs/msg/CompressedImage` | 统一 Launch 且 `enable_web=true` |

图像和点云沿用输入深度图的时间戳与 `frame_id`。颜色取自时间戳最接近且误差不超过 `0.1s` 的左目帧；无匹配颜色时点云使用白色，RGB 输出跳过该帧。

提取点云仍使用标准 `sensor_msgs/msg/PointCloud2`，并在 `fields` 和每个点的 `data` 记录中增加语义信息。字段布局如下，`point_step=32` 字节：

| 字段 | 类型 | 偏移量 | 含义 |
|---|---|---:|---|
| `x` / `y` / `z` | `FLOAT32` | 0 / 4 / 8 | 三维坐标，单位米 |
| `rgb` | `FLOAT32` | 16 | 打包 RGB 颜色 |
| `class_id` | `INT32` | 20 | COCO 类别 ID，例如 `person=0`、`bottle=39`、`cup=41`、`chair=56` |
| `confidence` | `FLOAT32` | 24 | 该点所属检测 ROI 的置信度 |
| `instance_id` | `INT32` | 28 | 每帧通过筛选的 ROI 顺序编号，从 0 开始，不承诺跨帧跟踪 |

三个语义字段复用原 XYZRGB 点记录中的对齐空间，不增加每点字节数。相同类别的不同检测框使用不同 `instance_id`；同类 ROI 重叠时，点归属于检测顺序中的第一个匹配 ROI。无法关联到具体 ROI 的点保留坐标和颜色，但使用 `class_id=-1`、`confidence=0.0`、`instance_id=-1` 表示未知语义。剔除调试点云 `/filtered_depth_cloud` 保持原 XYZRGB 格式，不增加这些字段。

两项耗时均使用单调时钟，从同步消息进入 AI Mask 回调开始：剔除耗时在 `/filtered_depth_img` 发布调用完成时结束，不包含剔除调试点云；提取耗时在 `/roi/pointclouds` 发布调用完成时结束。两者都不包含 StereoNet、DNN 推理、后续 RGB 渲染、Foxglove 传输和显示耗时。两路同时开启时，提取耗时包含其终点之前实际执行的剔除处理时间。

## 5. 简化处理流程

```text
深度图 + DNN 分割结果
          │
          ▼
ExactTime 严格时间戳同步
          │
          ▼
按类别和置信度筛选目标
融合检测框与语义分割掩码
生成最终 ROI：剔除掩码膨胀，提取掩码腐蚀
          │
          ├─> 剔除：ROI 深度置零 ──> 剔除深度图 / 剔除点云
          │
          └─> 提取：背景深度置零 ──> 提取深度图 / 提取点云
          │
          └─> 按需 RGB：分割 / 粉色剔除 / 粉色提取
```

## 6. 运行结果验证

```bash
ros2 topic hz /filtered_depth_img
ros2 topic hz /filtered_depth_img_extraction
ros2 topic hz /filtered_depth_cloud
ros2 topic hz /roi/pointclouds
ros2 topic hz /ai_mask/segmentation_rgb
ros2 topic hz /ai_mask/roi_removal_rgb
ros2 topic hz /ai_mask/roi_extraction_rgb
ros2 topic echo /ai_mask/removal_latency_ms --field data
ros2 topic echo /ai_mask/extraction_latency_ms --field data
```

`ros2 topic hz` 会创建订阅，因此会触发对应 RGB 话题的按需渲染。

## 7. 资源占用实测（全部可视化关闭）

以下结果来自 **RDK X5 板端测试**，分别测量 Mask 关闭、仅剔除、仅提取、剔除和提取同时开启四种组合。

> 这些数值是增加逐点语义字段之前的历史结果；当前提取点云会增加 ROI 关联处理，当前版本资源占用需要重新测试。

### 7.1 测试条件

- 每轮正式采样 **180 秒**，每秒一个资源样本，共 **180 个样本**；
- 8 个 CPU 核均使用 `performance` 策略并锁定在 **1500 MHz**，各轮频率最小值、平均值和最大值均为 1500 MHz；
- `debug=false`、`enable_rgb_visualization=false`，不生成剔除调试点云；提取点云是提取模式的正式处理终点，仍正常生成；
- 不启动 Web、Foxglove、JPEG/WebSocket 或 RGB 渲染；
- StereoNet `publish_pcd_enabled=false`、`publish_origin_enable=false`、`publish_visual_enabled=false`；
- MIPI、StereoNet、DNN 和 AI Mask 均以 composable 组件加载到同一个 `perception_container` 多线程组件容器；
- 使用 `640×352` 双目输入，MIPI 输出 **10 FPS**，StereoNet 深度图实际输出约 **10.0 FPS**；模型为 `DStereoV2.4_int16` 和 YOLOv8-Seg，DNN `score_threshold=0.3`，Mask 类别配置为 `person`、`bottle`、`cup`，阈值均为 `0.3`；
- 每轮均通过持续消息验证，并确认 Web、Foxglove、RGB、剔除点云等可视化输出为零消息；每轮结束后检查相关进程完全退出。

CPU 统计对象为本轮测试 Launch 及其后代进程，包含相机、StereoNet、DNN 和 AI Mask，不包含整机其他进程。采用单核 100%、8 核满载 **800%** 的统一口径。由于四个模块共享同一组件容器，不再将容器进程 CPU 作为 AI Mask CPU；推断 Mask CPU 增量 = 各启用模式的应用 CPU 平均 − Mask 关闭基线的应用 CPU 平均。

### 7.2 CPU 与内存占用

| 测试情景 | 应用 CPU 平均 | P95 | 峰值 | 推断 Mask CPU 增量平均 | 系统内存平均 | 系统内存峰值 |
|---|---:|---:|---:|---:|---:|---:|
| Mask 关闭 | 67.56% | 70.02% | 73.00% | — | 457.38 MiB | 460.54 MiB |
| 仅剔除 | 85.79% | 90.00% | 93.00% | 18.23% | 505.64 MiB | 510.39 MiB |
| 仅提取 | 96.53% | 101.00% | 104.00% | 28.97% | 532.89 MiB | 539.32 MiB |
| 剔除和提取同时开启 | 103.94% | 111.00% | 121.00% | 36.38% | 566.86 MiB | 573.38 MiB |

### 7.3 Mask 处理耗时

剔除耗时终点是 `/filtered_depth_img` 发布完成；提取耗时终点是 `/roi/pointclouds` 发布完成，因此两者包含的处理阶段不同。

| 测试情景 | 剔除平均 | 剔除 P95 | 剔除峰值 | 提取平均 | 提取 P95 | 提取峰值 |
|---|---:|---:|---:|---:|---:|---:|
| Mask 关闭 | — | — | — | — | — | — |
| 仅剔除 | 4.164 ms | 5.026 ms | 8.707 ms | — | — | — |
| 仅提取 | — | — | — | 9.501 ms | 11.582 ms | 19.403 ms |
| 剔除和提取同时开启 | 4.164 ms | 5.095 ms | 10.311 ms | 13.216 ms | 16.434 ms | 24.027 ms |





## 8. 使用限制

- 深度图与 DNN 分割结果必须对应相同场景和相机视角。
- 两路输入使用严格时间戳同步，时间戳不同不会共同处理。
- 节点不执行图像畸变校正或 TF 坐标变换。
- 剔除调试点云需要 `debug=true`；提取点云和两路耗时不需要 `debug=true`，由各自功能开关控制。
- 原色点云和 RGB 渲染要求左目图与深度图分辨率相同、视角对齐。
- RGB 使用固定粉色标记被剔除区域，不改变算法输出的真实深度值。
- 当前耗时是 AI Mask 节点内部耗时，不是相机到屏幕的端到端延迟。

## 9. 许可证

本项目基于 Apache License 2.0 开源。
