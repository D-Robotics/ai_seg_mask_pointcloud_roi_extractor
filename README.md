# AI Segmentation Mask PointCloud ROI Extractor

[English Version](README_en.md) | [中文版本](README.md)

## 1. 仓库定位

这是一个基于 **ROS 2 Humble** 的可组合组件，用于将上游深度图与 AI 分割结果进行严格时间戳同步，根据目标类别、置信度、检测框和语义分割掩码生成感兴趣区域（ROI），并对该区域进行提取或剔除。

本仓库不负责双目深度估计或 AI 模型推理。正常模式下发布处理后的深度图；开启 `debug` 后，还会发布有效深度掩码和 XYZ 点云。统一启动脚本还支持通过 Web 查看“上方左目 RGB、下方处理后伪彩色深度”的效果图。

## 2. 前置依赖与安装

### 2.1 TROS 前置模块

板端运行依赖均由 **TROS Humble** 提供，无需分别克隆 `mipi_cam`、`hobot_stereonet` 或 `hobot_dnn` 等仓库。统一启动涉及以下包：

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

加载 TROS 环境并检查包是否存在：

```bash
source /opt/tros/humble/setup.bash

for pkg in mipi_cam hobot_stereonet dnn_node dnn_node_example \
  hobot_codec websocket ai_msgs hobot_shm; do
  ros2 pkg prefix "$pkg"
done
```

能够返回安装路径即表示该包可用。若缺少某个包，可使用同一 TROS 版本的安装包补齐，或在开发机的 TROS 源码工作空间根目录按需补编译并部署：

```bash
# 将 <package_name> 替换为实际缺失的包名
bash ./robot_dev_config/build.sh -p X5 -s <package_name>
```


### 2.2 模型文件

启动前确认以下模型存在：

```bash
ls -l /opt/hobot/model/x5/basic/yolov8_seg_640x640_nv12.bin
ls -l /opt/tros/humble/share/hobot_stereonet/config/DStereoV2.4_int16.bin
```

若缺少 YOLOv8-Seg 模型，可从 [`hobot_model`](https://github.com/D-Robotics/hobot_model/tree/rdkx5) 的 **`rdkx5` 分支**补齐到上述路径。

### 2.3 编译本功能包

开发机需要 RDK X5 交叉编译环境。在包含 `robot_dev_config`、本功能包及其依赖的 X5 工作空间根目录执行：

```bash
# 若 ai_msgs 尚未编译，先编译消息包
bash ./robot_dev_config/build.sh -p X5 -s ai_msgs

# 编译本功能包
bash ./robot_dev_config/build.sh -p X5 -s ai_seg_mask_pointcloud_roi_extractor
```

交叉编译环境准备请参考 [RDK 源码安装与交叉编译说明](https://developer.d-robotics.cc/rdk_doc/Robot_development/quick_start/cross_compile)。

## 3. 使用方式

### 3.1 统一启动（推荐）

在本功能包安装目录所在的工作空间执行：

```bash
source /opt/tros/humble/setup.bash
source install/local_setup.bash

ros2 launch ai_seg_mask_pointcloud_roi_extractor \
  ai_mask_bringup.launch.py \
  use_extractor:=false debug:=true enable_web:=true
```

该 Launch 会自动启动：

```text
双 MIPI 相机
  ├─ /image_left_raw ──> YOLOv8-Seg
  └─ /image_combine_raw ──> StereoNet
                              │
                              ▼
                           深度图
YOLOv8-Seg + 深度图 ──> AI Mask
                        ├─> 过滤深度图
                        ├─> 有效深度掩码和点云
                        └─> 伪彩色深度 → JPEG 编码 → WebSocket
```


### 3.2 关键启动参数

| 参数 | 统一 Launch 默认值 | 作用 |
|---|---|---|
| `use_extractor` | `false` | `true`：仅保留 ROI；`false`：剔除 ROI |
| `debug` | `true` | 发布有效深度掩码和 XYZ 点云，供 RViz 使用 |
| `enable_web` | `true` | 启动伪彩色显示、JPEG 编码和 WebSocket |
| `web_fps` | `10` | Web 图像最大输出帧率 |
| `visual_max_depth` | `5.0` 米 | 伪彩色显示的最大深度 |
| `camera_fps` | `30.0` | 双目相机帧率 |
| `camera_device` | `default` | MIPI 相机设备或型号配置 |
| `log_level` | `info` | 日志级别 |
| `confidence_threshold_file_path` | `model_classes_config.yaml` | 目标类别及置信度配置文件 |
| `dilate_iter_num` | `1` | ROI 掩码膨胀次数 |
| `queue_size` | `10` | 深度图与 AI 结果同步队列大小 |
| `min_depth` / `max_depth` | `0.0` / `5.0` 米 | 点云生成时的深度范围，不影响发布的深度图 |

`use_extractor` 当前不是动态参数，切换提取/剔除模式时需要重启 Launch。

### 3.3 目标类别与置信度

编辑 `config/model_classes_config.yaml`：

```yaml
person: 0.3
bottle: 0.3
```

表示同时处理 `person` 和 `bottle`，置信度阈值均为 `0.3`。类别名称必须与 DNN 的类别列表一致。DNN 配置 `config/yolov8segworkconfig.json` 中的 `score_threshold` 也会提前过滤目标，调整灵敏度时应同时检查两处。

### 3.4 Web 查看处理效果

启动剔除模式：

```bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor \
  ai_mask_bringup.launch.py \
  use_extractor:=false debug:=true enable_web:=true
```

启动提取模式：

```bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor \
  ai_mask_bringup.launch.py \
  use_extractor:=true debug:=true enable_web:=true
```

统一启动后，在浏览器访问：

```text
http://<板端IP>:8000
```

页面显示：

- 上方：左目 RGB 图像；
- 下方：AI Mask 处理后的伪彩色深度；
- 近距离偏红、远距离偏蓝，零深度及无效区域为黑色；
- 提取模式：下方仅 ROI 有伪彩色；
- 剔除模式：下方 ROI 为黑色。

#### 剔除模式效果图

下方杯子 ROI 的深度被置零并显示为黑色，其他区域保留：

![剔除模式效果图](image/README/roi_removal.png)

#### 提取模式效果图

下方仅保留杯子 ROI 的伪彩色深度，其他区域均为黑色：

![提取模式效果图](image/README/roi_extraction.png)

### 3.5 开发机 RViz

确保开发机与板端的 ROS 2 网络和 `ROS_DOMAIN_ID` 一致，然后执行：

```bash
source /opt/ros/humble/setup.bash
rviz2 -d <本仓库目录>/config/ai_mask.rviz
```

RViz 配置包含 `/filtered_depth_img`、`/filtered_depth_mask` 和 `/filtered_depth_cloud`，Fixed Frame 为 `camera_optical_frame`。

#### RViz 效果图

下图为剔除模式：左侧有效深度掩码和过滤深度图中的杯子 ROI 为黑色，右侧点云在对应位置形成空洞。

![RViz 剔除模式效果图](image/README/rviz_roi_removal.png)

### 3.6 仅启动 AI Mask

若上游深度和 AI 分割节点已经运行，可单独启动本组件：

```bash
source /opt/tros/humble/setup.bash
source install/local_setup.bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor ai_seg_mask_pointcloud_roi_extractor.py
```

## 4. 系统输入与输出

### 输入

| 数据 | 默认话题 | 消息类型 | 说明 |
|---|---|---|---|
| 深度图 | `/StereoNetNode/stereonet_depth` | `sensor_msgs/msg/Image` | 支持 `MONO16`、`16UC1`，深度单位为毫米 |
| AI 分割结果 | `/hobot_dnn_detection` | `ai_msgs/msg/PerceptionTargets` | 包含目标类别、置信度、检测框和语义分割掩码 |
| 模型类别信息 | `/hobot_dnn_detection_info` | `ai_msgs/msg/PerceptionInfo` | 提供类别名称与 ID 的映射，接收首帧后停止订阅 |
| 相机参数 | `/StereoNetNode/stereonet_depth/camera_info` | `sensor_msgs/msg/CameraInfo` | 提供图像尺寸和相机内参，接收首帧后停止订阅 |

深度图与 AI 分割结果的时间戳必须完全一致，否则不会进入后续处理。上述话题均可通过同名 Launch 参数修改。

### 输出

| 数据 | 默认话题 | 消息类型 | 发布条件 |
|---|---|---|---|
| 处理后的深度图 | `/filtered_depth_img` | `sensor_msgs/msg/Image` | 每帧处理成功后发布 |
| 有效深度掩码 | `/filtered_depth_mask` | `sensor_msgs/msg/Image` | 仅 `debug=true`；非零深度为 `255`，零深度为 `0` |
| XYZ 点云 | `/filtered_depth_cloud` | `sensor_msgs/msg/PointCloud2` | 仅 `debug=true`；根据有效深度和相机内参生成 |
| RGB + 伪彩色深度图 | `/ai_mask/depth_visual` | `sensor_msgs/msg/Image` | 统一 Launch 且 `enable_web=true` |
| JPEG 深度效果图 | `/ai_mask/depth_jpeg` | `sensor_msgs/msg/CompressedImage` | 统一 Launch 且 `enable_web=true` |

核心输出消息沿用输入深度图的时间戳和 `frame_id`。

## 5. 简化数据流程图

```text
深度图 + AI 分割结果
          │
          ▼
ExactTime 严格时间戳同步
          │
          ├─ 时间戳不一致：等待匹配，不进入后续处理
          │
          └─ 时间戳一致
                    │
                    ▼
          按类别与置信度筛选目标
          融合检测框和语义分割掩码
          生成并膨胀最终 ROI
                    │
          ┌─────────┴─────────┐
          ▼                   ▼
 use_extractor=true    use_extractor=false（默认）
 仅保留 ROI 深度        将 ROI 深度置零
 其他区域置零           其他区域保持不变
          └─────────┬─────────┘
                    ▼
            发布处理后的深度图
                    │
              debug=true 时继续
                    │
          ┌─────────┴─────────┐
          ▼                   ▼
   发布有效深度掩码       发布 XYZ 点云
```

## 6. 运行结果验证

启动后，检查处理后的深度图是否持续发布：

```bash
ros2 topic hz /filtered_depth_img
```

查看当前 ROI 处理模式：

```bash
ros2 param get /seg_mask use_extractor
```

检查 RViz 和 Web 输出：

```bash
ros2 topic hz /filtered_depth_mask
ros2 topic hz /filtered_depth_cloud
ros2 topic hz /ai_mask/depth_visual
ros2 topic hz /ai_mask/depth_jpeg
```

当深度图与 AI 分割结果正常同步时，`/filtered_depth_img` 应持续发布。如果自定义了输出话题，请将上述命令中的话题名替换为实际名称。

## 7. 使用限制

- 深度图与 AI 分割结果必须对应相同场景和相同相机视角。
- 两路消息采用严格时间戳同步，时间戳不一致时不会进入后续处理。
- 当前节点不执行图像畸变校正或 TF 坐标变换。
- 有效深度掩码和 XYZ 点云属于调试输出，仅在 `debug=true` 时发布。
- Web 伪彩色图仅用于显示，不替代算法使用的原始 `mono16` 深度图。

## 8. 许可证

本项目基于 Apache License 2.0 开源。
