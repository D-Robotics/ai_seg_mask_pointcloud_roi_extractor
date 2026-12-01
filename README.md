# AI Segmentation Mask PointCloud ROI Extractor

[English Version](README_en.md) | [中文版本](README.md)

## 1. 仓库定位

这是一个基于 **ROS 2 Humble** 的可组合组件，用于将上游深度图与 AI 分割结果进行严格时间戳同步，根据目标类别、置信度、检测框和语义分割掩码生成感兴趣区域（ROI），并对该区域进行提取或剔除。

本仓库不负责双目深度估计或 AI 模型推理。正常模式下发布处理后的深度图；开启 `debug` 后，还会发布有效深度掩码和 XYZ 点云。

## 2. 依赖与安装

使用本功能包需要：

- ROS 2 Humble；
- [`ai_msgs`](https://github.com/D-Robotics/ai_msgs)，需与本功能包放在同一工作空间并先编译；
- OpenCV 4、PCL；
- RDK X5 编译环境或交叉编译工具链。

在包含 `robot_dev_config` 的 RDK X5 工作空间根目录执行：

```bash
# 先编译消息包
bash ./robot_dev_config/build.sh -p X5 -s ai_msgs

# 再编译本功能包
bash ./robot_dev_config/build.sh -p X5 -s ai_seg_mask_pointcloud_roi_extractor
```

交叉编译环境准备请参考 [RDK 源码安装与交叉编译说明](https://developer.d-robotics.cc/rdk_doc/Robot_development/quick_start/cross_compile)。

## 3. 使用方式

完成编译后，先启动深度图与 AI 分割节点，然后执行：

```bash
source install/setup.bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor ai_seg_mask_pointcloud_roi_extractor.py
```

自定义参数启动示例：

```bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor ai_seg_mask_pointcloud_roi_extractor.py \
  use_extractor:=true debug:=true log_level:=debug
```

### 关键参数

| 参数 | 默认值 | 作用 |
|---|---|---|
| `use_extractor` | `false` | `true`：仅保留 ROI，其他区域深度置零；`false`：剔除 ROI，将 ROI 内深度置零 |
| `debug` | `false` | 是否生成并发布有效深度掩码和 XYZ 点云 |
| `confidence_threshold_file_path` | `model_classes_config.yaml` | 目标类别及置信度配置文件，位于功能包的 `config/` 目录 |
| `dilate_iter_num` | `1` | ROI 掩码的膨胀次数，数值越大，处理区域越大 |
| `queue_size` | `10` | 深度图与 AI 分割结果的时间同步队列大小 |
| `camera_width` / `camera_height` | `640` / `352` | 输入深度图尺寸；收到首帧 `CameraInfo` 后会更新为其中的尺寸 |
| `min_depth` / `max_depth` | `0.0` / `5.0` 米 | 生成点云时使用的深度范围，不影响发布的深度图 |
| `log_level` | `info` | 日志级别，可设置为 `debug`、`info`、`warn`、`error` |

类别置信度配置示例：

```yaml
person: 0.3
```

表示保留置信度不低于 `0.3` 的 `person` 检测目标，并在语义掩码中选择对应类别。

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

输出消息沿用输入深度图的时间戳和 `frame_id`。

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

开启 `debug` 后，可以进一步检查调试输出：

```bash
ros2 topic hz /filtered_depth_mask
ros2 topic hz /filtered_depth_cloud
```

当深度图与 AI 分割结果正常同步时，`/filtered_depth_img` 应持续发布。如果自定义了输出话题，请将上述命令中的话题名替换为实际名称。

## 7. 使用限制

- 深度图与 AI 分割结果必须对应相同场景和相同相机视角。
- 两路消息采用严格时间戳同步，时间戳不一致时不会进入后续处理。
- 当前节点不执行图像畸变校正或 TF 坐标变换。
- 有效深度掩码和 XYZ 点云属于调试输出，仅在 `debug=true` 时发布。

## 8. 许可证

本项目基于 Apache License 2.0 开源。
