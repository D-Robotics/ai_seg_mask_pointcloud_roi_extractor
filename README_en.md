# AI Segmentation Mask PointCloud ROI Extractor

[English Version](README_en.md) | [中文版本](README.md)

## 1. Project Overview

This is a **ROS 2 Humble** composable component that synchronizes upstream depth images with AI segmentation results using exact timestamps. It generates a region of interest (ROI) from target classes, confidence scores, bounding boxes, and semantic segmentation masks, and then extracts or removes that region from the depth image.

This repository does not perform stereo depth estimation or AI model inference. In normal mode, it publishes the processed depth image. When `debug` is enabled, it also publishes a valid-depth mask and an XYZ point cloud. The unified launch file also provides a Web view with the left RGB image on top and the processed, colorized depth image below.

## 2. Prerequisites and Installation

### 2.1 TROS Prerequisites

All board-side runtime modules are provided by **TROS Humble**. There is no need to clone repositories such as `mipi_cam`, `hobot_stereonet`, or `hobot_dnn` separately. The unified launch uses:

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

Load the TROS environment and check package availability:

```bash
source /opt/tros/humble/setup.bash

for pkg in mipi_cam hobot_stereonet dnn_node dnn_node_example \
  hobot_codec websocket ai_msgs hobot_shm; do
  ros2 pkg prefix "$pkg"
done
```

A returned installation path means the package is available. If a package is missing, install it from the same TROS release, or build only that package in the TROS source workspace on the development machine and deploy the result:

```bash
# Replace <package_name> with the missing package
bash ./robot_dev_config/build.sh -p X5 -s <package_name>
```

Do not mix build artifacts from different SoC platforms or ROS distributions. X5 uses **Humble + aarch64**.

### 2.2 Model Files

Check that the required models exist before startup:

```bash
ls -l /opt/hobot/model/x5/basic/yolov8_seg_640x640_nv12.bin
ls -l /opt/tros/humble/share/hobot_stereonet/config/DStereoV2.4_int16.bin
```

If the YOLOv8-Seg model is missing, obtain it from the **`rdkx5` branch** of [`hobot_model`](https://github.com/D-Robotics/hobot_model/tree/rdkx5) and install it at the path above. The default `develop` branch does not contain this X5 model.

### 2.3 Build This Package

An RDK X5 cross-compilation environment is required on the development machine. From the root of an X5 workspace containing `robot_dev_config`, this package, and its dependencies, run:

```bash
# Build ai_msgs first if it is not already built
bash ./robot_dev_config/build.sh -p X5 -s ai_msgs

# Build this package
bash ./robot_dev_config/build.sh -p X5 -s ai_seg_mask_pointcloud_roi_extractor
```

For cross-compilation environment setup, see the [RDK source installation and cross-compilation guide](https://developer.d-robotics.cc/rdk_doc/Robot_development/quick_start/cross_compile).

## 3. Usage

### 3.1 Unified Startup (Recommended)

From the workspace containing this package's install directory, run:

```bash
source /opt/tros/humble/setup.bash
source install/local_setup.bash

ros2 launch ai_seg_mask_pointcloud_roi_extractor \
  ai_mask_bringup.launch.py \
  use_extractor:=false debug:=true enable_web:=true
```

The launch file automatically starts:

```text
Dual MIPI camera
  ├─ /image_left_raw ──> YOLOv8-Seg
  └─ /image_combine_raw ──> StereoNet
                              │
                              ▼
                           Depth image
YOLOv8-Seg + depth image ──> AI Mask
                              ├─> Filtered depth image
                              ├─> Valid-depth mask and point cloud
                              └─> Colorized depth → JPEG → WebSocket
```

There is no need to start the camera, StereoNet, or the DNN example separately. The default configuration targets the **SC132GS dual camera**, using `640×352 @ 30 FPS` and `DStereoV2.4_int16.bin`. The DNN node subscribes to `/image_left_raw`.

### 3.2 Key Launch Parameters

| Parameter | Unified launch default | Description |
|---|---|---|
| `use_extractor` | `false` | `true`: keep only the ROI; `false`: remove the ROI |
| `debug` | `true` | Publish the valid-depth mask and XYZ point cloud for RViz |
| `enable_web` | `true` | Start colorized rendering, JPEG encoding, and WebSocket |
| `web_fps` | `10` | Maximum Web image output frame rate |
| `visual_max_depth` | `5.0` meters | Maximum depth used for colorized display |
| `camera_fps` | `30.0` | Dual-camera frame rate |
| `camera_device` | `default` | MIPI camera device or model configuration |
| `log_level` | `info` | Log level |
| `confidence_threshold_file_path` | `model_classes_config.yaml` | Target class and confidence threshold configuration file |
| `dilate_iter_num` | `1` | Number of ROI mask dilation iterations |
| `queue_size` | `10` | Queue size for synchronizing depth images and AI results |
| `min_depth` / `max_depth` | `0.0` / `5.0` meters | Depth range for point cloud generation; does not affect the published depth image |

`use_extractor` is not currently a dynamic parameter. Restart the launch file to switch between extraction and removal modes.

### 3.3 Target Classes and Confidence

Edit `config/model_classes_config.yaml`:

```yaml
person: 0.3
bottle: 0.3
```

This processes both `person` and `bottle` with a confidence threshold of `0.3`. Class names must match the DNN class list. The `score_threshold` in `config/yolov8segworkconfig.json` also filters detections before AI Mask, so check both settings when adjusting sensitivity.

### 3.4 Web Visualization

Start in removal mode:

```bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor \
  ai_mask_bringup.launch.py \
  use_extractor:=false debug:=true enable_web:=true
```

Start in extraction mode:

```bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor \
  ai_mask_bringup.launch.py \
  use_extractor:=true debug:=true enable_web:=true
```

After unified startup, open the following URL in a browser:

```text
http://<board-ip>:8000
```

The page displays:

- Top: left RGB image;
- Bottom: AI Mask processed, colorized depth image;
- Near depth is red, far depth is blue, and zero or invalid depth is black;
- Extraction mode: only the ROI is colorized in the lower image;
- Removal mode: the ROI is black in the lower image.

#### Removal Mode Example

The cup ROI in the lower image is set to zero depth and shown in black, while other regions are preserved:

![Removal mode example](image/README/roi_removal.png)

#### Extraction Mode Example

Only the cup ROI in the lower image retains colorized depth; all other regions are black:

![Extraction mode example](image/README/roi_extraction.png)

### 3.5 RViz on the Development Machine

Ensure that the development machine and board use compatible ROS 2 networking and the same `ROS_DOMAIN_ID`, then run:

```bash
source /opt/ros/humble/setup.bash
rviz2 -d <repository-directory>/config/ai_mask.rviz
```

The RViz configuration includes `/filtered_depth_img`, `/filtered_depth_mask`, and `/filtered_depth_cloud`, with `camera_optical_frame` as the Fixed Frame.

#### RViz Example

This example shows removal mode: the cup ROI is black in the valid-depth mask and filtered depth image on the left, and the corresponding region forms a gap in the point cloud on the right.

![RViz removal mode example](image/README/rviz_roi_removal.png)

### 3.6 Start AI Mask Only

If the upstream depth and AI segmentation nodes are already running, start only this component:

```bash
source /opt/tros/humble/setup.bash
source install/local_setup.bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor ai_seg_mask_pointcloud_roi_extractor.py
```

## 4. System Inputs and Outputs

### Inputs

| Data | Default topic | Message type | Description |
|---|---|---|---|
| Depth image | `/StereoNetNode/stereonet_depth` | `sensor_msgs/msg/Image` | Supports `MONO16` and `16UC1`; depth values are in millimeters |
| AI segmentation result | `/hobot_dnn_detection` | `ai_msgs/msg/PerceptionTargets` | Contains target classes, confidence scores, bounding boxes, and semantic segmentation masks |
| Model class information | `/hobot_dnn_detection_info` | `ai_msgs/msg/PerceptionInfo` | Provides the mapping from class names to IDs; unsubscribes after the first message |
| Camera parameters | `/StereoNetNode/stereonet_depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Provides image dimensions and camera intrinsics; unsubscribes after the first message |

The depth image and AI segmentation result must have exactly the same timestamp; otherwise, they are not processed together. All topics above can be changed through launch parameters with the corresponding parameter names.

### Outputs

| Data | Default topic | Message type | Publication condition |
|---|---|---|---|
| Processed depth image | `/filtered_depth_img` | `sensor_msgs/msg/Image` | Published after each frame is processed successfully |
| Valid-depth mask | `/filtered_depth_mask` | `sensor_msgs/msg/Image` | Only when `debug=true`; nonzero depth pixels are `255`, and zero-depth pixels are `0` |
| XYZ point cloud | `/filtered_depth_cloud` | `sensor_msgs/msg/PointCloud2` | Only when `debug=true`; generated from valid depth values and camera intrinsics |
| RGB + colorized depth image | `/ai_mask/depth_visual` | `sensor_msgs/msg/Image` | Unified launch with `enable_web=true` |
| JPEG depth visualization | `/ai_mask/depth_jpeg` | `sensor_msgs/msg/CompressedImage` | Unified launch with `enable_web=true` |

Core output messages inherit the timestamp and `frame_id` of the input depth image.

## 5. Simplified Data Flow

```text
Depth image + AI segmentation result
          │
          ▼
ExactTime strict timestamp synchronization
          │
          ├─ Timestamps differ: wait for a match; no further processing
          │
          └─ Timestamps match
                    │
                    ▼
          Filter targets by class and confidence
          Fuse bounding boxes with the semantic mask
          Generate and dilate the final ROI
                    │
          ┌─────────┴─────────┐
          ▼                   ▼
 use_extractor=true    use_extractor=false (default)
 Keep only ROI depth    Set ROI depth to zero
 Set other areas to 0   Keep other areas unchanged
          └─────────┬─────────┘
                    ▼
          Publish processed depth image
                    │
              Continue if debug=true
                    │
          ┌─────────┴─────────┐
          ▼                   ▼
 Publish valid-depth mask  Publish XYZ point cloud
```

## 6. Verifying Runtime Output

After startup, check whether the processed depth image is being published continuously:

```bash
ros2 topic hz /filtered_depth_img
```

Check the current ROI processing mode:

```bash
ros2 param get /seg_mask use_extractor
```

Check the RViz and Web outputs:

```bash
ros2 topic hz /filtered_depth_mask
ros2 topic hz /filtered_depth_cloud
ros2 topic hz /ai_mask/depth_visual
ros2 topic hz /ai_mask/depth_jpeg
```

When depth images and AI segmentation results are synchronized correctly, `/filtered_depth_img` should be published continuously. If you customize the output topics, replace the topic names in the commands above with the actual names.

## 7. Usage Limitations

- The depth image and AI segmentation result must represent the same scene from the same camera viewpoint.
- The two input streams use exact timestamp synchronization; messages with different timestamps are not processed together.
- This node does not perform image distortion correction or TF frame transformations.
- The valid-depth mask and XYZ point cloud are debug outputs and are published only when `debug=true`.
- The Web colorized image is for visualization only and does not replace the original `mono16` depth image used by algorithms.

## 8. License

This project is open source under the Apache License 2.0.
