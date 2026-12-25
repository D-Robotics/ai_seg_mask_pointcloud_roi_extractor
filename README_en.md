# AI Segmentation Mask PointCloud ROI Extractor

[English Version](README_en.md) | [中文版本](README.md)

## 1. Project Overview

This is a **ROS 2 Humble** composable component that synchronizes upstream depth images with AI segmentation results using exactly matching timestamps. It generates a region of interest (ROI) from target classes, confidence scores, bounding boxes, and semantic segmentation masks.

The `enable_removal` and `enable_extraction` parameters now control the two pipelines independently; both are enabled by default:

- **Removal**: zero the dilated ROI depth and publish the removal depth image; publish its debug XYZRGB cloud only with `debug=true`;
- **Extraction**: retain only the eroded ROI depth, publish the extraction depth image, and always produce the extraction cloud as the pipeline endpoint.

Each pipeline has its own latency metric: removal ends at removal-depth publication, while extraction ends at extraction-cloud publication. Three on-demand `rgb8` outputs are also available for Foxglove: YOLO segmentation, ROI removal, and ROI extraction.

## 2. Prerequisites and Installation

### 2.1 TROS Prerequisites

Board-side modules are provided by **TROS Humble**. There is no need to clone `mipi_cam`, `hobot_stereonet`, or `hobot_dnn` separately. The unified launch uses:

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

Check package availability:

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash

for pkg in mipi_cam hobot_stereonet dnn_node dnn_node_example \
  hobot_codec websocket ai_msgs hobot_shm foxglove_bridge; do
  ros2 pkg prefix "$pkg"
done
```

### 2.2 Model Files

```bash
ls -l /opt/hobot/model/x5/basic/yolov8_seg_640x640_nv12.bin
ls -l /opt/tros/humble/share/hobot_stereonet/config/DStereoV2.4_int16.bin
```

If the YOLOv8-Seg model is missing, obtain it from the `rdkx5` branch of [`hobot_model`](https://github.com/D-Robotics/hobot_model/tree/rdkx5).

### 2.3 Build This Package

From the root of an X5 workspace containing `robot_dev_config`, this package, and its dependencies:

```bash
bash ./robot_dev_config/build.sh -p X5 -s ai_msgs
bash ./robot_dev_config/build.sh -p X5 -s ai_seg_mask_pointcloud_roi_extractor
```

See the [RDK cross-compilation guide](https://developer.d-robotics.cc/rdk_doc/Robot_development/quick_start/cross_compile). X5 uses **Humble + aarch64**; do not mix artifacts from other platforms or ROS distributions.

## 3. Usage

### 3.1 Unified Startup (Recommended)

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash
source install/local_setup.bash

ros2 launch ai_seg_mask_pointcloud_roi_extractor \
  ai_mask_bringup.launch.py
```

The launch starts the dual MIPI camera, StereoNet, YOLOv8-Seg, AI Mask, Web encoding and transport, and Foxglove Bridge. Defaults are `640×352 @ 10 FPS`, `DStereoV2.4_int16.bin`, and YOLOv8-Seg; `debug` and `enable_rgb_visualization` are disabled by default.

```text
Left image ──> YOLOv8-Seg ──────────────┐
Left image ──> JPEG → WebSocket          │
Stereo pair ─> StereoNet ──> Depth       │
                                        ▼
                           Depth + DNN segmentation
                                        │
                                        ▼
                                     AI Mask
                      ┌───────────────┼────────────────┐
                      ▼               ▼                ▼
               Removal depth/cloud  Extraction       On-demand RGB
                                  depth/cloud        and latency
```

### 3.2 Key Launch Parameters

| Parameter | Unified launch default | Description |
|---|---|---|
| `debug` | `false` | Additionally publish the removal valid-depth mask and removal XYZRGB debug cloud |
| `enable_removal` | `true` | Independently enable removal; always publish removal depth and publish its cloud only with `debug=true` |
| `enable_extraction` | `true` | Independently enable extraction; publish extraction depth and always produce the extraction cloud as the endpoint |
| `enable_web` | `true` | Start left-image JPEG encoding and WebSocket detection/segmentation display |
| `enable_rgb_visualization` | `false` | Allow RGB rendering; each output still requires an active subscriber |
| `web_fps` | `10` | Maximum Web image output frame rate |
| `dilate_iter_num` | `1` | Removal mask dilation iterations; `2` provides a slightly larger processing boundary |
| `erode_iter_num` | `1` | Extraction mask erosion iterations, tightening extraction edges; `0` disables erosion and does not affect removal |
| `camera_fps` | `10.0` | Dual-camera frame rate |
| `camera_device` | `default` | MIPI camera device or model configuration |
| `confidence_threshold_file_path` | `model_classes_config.yaml` | Target class and confidence configuration |
| `queue_size` | `10` | Depth/DNN synchronization queue size |
| `min_depth` / `max_depth` | `0.0` / `5.0` meters | Depth limits for point-cloud generation only |

Removal and extraction can be enabled independently and both default to enabled. `enable_removal`, `enable_extraction`, `dilate_iter_num`, and `erode_iter_num` are not dynamically updated; restart the launch after changing them. Removal uses the dilated mask, while extraction uses the original mask after erosion.

### 3.3 Target Classes and Confidence

Edit `config/model_classes_config.yaml`:

```yaml
person: 0.3
bottle: 0.3
cup: 0.3
```

Class names must match the DNN class list. The `score_threshold` in `config/yolov8segworkconfig.json` also filters detections before AI Mask. Check both settings when adjusting sensitivity.

### 3.4 Web YOLOv8-Seg Visualization

Start with `enable_web:=true`, then open:

```text
http://<board-ip>:8000
```

For the current board:

```text
http://192.168.186.10:8000
```

The left NV12 image is hardware-encoded to `/image` JPEG, while the webpage receives `/hobot_dnn_detection` and overlays boxes and segmentation masks. It displays a single YOLO-Seg image.

If only boxes appear, check and enable the webpage's **segmentation display switch**.

### 3.5 Foxglove Six-Panel Visualization

Recommended startup settings:

```text
debug:=true
enable_rgb_visualization:=true
```

In Foxglove, select **Open connection → Foxglove WebSocket** and connect to:

```text
ws://192.168.186.10:8765
```

Add three **Image** panels and three **3D** panels as follows:

| Position | Content | Foxglove topic |
|---|---|---|
| Top left | YOLO boxes and segmentation RGB | `/ai_mask/segmentation_rgb` |
| Top center | Mask removal RGB, with the removed ROI in pink | `/ai_mask/roi_removal_rgb` |
| Top right | Mask extraction RGB using the eroded ROI, with the removed background in pink | `/ai_mask/roi_extraction_rgb` |
| Bottom left | Original StereoNet point cloud | `/StereoNetNode/stereonet_pointcloud2` |
| Bottom center | Mask removal point cloud | `/filtered_depth_cloud` |
| Bottom right | Mask extraction point cloud | `/roi/pointclouds` |

Six-panel animation. Top row, left to right: segmentation RGB, Mask removal RGB, Mask extraction RGB. Bottom row, left to right: original cloud, Mask removal cloud, Mask extraction cloud:

![Foxglove six-panel animation: segmentation RGB, removal RGB, and extraction RGB on top; original, removal, and extraction point clouds on the bottom](image/README/foxglove_six_views.gif)

For each point-cloud topic:

1. Expand its topic settings;
2. Set **Color mode** to **`BGR (packed)`**;
3. Select the cloud message's actual `frame_id` as the fixed frame, normally `camera_link` in this configuration;
4. Use independent 3D panels to compare original, removal, and extraction clouds side by side.

RGB outputs use `rgb8`. Rendering occurs only with `enable_rgb_visualization=true` and an active subscriber on the corresponding topic.

### 3.6 Start AI Mask Only

If upstream depth and AI segmentation are already running:

```bash
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash
source install/local_setup.bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor ai_seg_mask_pointcloud_roi_extractor.py
```

## 4. System Inputs and Outputs

### Inputs

| Data | Default topic | Message type | Description |
|---|---|---|---|
| Depth image | `/StereoNetNode/stereonet_depth` | `sensor_msgs/msg/Image` | `mono16`/`16UC1`, in millimeters |
| AI segmentation | `/hobot_dnn_detection` | `ai_msgs/msg/PerceptionTargets` | Classes, confidence, boxes, and semantic masks |
| Model class information | `/hobot_dnn_detection_info` | `ai_msgs/msg/PerceptionInfo` | Unsubscribes after the first message |
| Camera parameters | `/StereoNetNode/stereonet_depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Unsubscribes after the first message |
| Left color image | `/image_left_raw` | `sensor_msgs/msg/Image` | Color source for clouds and RGB rendering; `nv12`, `bgr8`, or `rgb8` |

Depth and DNN segmentation messages must have exactly the same timestamp.

### Outputs

| Data | Default topic | Message type | Publication condition |
|---|---|---|---|
| ROI removal depth | `/filtered_depth_img` | `sensor_msgs/msg/Image` | `enable_removal=true`, after each successfully processed frame |
| ROI extraction depth | `/filtered_depth_img_extraction` | `sensor_msgs/msg/Image` | `enable_extraction=true`, after each successfully processed frame |
| Removal valid-depth mask | `/filtered_depth_mask` | `sensor_msgs/msg/Image` | Removal enabled and `debug=true` |
| ROI removal XYZRGB debug cloud | `/filtered_depth_cloud` | `sensor_msgs/msg/PointCloud2` | Removal enabled and `debug=true` |
| ROI extraction XYZRGB cloud with per-point semantics | `/roi/pointclouds` | `sensor_msgs/msg/PointCloud2` | `enable_extraction=true`, independent of `debug` |
| YOLO segmentation RGB | `/ai_mask/segmentation_rgb` | `sensor_msgs/msg/Image` | Enabled and actively subscribed |
| ROI removal RGB | `/ai_mask/roi_removal_rgb` | `sensor_msgs/msg/Image` | Removal and RGB enabled, and subscribed; removed ROI is pink |
| ROI extraction RGB | `/ai_mask/roi_extraction_rgb` | `sensor_msgs/msg/Image` | Extraction and RGB enabled, and subscribed; removed background is pink |
| Removal Mask latency | `/ai_mask/removal_latency_ms` | `std_msgs/msg/Float64` | Removal enabled and removal depth published successfully |
| Extraction Mask latency | `/ai_mask/extraction_latency_ms` | `std_msgs/msg/Float64` | Extraction enabled and extraction cloud published successfully |
| Web left-camera JPEG | `/image` | `sensor_msgs/msg/CompressedImage` | Unified launch with `enable_web=true` |

Images and clouds inherit the input depth timestamp and `frame_id`. Colors come from the nearest left frame within `0.1s`; clouds fall back to white if no matching color is available, while RGB outputs skip that frame.

The extraction cloud still uses standard `sensor_msgs/msg/PointCloud2`, with semantic fields added to both `fields` and every point record in `data`. Its layout is as follows, with `point_step=32` bytes:

| Field | Type | Offset | Description |
|---|---|---:|---|
| `x` / `y` / `z` | `FLOAT32` | 0 / 4 / 8 | 3D coordinates in meters |
| `rgb` | `FLOAT32` | 16 | Packed RGB color |
| `class_id` | `INT32` | 20 | COCO class ID, such as `person=0`, `bottle=39`, `cup=41`, and `chair=56` |
| `confidence` | `FLOAT32` | 24 | Confidence of the detection ROI owning the point |
| `instance_id` | `INT32` | 28 | Zero-based index of the filtered ROI within each frame; not a cross-frame tracking ID |

The semantic fields reuse alignment space in the original XYZRGB point record, so the per-point byte count does not increase. Different detections of the same class receive different `instance_id` values. For overlapping ROIs of the same class, the first matching ROI in detection order owns the point. A point that cannot be associated with a specific ROI keeps its coordinates and color but uses `class_id=-1`, `confidence=0.0`, and `instance_id=-1` for unknown semantics. The removal debug cloud `/filtered_depth_cloud` retains its original XYZRGB layout without these fields.

Both latency metrics use a monotonic clock from synchronized callback entry. Removal latency ends when the `/filtered_depth_img` publish call completes and excludes the removal debug cloud. Extraction latency ends when the `/roi/pointclouds` publish call completes. Both exclude StereoNet, DNN inference, subsequent RGB rendering, Foxglove transport, and display rendering. When both pipelines are enabled, extraction latency includes any removal processing that actually runs before its endpoint.

## 5. Simplified Data Flow

```text
Depth image + DNN segmentation
          │
          ▼
ExactTime strict synchronization
          │
          ▼
Filter targets by class and confidence
Fuse boxes with the semantic mask
Generate the final ROI: dilate for removal, erode for extraction
          │
          ├─> Removal: zero ROI depth ──> removal depth/cloud
          │
          └─> Extraction: zero background ──> extraction depth/cloud
          │
          └─> On-demand RGB: segmentation / pink removal / pink extraction
```

## 6. Verifying Runtime Output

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

`ros2 topic hz` creates a subscription and therefore triggers on-demand rendering for the selected RGB topic.

## 7. Measured Resource Usage with All Visualization Disabled

These results come from **RDK X5 board tests** with Mask disabled, removal only, extraction only, and both removal and extraction enabled.

> These values are historical results from before per-point semantic fields were added. The current extraction cloud adds ROI association work, so resource usage must be measured again for this version.

### 7.1 Test Conditions

- Each run lasted **180 seconds**, producing **180 resource samples** at a one-second interval;
- All eight CPU cores used the `performance` governor locked at **1500 MHz**; minimum, average, and maximum recorded frequencies were 1500 MHz in every run;
- `debug=false` and `enable_rgb_visualization=false`: no removal debug cloud was generated. The extraction cloud is the formal extraction endpoint and was still generated normally;
- Web, Foxglove, JPEG/WebSocket, and RGB rendering were not started;
- StereoNet used `publish_pcd_enabled=false`, `publish_origin_enable=false`, and `publish_visual_enabled=false`;
- MIPI, StereoNet, DNN, and AI Mask were all loaded as composable components into the same `perception_container` multi-threaded component container;
- Input was `640×352` stereo; MIPI output was **10 FPS**, while StereoNet produced depth at approximately **10.0 FPS**. The models were `DStereoV2.4_int16` and YOLOv8-Seg, with DNN `score_threshold=0.3` and `person`, `bottle`, and `cup` configured at `0.3`;
- Every run passed continuous-message validation. Web, Foxglove, RGB, removal-cloud, and other visualization outputs had zero messages, and all related processes were confirmed to have exited after each run.

CPU covers the test Launch and all descendant processes, including the camera, StereoNet, DNN, and AI Mask, but excludes unrelated system processes. The scale is 100% per core and **800% for eight fully utilized cores**. Because all four modules share the same component container, container-process CPU is not used as AI Mask CPU. Inferred Mask CPU increment = average application CPU of each enabled mode − average application CPU of the Mask-disabled baseline.

### 7.2 CPU and Memory Usage

| Scenario | Application CPU avg | P95 | Peak | Inferred Mask CPU increment avg | System memory avg | System memory peak |
|---|---:|---:|---:|---:|---:|---:|
| Mask disabled | 67.56% | 70.02% | 73.00% | — | 457.38 MiB | 460.54 MiB |
| Removal only | 85.79% | 90.00% | 93.00% | 18.23% | 505.64 MiB | 510.39 MiB |
| Extraction only | 96.53% | 101.00% | 104.00% | 28.97% | 532.89 MiB | 539.32 MiB |
| Removal and extraction enabled | 103.94% | 111.00% | 121.00% | 36.38% | 566.86 MiB | 573.38 MiB |

### 7.3 Mask Processing Latency

Removal latency ends when `/filtered_depth_img` is published, while extraction latency ends when `/roi/pointclouds` is published. The two metrics therefore cover different processing stages.

| Scenario | Removal avg | Removal P95 | Removal peak | Extraction avg | Extraction P95 | Extraction peak |
|---|---:|---:|---:|---:|---:|---:|
| Mask disabled | — | — | — | — | — | — |
| Removal only | 4.164 ms | 5.026 ms | 8.707 ms | — | — | — |
| Extraction only | — | — | — | 9.501 ms | 11.582 ms | 19.403 ms |
| Removal and extraction enabled | 4.164 ms | 5.095 ms | 10.311 ms | 13.216 ms | 16.434 ms | 24.027 ms |

## 8. Usage Limitations

- Depth and DNN segmentation must describe the same scene from the same camera viewpoint.
- Inputs use exact timestamp synchronization; mismatched messages are not processed together.
- The node does not perform image distortion correction or TF transformations.
- The removal debug cloud requires `debug=true`; the extraction cloud and both latency metrics do not, and are controlled by their respective feature switches.
- Original cloud colors and RGB rendering require aligned images with matching resolution.
- Pink regions in RGB outputs are visualization markers and do not change actual depth values.
- Reported latency is internal AI Mask processing time, not camera-to-display end-to-end latency.

## 9. License

This project is open source under the Apache License 2.0.
