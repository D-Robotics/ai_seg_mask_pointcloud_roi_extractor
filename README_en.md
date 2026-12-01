# AI Segmentation Mask PointCloud ROI Extractor

[English Version](README_en.md) | [中文版本](README.md)

## 1. Project Overview

This is a **ROS 2 Humble** composable component that synchronizes upstream depth images with AI segmentation results using exact timestamps. It generates a region of interest (ROI) from target classes, confidence scores, bounding boxes, and semantic segmentation masks, and then extracts or removes that region from the depth image.

This repository does not perform stereo depth estimation or AI model inference. In normal mode, it publishes the processed depth image. When `debug` is enabled, it also publishes a valid-depth mask and an XYZ point cloud.

## 2. Dependencies and Installation

This package requires:

- ROS 2 Humble;
- [`ai_msgs`](https://github.com/D-Robotics/ai_msgs), which must be placed in the same workspace as this package and built first;
- OpenCV 4 and PCL;
- An RDK X5 build environment or cross-compilation toolchain.

Run the following commands from the root of an RDK X5 workspace containing `robot_dev_config`:

```bash
# Build the message package first
bash ./robot_dev_config/build.sh -p X5 -s ai_msgs

# Then build this package
bash ./robot_dev_config/build.sh -p X5 -s ai_seg_mask_pointcloud_roi_extractor
```

For cross-compilation environment setup, see the [RDK source installation and cross-compilation guide](https://developer.d-robotics.cc/rdk_doc/Robot_development/quick_start/cross_compile).

## 3. Usage

After building the workspace, start the depth image and AI segmentation nodes, and then run:

```bash
source install/setup.bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor ai_seg_mask_pointcloud_roi_extractor.py
```

Example with custom parameters:

```bash
ros2 launch ai_seg_mask_pointcloud_roi_extractor ai_seg_mask_pointcloud_roi_extractor.py \
  use_extractor:=true debug:=true log_level:=debug
```

### Key Parameters

| Parameter | Default | Description |
|---|---|---|
| `use_extractor` | `false` | `true`: keep only the ROI and set all other depth pixels to zero; `false`: remove the ROI by setting its depth pixels to zero |
| `debug` | `false` | Generate and publish the valid-depth mask and XYZ point cloud |
| `confidence_threshold_file_path` | `model_classes_config.yaml` | Target class and confidence threshold configuration file, located in the package's `config/` directory |
| `dilate_iter_num` | `1` | Number of ROI mask dilation iterations; larger values produce a larger processing region |
| `queue_size` | `10` | Queue size for synchronizing depth images and AI segmentation results |
| `camera_width` / `camera_height` | `640` / `352` | Input depth image dimensions; updated from the first received `CameraInfo` message |
| `min_depth` / `max_depth` | `0.0` / `5.0` meters | Depth range used for point cloud generation; does not affect the published depth image |
| `log_level` | `info` | Log level: `debug`, `info`, `warn`, or `error` |

Example class confidence configuration:

```yaml
person: 0.3
```

This keeps `person` detections with a confidence score of at least `0.3` and selects the corresponding class in the semantic mask.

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

Output messages inherit the timestamp and `frame_id` of the input depth image.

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

With `debug` enabled, also check the debug outputs:

```bash
ros2 topic hz /filtered_depth_mask
ros2 topic hz /filtered_depth_cloud
```

When depth images and AI segmentation results are synchronized correctly, `/filtered_depth_img` should be published continuously. If you customize the output topics, replace the topic names in the commands above with the actual names.

## 7. Usage Limitations

- The depth image and AI segmentation result must represent the same scene from the same camera viewpoint.
- The two input streams use exact timestamp synchronization; messages with different timestamps are not processed together.
- This node does not perform image distortion correction or TF frame transformations.
- The valid-depth mask and XYZ point cloud are debug outputs and are published only when `debug=true`.

## 8. License

This project is open source under the Apache License 2.0.
