# Copyright 2025 perception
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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    """在板端统一启动双 MIPI、StereoNet、YOLOv8-Seg 和 AI Mask。"""
    package_share = get_package_share_directory(
        "ai_seg_mask_pointcloud_roi_extractor"
    )
    dnn_config_file = os.path.join(
        package_share, "config", "yolov8segworkconfig.json"
    )

    launch_arguments = [
        DeclareLaunchArgument(
            "use_extractor",
            default_value="false",
            description="true：仅保留 ROI；false：剔除 ROI",
        ),
        DeclareLaunchArgument(
            "debug",
            default_value="true",
            description="发布有效深度掩码和 XYZ 点云，供 RViz 展示",
        ),
        DeclareLaunchArgument(
            "time_debug",
            default_value="false",
            description="打印 AI Mask 各处理阶段耗时",
        ),
        DeclareLaunchArgument(
            "enable_web",
            default_value="true",
            description="启动 AI Mask 伪彩色深度可视化、JPEG 编码和 WebSocket",
        ),
        DeclareLaunchArgument(
            "web_fps",
            default_value="10",
            description="Web 图像最大输出帧率",
        ),
        DeclareLaunchArgument(
            "visual_max_depth",
            default_value="5.0",
            description="伪彩色显示的最大深度，单位米",
        ),
        DeclareLaunchArgument(
            "log_level",
            default_value="info",
            description="统一日志级别",
        ),
        DeclareLaunchArgument(
            "camera_device",
            default_value="default",
            description="MIPI 相机设备或型号配置",
        ),
        DeclareLaunchArgument(
            "camera_fps",
            default_value="30.0",
            description="双目相机帧率",
        ),
    ]

    # 直接启动 MIPI 和 StereoNet，避免 Web Visual 包装层把 ROS_LOG_DIR
    # 强制设置为 sunrise 用户无写权限的 /userdata/.roslog。
    # 相机参数与 run_stereo.sh 保持一致。
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("mipi_cam"),
                "launch",
                "mipi_cam_dual_channel.launch.py",
            )
        ),
        launch_arguments={
            "mipi_image_width": "640",
            "mipi_image_height": "352",
            "mipi_sub_image_width": "640",
            "mipi_sub_image_height": "352",
            "mipi_image_framerate": LaunchConfiguration("camera_fps"),
            "mipi_io_method": "ros",
            "mipi_video_device": LaunchConfiguration("camera_device"),
            "device_mode": "dual",
            "dual_combine": "1",
            "mipi_frame_ts_type": "realtime",
            "mipi_gdc_enable": "True",
            "mipi_lpwm_enable": "True",
            "mipi_rotation": "0.0",
            "mipi_channel": "2",
            "mipi_channel2": "0",
            "mipi_cal_rotation": "0.0",
            "mipi_out_format": "nv12",
            "log_level": LaunchConfiguration("log_level"),
        }.items(),
    )

    stereonet_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("hobot_stereonet"),
                "launch",
                "stereonet_model.launch.py",
            )
        ),
        launch_arguments={
            "stereonet_model_file_path": os.path.join(
                get_package_share_directory("hobot_stereonet"),
                "config",
                "DStereoV2.4_int16.bin",
            ),
            "stereo_node_name": "StereoNetNode",
            "uncertainty_th": "-0.10",
            "stereo_image_topic": "/image_combine_raw",
            "camera_info_topic": "/image_combine_raw/right/camera_info",
            "left_camera_info_topic": "/image_combine_raw/left/camera_info",
            "depth_image_topic": "/StereoNetNode/stereonet_depth",
            "depth_camera_info_topic": "/StereoNetNode/stereonet_depth/camera_info",
            "publish_pcd_enabled": "True",
            "publish_rectify_bgr": "False",
            "publish_origin_enable": "True",
            "publish_visual_enabled": "True",
            "stereonet_frame_id": "camera_link",
            "calib_method": "none",
            "render_type": "distance",
            "save_result_flag": "False",
            "use_local_image_flag": "False",
            "log_level": LaunchConfiguration("log_level"),
        }.items(),
    )

    # 不纳入 dnn_node_example 自带的相机 Launch，避免重复打开相机。
    dnn_node = Node(
        package="dnn_node_example",
        executable="example",
        name="yolov8_seg_node",
        output="screen",
        parameters=[
            {
                "feed_type": 1,
                "is_shared_mem_sub": 0,
                "ros_img_topic_name": "/image_left_raw",
                "config_file": dnn_config_file,
                "msg_pub_topic_name": "/hobot_dnn_detection",
                "dump_render_img": 0,
            }
        ],
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("log_level"),
        ],
    )

    ai_mask_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                package_share,
                "launch",
                "ai_seg_mask_pointcloud_roi_extractor.py",
            )
        ),
        launch_arguments={
            "launch_container": "True",
            "container_name": "perception_container",
            "depth_image_topic": "/StereoNetNode/stereonet_depth",
            "detect_info_topic": "/hobot_dnn_detection",
            "class_info_topic": "/hobot_dnn_detection_info",
            "camera_info_topic": "/StereoNetNode/stereonet_depth/camera_info",
            "camera_width": "640",
            "camera_height": "352",
            "use_extractor": LaunchConfiguration("use_extractor"),
            "debug": LaunchConfiguration("debug"),
            "time_debug": LaunchConfiguration("time_debug"),
            "log_level": LaunchConfiguration("log_level"),
        }.items(),
    )

    # 可视化只读取 AI Mask 已处理的深度，不参与 ROI 计算。
    visualizer_node = Node(
        package="ai_seg_mask_pointcloud_roi_extractor",
        executable="ai_mask_depth_visualizer",
        name="ai_mask_depth_visualizer",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_web")),
        parameters=[
            {
                "color_topic": "/image_left_raw",
                "depth_topic": "/filtered_depth_img",
                "visual_topic": "/ai_mask/depth_visual",
                "max_depth": LaunchConfiguration("visual_max_depth"),
            }
        ],
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("log_level"),
        ],
    )

    codec_node = Node(
        package="hobot_codec",
        executable="hobot_codec_republish",
        name="ai_mask_depth_jpeg_encoder",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_web")),
        parameters=[
            {
                "channel": 1,
                "in_mode": "ros",
                "in_format": "bgr8",
                "out_mode": "ros",
                "out_format": "jpeg",
                "sub_topic": "/ai_mask/depth_visual",
                "pub_topic": "/ai_mask/depth_jpeg",
            }
        ],
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("log_level"),
        ],
    )

    websocket_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("websocket"),
                "launch",
                "websocket.launch.py",
            )
        ),
        condition=IfCondition(LaunchConfiguration("enable_web")),
        launch_arguments={
            "websocket_image_topic": "/ai_mask/depth_jpeg",
            "websocket_image_type": "mjpeg",
            "websocket_only_show_image": "True",
            "websocket_output_fps": LaunchConfiguration("web_fps"),
            "websocket_channel": "0",
            "log_level": LaunchConfiguration("log_level"),
        }.items(),
    )

    return LaunchDescription(
        launch_arguments
        + [
            camera_launch,
            stereonet_launch,
            dnn_node,
            ai_mask_launch,
            visualizer_node,
            codec_node,
            websocket_launch,
        ]
    )
