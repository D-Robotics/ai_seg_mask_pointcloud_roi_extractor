// Copyright 2025 perception
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>

#include "ai_seg_mask_pointcloud_roi_extractor/ai_seg_mask_pointcloud_roi_extractor.hpp"

namespace seg_mask_roi_extractor
{
    void AISegMaskPointCloudROIExtractor::colorImageCallback(
        const sensor_msgs::msg::Image::SharedPtr msg)
    {
        if (!msg)
        {
            return;
        }
        constexpr size_t max_color_frames = 60;
        std::lock_guard<std::mutex> lock(color_mutex_);
        color_buffer_.push_back(msg);
        while (color_buffer_.size() > max_color_frames)
        {
            color_buffer_.pop_front();
        }
    }

    void AISegMaskPointCloudROIExtractor::getColorImage(
        const std_msgs::msg::Header &header, cv::Mat &color_img)
    {
        color_img.release();
        initializeColorSubscriber();

        sensor_msgs::msg::Image::SharedPtr color_msg;
        double image_delta = std::numeric_limits<double>::infinity();
        {
            std::lock_guard<std::mutex> lock(color_mutex_);
            for (const auto &candidate : color_buffer_)
            {
                const double delta = std::abs(
                    (rclcpp::Time(header.stamp) -
                     rclcpp::Time(candidate->header.stamp)).seconds());
                if (delta < image_delta)
                {
                    image_delta = delta;
                    color_msg = candidate;
                }
            }
        }

        if (!color_msg || image_delta > 0.1)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 3000,
                "No color frame within 0.1 s of the depth image; RGB outputs are skipped and point clouds use white");
            return;
        }

        try
        {
            if (color_msg->encoding == "nv12")
            {
                const size_t expected =
                    static_cast<size_t>(color_msg->step) * color_msg->height * 3 / 2;
                if (color_msg->step < color_msg->width || color_msg->data.size() < expected)
                {
                    RCLCPP_ERROR_THROTTLE(
                        get_logger(), *get_clock(), 3000, "Invalid NV12 image layout");
                    return;
                }
                cv::Mat nv12(
                    static_cast<int>(color_msg->height * 3 / 2),
                    static_cast<int>(color_msg->width), CV_8UC1,
                    const_cast<uint8_t *>(color_msg->data.data()), color_msg->step);
                cv::cvtColor(nv12, color_img, cv::COLOR_YUV2BGR_NV12);
            }
            else if (color_msg->encoding == sensor_msgs::image_encodings::BGR8 ||
                     color_msg->encoding == sensor_msgs::image_encodings::RGB8)
            {
                color_img = cv_bridge::toCvCopy(
                    color_msg, sensor_msgs::image_encodings::BGR8)->image;
            }
            else
            {
                RCLCPP_ERROR_THROTTLE(
                    get_logger(), *get_clock(), 3000,
                    "Unsupported color encoding: %s (expected nv12, bgr8 or rgb8)",
                    color_msg->encoding.c_str());
            }
        }
        catch (const cv::Exception &e)
        {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 3000, "Color conversion failed: %s", e.what());
            color_img.release();
        }
        catch (const cv_bridge::Exception &e)
        {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 3000, "cv_bridge failed: %s", e.what());
            color_img.release();
        }
    }

    void AISegMaskPointCloudROIExtractor::parserDepthMaskCallback(const sensor_msgs::msg::Image::ConstSharedPtr &depth_msg,
                                                      const ai_msgs::msg::PerceptionTargets::ConstSharedPtr &detect_info_msg)
    {
        const auto callback_start = std::chrono::steady_clock::now();

        // Check if messages are valid
        if (!depth_msg || !detect_info_msg)
        {
            RCLCPP_ERROR(get_logger(), "Invalid depth or detect info message received !");
            return;
        }
        if (!params_->enable_removal && !params_->enable_extraction)
        {
            return;
        }

        RUN_AND_TIMING_PREFIX(
            "DEPTH_MASK_Callback",
            params_->time_debug,
            parserDepthMask(depth_msg, detect_info_msg, callback_start));
    }


    void AISegMaskPointCloudROIExtractor::parserDepthMask(const sensor_msgs::msg::Image::ConstSharedPtr &depth_msg,
                                                        const ai_msgs::msg::PerceptionTargets::ConstSharedPtr &detect_info_msg,
                                                        const std::chrono::steady_clock::time_point callback_start)
    {
        // ===================Check if messages are valid============================
        if (!depth_msg || !detect_info_msg) 
        {
            RCLCPP_ERROR(get_logger(), "Invalid depth or detect info message received !");
            return;
        }

        rclcpp::Time depth_time(depth_msg->header.stamp);
        if (params_->time_debug && params_->debug)
        {
            rclcpp::Time now = this->get_clock()->now();
            rclcpp::Time detect_time(detect_info_msg->header.stamp);
            rclcpp::Duration depth_delay = now - depth_time;
            rclcpp::Duration detect_info_delay = now - detect_time;
            rclcpp::Duration msg_time_diff = depth_time - detect_time;

            RCLCPP_INFO(get_logger(), "Received synchronized depth and mask messages");
            
            RCLCPP_INFO(get_logger(), "Depth Msg timestamp: %d.%09u", 
                                        depth_msg->header.stamp.sec, depth_msg->header.stamp.nanosec);
            RCLCPP_INFO(get_logger(), "Detect-Info Msg timestamp: %d.%09u", 
                                        detect_info_msg->header.stamp.sec, detect_info_msg->header.stamp.nanosec);
            
            RCLCPP_INFO(get_logger(), "Depth Msg publish-subscribe delay: %.3f ms (%.6f s)", 
                                        depth_delay.nanoseconds() / 1000000.0, depth_delay.seconds());
            RCLCPP_INFO(get_logger(), "Detect-Info Msg publish-subscribe delay: %.3f ms (%.6f s)", 
                                        detect_info_delay.nanoseconds() / 1000000.0, detect_info_delay.seconds());
            RCLCPP_INFO(get_logger(), "Depth-Mask Msg time difference: %.3f ms (%.6f s)", 
                                        std::llabs(msg_time_diff.nanoseconds()) / 1000000.0, 
                                        std::abs(msg_time_diff.seconds()));
        }

        std::string frame_id = depth_msg->header.frame_id;
        double time_stamp = headerTimeStampTimeToDoubleSec(depth_msg->header);

        if (last_time_ == -std::numeric_limits<double>::infinity())
        {
            last_time_ = time_stamp;
        }
        else
        {
            double time_diff = std::abs(time_stamp - last_time_);
            if (time_diff > sync_time_delta_)
            {
                RCLCPP_WARN(get_logger(), "The delay of time synchronization between the depth map and mask exceeds the set threshold, current_time=%f(s), last_time=%f(s), delta=%f(s)", 
                            time_stamp, last_time_, time_diff);
            }
            last_time_ = time_stamp;
            last_receive_time_ = depth_time;
        }

        // ==========================Parse Depth Map====================================
        cv::Mat depth_img = cv::Mat::zeros(params_->camera_height, params_->camera_width, CV_16UC1);
        bool parser_status_status;
        RUN_AND_TIMING_PREFIX("PARSER_DEPTH", 
                        params_->time_debug, 
                        parser_status_status = parserDepth(depth_msg, depth_img));
        if (!parser_status_status)
        {
            RCLCPP_ERROR(get_logger(), "Depth map parsing failed !");
            return;
        }

        // ====================Parse detection information to generate a valid region mask======
        SemanticPointCloudBuildData semantic_data;
        SemanticPointCloudBuildData *semantic_data_ptr =
            params_->enable_extraction ? &semantic_data : nullptr;

        cv::Mat mask_img = cv::Mat::zeros(params_->camera_height, params_->camera_width, CV_8UC1);
        bool parser_detect_info_status;
        RUN_AND_TIMING_PREFIX("PARSER_DETECT_INFO", 
                            params_->time_debug, 
                            parser_detect_info_status = parserDetectInfo(
                                detect_info_msg, mask_img, semantic_data_ptr));
        if (!parser_detect_info_status) 
        {
            RCLCPP_ERROR(get_logger(), "Detect info parsing failed !");
            return;
        }

        // 剔除和提取共享原始 ROI，但分别执行形态学和处理链。
        // 剔除以深度图为正常输出终点，debug=true 时额外生成调试点云；
        // 提取始终生成点云，并以点云发布作为处理终点。
        const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
        cv::Mat removal_mask;
        cv::Mat extraction_mask;
        cv::Mat color_img;
        bool color_requested = false;

        const bool need_rgb_visualization = params_->enable_rgb_visualization &&
            ((segmentation_rgb_pub_ && segmentation_rgb_pub_->get_subscription_count() > 0) ||
             (params_->enable_removal && roi_removal_rgb_pub_ &&
              roi_removal_rgb_pub_->get_subscription_count() > 0) ||
             (params_->enable_extraction && roi_extraction_rgb_pub_ &&
              roi_extraction_rgb_pub_->get_subscription_count() > 0));

        if (params_->enable_removal)
        {
            RUN_AND_TIMING_PREFIX("DILATE_ROI_MASK",
                                params_->time_debug,
                                cv::dilate(mask_img, removal_mask, kernel,
                                           cv::Point(-1, -1), params_->dilate_iter_num));

            cv::Mat removal_depth = depth_img.clone();
            bool removal_status;
            RUN_AND_TIMING_PREFIX("APPLY_DEPTH_MASK_REMOVAL",
                                params_->time_debug,
                                removal_status = applyDepthMask(removal_mask, removal_depth, false));
            if (!removal_status)
            {
                RCLCPP_ERROR(get_logger(), "Failed to apply ROI removal mask to the depth image");
            }
            else
            {
                RUN_AND_TIMING_PREFIX("PUBLIC_FILTERED_DEPTH_REMOVAL",
                    params_->time_debug,
                    pubImage(time_stamp, frame_id, removal_depth, filtered_depth_pub_));

                // 剔除指标只覆盖同步回调入口到剔除深度图发布完成，
                // 不包含后续 debug 点云和 RGB 渲染。
                const auto removal_depth_published = std::chrono::steady_clock::now();
                std_msgs::msg::Float64 latency_message;
                latency_message.data = std::chrono::duration<double, std::milli>(
                    removal_depth_published - callback_start).count();
                removal_latency_pub_->publish(latency_message);

                if (params_->debug)
                {
                    cv::Mat depth_mask;
                    bool generate_mask_status;
                    RUN_AND_TIMING_PREFIX("GENERATE_MASK_BY_DEPTH",
                                        params_->time_debug,
                                        generate_mask_status = generateMaskByDepth(removal_depth, depth_mask));
                    if (generate_mask_status)
                    {
                        RUN_AND_TIMING_PREFIX("PUBLIC_FILTERED_DEPTH_MASK",
                            params_->time_debug,
                            pubImage(time_stamp, frame_id, depth_mask, filtered_depth_mask_pub_));
                    }
                    else
                    {
                        RCLCPP_ERROR(get_logger(), "Failed to obtain the mask of the removal depth map");
                    }

                    color_requested = true;
                    RUN_AND_TIMING_PREFIX("GET_POINT_CLOUD_COLOR",
                                    params_->time_debug,
                                    getColorImage(depth_msg->header, color_img));
                    cv::Mat mask_label = cv::Mat::zeros(mask_img.size(), CV_8UC1);
                    pcl::PointCloud<pcl::PointXYZRGB>::Ptr removal_cloud(
                        new pcl::PointCloud<pcl::PointXYZRGB>);
                    bool generate_removal_cloud;
                    RUN_AND_TIMING_PREFIX("CONVERT_DEPTH_TO_POINT_CLOUD_REMOVAL",
                                    params_->time_debug,
                                    generate_removal_cloud = convertDepthToPointcloud(
                                        removal_depth, mask_label, color_img, removal_cloud));
                    if (generate_removal_cloud)
                    {
                        RUN_AND_TIMING_PREFIX("PUBLIC_FILTERED_POINT_CLOUD_REMOVAL",
                                    params_->time_debug,
                                    pubPointCloud(removal_cloud, frame_id, time_stamp, filtered_cloud_pub_));
                    }
                    else
                    {
                        RCLCPP_ERROR(get_logger(), "Removal depth to point cloud conversion failed");
                    }
                }
            }
        }

        if (params_->enable_extraction)
        {
            const int erode_iterations = std::max(0, params_->erode_iter_num);
            RUN_AND_TIMING_PREFIX("ERODE_ROI_MASK",
                                params_->time_debug,
                                cv::erode(mask_img, extraction_mask, kernel,
                                          cv::Point(-1, -1), erode_iterations));

            cv::Mat extraction_depth = depth_img.clone();
            bool extraction_status;
            RUN_AND_TIMING_PREFIX("APPLY_DEPTH_MASK_EXTRACTION",
                                params_->time_debug,
                                extraction_status = applyDepthMask(extraction_mask, extraction_depth, true));
            if (!extraction_status)
            {
                RCLCPP_ERROR(get_logger(), "Failed to apply ROI extraction mask to the depth image");
            }
            else
            {
                RUN_AND_TIMING_PREFIX("PUBLIC_FILTERED_DEPTH_EXTRACTION",
                    params_->time_debug,
                    pubImage(time_stamp, frame_id, extraction_depth, filtered_depth_extraction_pub_));

                if (!color_requested)
                {
                    color_requested = true;
                    RUN_AND_TIMING_PREFIX("GET_POINT_CLOUD_COLOR",
                                    params_->time_debug,
                                    getColorImage(depth_msg->header, color_img));
                }
                cv::Mat mask_label = cv::Mat::zeros(mask_img.size(), CV_8UC1);
                pcl::PointCloud<PointXYZRGBSemantic>::Ptr extraction_cloud(
                    new pcl::PointCloud<PointXYZRGBSemantic>);
                bool generate_extraction_cloud;
                RUN_AND_TIMING_PREFIX("CONVERT_DEPTH_TO_POINT_CLOUD_EXTRACTION",
                                params_->time_debug,
                                generate_extraction_cloud = convertDepthToSemanticPointcloud(
                                    extraction_depth, mask_label, color_img, semantic_data,
                                    extraction_cloud));
                if (generate_extraction_cloud)
                {
                    RUN_AND_TIMING_PREFIX("PUBLIC_FILTERED_POINT_CLOUD_EXTRACTION",
                                params_->time_debug,
                                pubPointCloud(extraction_cloud, frame_id, time_stamp,
                                              filtered_cloud_extraction_pub_));

                    // 提取指标的终点是提取点云完成 publish 调用。
                    const auto extraction_cloud_published = std::chrono::steady_clock::now();
                    std_msgs::msg::Float64 latency_message;
                    latency_message.data = std::chrono::duration<double, std::milli>(
                        extraction_cloud_published - callback_start).count();
                    extraction_latency_pub_->publish(latency_message);
                }
                else
                {
                    RCLCPP_ERROR(get_logger(), "Extraction depth to point cloud conversion failed");
                }
            }
        }

        if (need_rgb_visualization)
        {
            if (!color_requested)
            {
                getColorImage(depth_msg->header, color_img);
            }
            if (!color_img.empty())
            {
                publishRgbVisualizations(
                    *detect_info_msg, color_img, removal_mask, extraction_mask,
                    depth_msg->header);
            }
        }
        return;
    }

    bool AISegMaskPointCloudROIExtractor::parserDepth(const sensor_msgs::msg::Image::ConstSharedPtr depth_msg,
                                            cv::Mat &depth_img)
    {
        // Convert ROS messages to OpenCV images
        cv_bridge::CvImagePtr depth_cv_ptr;
        if (depth_msg->encoding != sensor_msgs::image_encodings::MONO16 and depth_msg->encoding != sensor_msgs::image_encodings::TYPE_16UC1)
        {
            RCLCPP_ERROR(get_logger(), "Depth image encoding must be MONO16 or TYPE_16UC1 !");
            return false;
        }

        try
        {
            depth_cv_ptr = cv_bridge::toCvCopy(depth_msg, depth_msg->encoding);
        }
        catch (cv_bridge::Exception &e)
        {
            RCLCPP_ERROR(get_logger(), "=> cv_bridge exception: %s", e.what());
            return false;
        }
        depth_img = depth_cv_ptr->image;

        if (depth_img.rows != static_cast<int>(params_->camera_height) || 
            depth_img.cols != static_cast<int>(params_->camera_width))
        {
            RCLCPP_ERROR(get_logger(), "Depth image size must be %zu x %zu !", params_->camera_height, params_->camera_width);
            return false;
        }

        return true;
    }

    bool AISegMaskPointCloudROIExtractor::parserDetectInfo(const ai_msgs::msg::PerceptionTargets::ConstSharedPtr &detect_info_msg,
                                                    cv::Mat &mask_img,
                                                    SemanticPointCloudBuildData *semantic_data)
    {
        if (semantic_data)
        {
            semantic_data->boxes.clear();
            semantic_data->class_id_mask.release();
        }

        std::vector<BoxInfo> filtered_all_box_info;
        cv::Mat seg_mask;
        cv::Mat detect_valid_area_mask  = cv::Mat::zeros(params_->camera_height, params_->camera_width, CV_8UC1);

        auto class_names_id = getClassNamesInfo();
        if (class_names_id.empty()) 
        {
            RCLCPP_ERROR(get_logger(), "class_names_id is empty, no class info loaded!");
            return false;
        } 

        if (detect_info_msg->targets.empty())
        {
            RCLCPP_WARN(get_logger(), "detect_info_msg->targets is empty!");
            return true;
        }

        for (const auto &target : detect_info_msg->targets)
        {
            // Get name
            std::string class_name = target.type;

            // Get id
            size_t id = class_names_id[class_name];

            if (class_name == Semantic_Segmentation_Mask_Label)
            {
                auto captures = target.captures[0];

                RCLCPP_DEBUG(get_logger(), "captures img: width = %d, height=%d", captures.img.width, captures.img.height);

                // 目前PerceptionTargets.msg的capture是float数组，但存储的类别标签的int
                seg_mask = cv::Mat(captures.img.height, captures.img.width, CV_32FC1);
                if (seg_mask.total() != captures.features.size()) 
                {
                    RCLCPP_ERROR(get_logger(), "Features size(%zu) mismatch with seg_mask size(%ld)!", 
                                captures.features.size(), seg_mask.total());
                    return false;
                }

                std::memcpy(seg_mask.data, captures.features.data(), captures.features.size() * sizeof(float));
                seg_mask.convertTo(seg_mask, CV_8UC1);

                if (semantic_data)
                {
                    // 保留类别 ID，供点云转换时为每个点写入语义信息。
                    cv::resize(seg_mask, semantic_data->class_id_mask,
                               cv::Size(params_->camera_width, params_->camera_height),
                               0, 0, cv::INTER_NEAREST);
                }

                cv::Mat mask_valid = cv::Mat::zeros(seg_mask.size(), CV_8UC1);
                for (const auto& pair : target_names_confindece_) 
                {
                    int mask_id = class_names_id[pair.first] + 1;
                    mask_valid |= (seg_mask == mask_id);
                }

                cv::resize(mask_valid, 
                        seg_mask, 
                        cv::Size(seg_mask.cols * MASK_DOWNSAMPLING_RATIO, seg_mask.rows * MASK_DOWNSAMPLING_RATIO), 
                        0, 
                        0, 
                        cv::INTER_NEAREST);

                if (seg_mask.rows !=  static_cast<int>(params_->camera_height) || 
                    seg_mask.cols !=  static_cast<int>(params_->camera_width))
                {
                    RCLCPP_ERROR(get_logger(), "Image seg_mask size must be %zu x %zu !", params_->camera_height, params_->camera_width);
                    return false;
                }
                continue;
            }

            for (const auto &roi : target.rois)
            {
                // Get confindece
                double confidence = roi.confidence;

                if (target_names_confindece_.count(class_name) ==0 || confidence < target_names_confindece_[class_name])
                {
                    RCLCPP_DEBUG(get_logger(), "class_name = %s, confinence=%f, target_names_confindece=%f", 
                                                class_name.c_str(), 
                                                confidence, 
                                                target_names_confindece_[class_name]);
                    continue;
                }

                // RCLCPP_INFO(get_logger(), "CLASS_NAME = %s", class_name.c_str());

                BoxInfo box_info;
                {
                    box_info.name = class_name;
                    box_info.id = id;
                    box_info.confidence = confidence;
                    box_info.x_offset = roi.rect.x_offset;
                    box_info.y_offset = roi.rect.y_offset;
                    box_info.width = roi.rect.width;
                    box_info.height = roi.rect.height;

                    if (static_cast<size_t>(box_info.x_offset + box_info.width) > params_->camera_width || 
                        static_cast<size_t>(box_info.y_offset + box_info.height) > params_->camera_height) 
                    {
                        RCLCPP_WARN(get_logger(), "The size of the detection box exceeds the size of the image.");
                        continue;
                    }
                    cv::Rect rect(box_info.x_offset, box_info.y_offset, box_info.width, box_info.height);
                    detect_valid_area_mask(rect).setTo(255);
                }
                
                filtered_all_box_info.push_back(box_info);
            }
        }

        if (seg_mask.size() != detect_valid_area_mask.size())
        {
            RCLCPP_ERROR(get_logger(), "Image seg_mask size %d x %d must be quivalent to detect_valid_area_mask size %d x %d !", 
                                        seg_mask.rows, 
                                        seg_mask.cols, 
                                        detect_valid_area_mask.rows, 
                                        detect_valid_area_mask.cols);
            return false;
        }
        cv::bitwise_and(seg_mask, detect_valid_area_mask, mask_img);
        if (semantic_data)
        {
            semantic_data->boxes = std::move(filtered_all_box_info);
        }

        return true;
    }

    void AISegMaskPointCloudROIExtractor::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(camera_info_mutex_);

        if(!msg)
        {
            RCLCPP_ERROR(get_logger(), "Invalid camera info message received");
            return;
        }

        camera_info_ = msg;

        params_->camera_height = msg->height;

        params_->camera_width = msg->width;
        
        // Log camera info received
        RCLCPP_INFO(get_logger(), "Camera info received with frame_id: %s", camera_info_->header.frame_id.c_str());
        RCLCPP_INFO(get_logger(), "Camera Height = %ld, Width = %ld", params_->camera_height, params_->camera_width);
        RCLCPP_INFO(get_logger(), "Camera intrinsic matrix:");
        RCLCPP_INFO(get_logger(), "  fx: %.4f, fy: %.4f, cx: %.4f, cy: %.4f", 
                                    camera_info_->k[0], 
                                    camera_info_->k[4], 
                                    camera_info_->k[2], 
                                    camera_info_->k[5]);

        // Unsubscribe from camera info topic after receiving the first message
        camera_info_sub_.reset();

        return;
    }
  
    sensor_msgs::msg::CameraInfo::SharedPtr AISegMaskPointCloudROIExtractor::getCameraInfo()
    {
        std::lock_guard<std::mutex> lock(camera_info_mutex_);
        return camera_info_;
    }
  

    void AISegMaskPointCloudROIExtractor::classInfoCallback(const ai_msgs::msg::PerceptionInfo::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(class_info_mutex_);

        if(!msg)
        {
            RCLCPP_ERROR(get_logger(), "Invalid class names message received");
            return;
        }
        RCLCPP_INFO(get_logger(), "Class_Info_Callback W:%d H:%d Class_Size:%ld", msg->width, msg->height, msg->class_names.size());

        for (size_t idx = 0; idx < msg->class_names.size(); idx++)
        {
            class_names_id_[msg->class_names[idx]] = idx;
        }

        if (class_names_id_.empty()) 
        {
            RCLCPP_WARN(get_logger(), "class_names_id_ is empty!");
            return;
        }

        RCLCPP_INFO(get_logger(), "Model_Class_Info : ");
        for (const auto& pair : class_names_id_) 
        {
            RCLCPP_INFO(get_logger(), "----------Name: %s  --> ID: %zu", pair.first.c_str(), pair.second);
        }

        // Unsubscribe from class names info topic after receiving the first message
        class_info_sub_.reset();

        return;

    }

    std::map<std::string, size_t> AISegMaskPointCloudROIExtractor::getClassNamesInfo()
    {
        std::lock_guard<std::mutex> lock(class_info_mutex_);
        return class_names_id_;
    }

    bool AISegMaskPointCloudROIExtractor::convertDepthToPointcloud(
        const cv::Mat &depth,
        const cv::Mat &mask,
        const cv::Mat &color,
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr &cloud)
    {
        if (depth.size() != mask.size())
        {
            RCLCPP_ERROR(get_logger(), "Depth and mask images have different sizes! Skipping processing.");
            return false;
        }

        auto camera_info = getCameraInfo();
        if (!camera_info)
        {
            RCLCPP_WARN(get_logger(), "Camera info not available, cannot convert to point cloud");
            return false;
        }

        if (!cloud)
        {
            cloud.reset(new pcl::PointCloud<pcl::PointXYZRGB>);
        }
        cloud->clear();
        cloud->points.reserve(depth.total());

        bool has_color = !color.empty();
        if (has_color && (color.size() != depth.size() || color.type() != CV_8UC3))
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 3000,
                "Color image must be 8UC3 and match the depth size; publishing white points");
            has_color = false;
        }

        try
        {
            const double fx = camera_info->k[0];
            const double fy = camera_info->k[4];
            const double cx = camera_info->k[2];
            const double cy = camera_info->k[5];

            for (int v = 0; v < depth.rows; ++v)
            {
                const uint16_t *depth_row = depth.ptr<uint16_t>(v);
                const uchar *mask_row = mask.ptr<uchar>(v);
                const cv::Vec3b *color_row =
                    has_color ? color.ptr<cv::Vec3b>(v) : nullptr;

                for (int u = 0; u < depth.cols; ++u)
                {
                    if (mask_row[u] == 255)
                    {
                        continue;
                    }

                    const float depth_value = depth_row[u] * DEPTH_SACLAE;
                    if (depth_value <= params_->min_depth ||
                        depth_value > params_->max_depth ||
                        std::isnan(depth_value) || std::isinf(depth_value))
                    {
                        continue;
                    }

                    pcl::PointXYZRGB point;
                    point.x = (static_cast<float>(u) - cx) * depth_value / fx;
                    point.y = (static_cast<float>(v) - cy) * depth_value / fy;
                    point.z = depth_value;
                    point.a = 255;
                    if (color_row)
                    {
                        const cv::Vec3b &bgr = color_row[u];
                        point.r = bgr[2];
                        point.g = bgr[1];
                        point.b = bgr[0];
                    }
                    else
                    {
                        point.r = 255;
                        point.g = 255;
                        point.b = 255;
                    }
                    cloud->push_back(point);
                }
            }

            cloud->width = cloud->size();
            cloud->height = 1;
            cloud->is_dense = false;
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(get_logger(), "Error converting depth to point cloud: %s", e.what());
            return false;
        }

        return true;
    }

    bool AISegMaskPointCloudROIExtractor::convertDepthToSemanticPointcloud(
        const cv::Mat &depth,
        const cv::Mat &mask,
        const cv::Mat &color,
        const SemanticPointCloudBuildData &semantic_data,
        pcl::PointCloud<PointXYZRGBSemantic>::Ptr &cloud)
    {
        if (depth.size() != mask.size())
        {
            RCLCPP_ERROR(get_logger(), "Depth and mask images have different sizes! Skipping processing.");
            return false;
        }
        if (!semantic_data.boxes.empty() &&
            (semantic_data.class_id_mask.size() != depth.size() ||
             semantic_data.class_id_mask.type() != CV_8UC1))
        {
            RCLCPP_ERROR(get_logger(), "Invalid class ID mask for semantic point cloud generation");
            return false;
        }

        auto camera_info = getCameraInfo();
        if (!camera_info)
        {
            RCLCPP_WARN(get_logger(), "Camera info not available, cannot convert to point cloud");
            return false;
        }

        if (!cloud)
        {
            cloud.reset(new pcl::PointCloud<PointXYZRGBSemantic>);
        }
        cloud->clear();
        cloud->points.reserve(depth.total());

        bool has_color = !color.empty();
        if (has_color && (color.size() != depth.size() || color.type() != CV_8UC3))
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 3000,
                "Color image must be 8UC3 and match the depth size; publishing white points");
            has_color = false;
        }

        try
        {
            const double fx = camera_info->k[0];
            const double fy = camera_info->k[4];
            const double cx = camera_info->k[2];
            const double cy = camera_info->k[5];

            for (int v = 0; v < depth.rows; ++v)
            {
                const uint16_t *depth_row = depth.ptr<uint16_t>(v);
                const uchar *mask_row = mask.ptr<uchar>(v);
                const uchar *class_id_row = semantic_data.boxes.empty()
                    ? nullptr : semantic_data.class_id_mask.ptr<uchar>(v);
                const cv::Vec3b *color_row =
                    has_color ? color.ptr<cv::Vec3b>(v) : nullptr;

                for (int u = 0; u < depth.cols; ++u)
                {
                    if (mask_row[u] == 255)
                    {
                        continue;
                    }

                    const float depth_value = depth_row[u] * DEPTH_SACLAE;
                    if (depth_value <= params_->min_depth ||
                        depth_value > params_->max_depth ||
                        std::isnan(depth_value) || std::isinf(depth_value))
                    {
                        continue;
                    }

                    std::int32_t class_id = -1;
                    std::int32_t instance_id = -1;
                    float confidence = 0.0F;
                    for (size_t index = 0; index < semantic_data.boxes.size(); ++index)
                    {
                        const auto &box = semantic_data.boxes[index];
                        if (u < box.x_offset || u >= box.x_offset + box.width ||
                            v < box.y_offset || v >= box.y_offset + box.height ||
                            class_id_row[u] != static_cast<int>(box.id) + 1)
                        {
                            continue;
                        }

                        class_id = static_cast<std::int32_t>(box.id);
                        confidence = static_cast<float>(box.confidence);
                        instance_id = static_cast<std::int32_t>(index);
                        break;
                    }

                    PointXYZRGBSemantic point;
                    point.x = (static_cast<float>(u) - cx) * depth_value / fx;
                    point.y = (static_cast<float>(v) - cy) * depth_value / fy;
                    point.z = depth_value;
                    point.a = 255;
                    if (color_row)
                    {
                        const cv::Vec3b &bgr = color_row[u];
                        point.r = bgr[2];
                        point.g = bgr[1];
                        point.b = bgr[0];
                    }
                    else
                    {
                        point.r = 255;
                        point.g = 255;
                        point.b = 255;
                    }
                    point.class_id = class_id;
                    point.confidence = confidence;
                    point.instance_id = instance_id;
                    cloud->push_back(point);
                }
            }

            cloud->width = cloud->size();
            cloud->height = 1;
            cloud->is_dense = false;
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(get_logger(), "Error converting semantic depth to point cloud: %s", e.what());
            return false;
        }

        return true;
    }

    bool AISegMaskPointCloudROIExtractor::applyDepthMask(
        const cv::Mat &mask, cv::Mat &depth_img, bool extract_roi)
    {
        if (mask.empty() || depth_img.empty())
        {
            RCLCPP_ERROR(get_logger(), "Mask or depth_img is empty!");
            return false;
        }

        if (mask.size() != depth_img.size()) 
        {
            RCLCPP_ERROR(get_logger(), "Mask and depth_img size mismatch! mask: %dx%d, depth: %dx%d",
                        mask.cols, mask.rows, depth_img.cols, depth_img.rows);
            return false;
        }

        if (mask.type() != CV_8UC1) 
        {
            RCLCPP_ERROR(get_logger(), "Mask must be single-channel CV_8UC1 (type=0)! Current type: %d", mask.type());
            return false;
        }

        const int depth_type = depth_img.type();
        if (depth_type != CV_32FC1 && depth_type != CV_16UC1) 
        {
            RCLCPP_ERROR(get_logger(), "Depth_img only supports CV_32FC1(5)/CV_16UC1(2)! Current type: %d", depth_type);
            return false;
        }

        try 
        {
            const uchar* mask_data = mask.data;
            // Bytes per row (adapted to continuous/discontinuous matrix)
            const size_t mask_step = mask.step; 
            const bool extract = extract_roi;

            auto set_depth_zero = [&](auto& depth_pixel, const int* pos) 
            {
                const size_t row = static_cast<size_t>(pos[0]); 
                const size_t col = static_cast<size_t>(pos[1]); 
                const uchar mask_pixel = mask_data[row * mask_step + col]; 
                const bool need_set_zero = extract ? (mask_pixel != 255) : (mask_pixel == 255);
                if (need_set_zero) 
                {
                    depth_pixel = 0; 
                }
            };

            if (depth_type == CV_32FC1) 
            {
                depth_img.forEach<float>(set_depth_zero);
            } 
            else 
            {
                depth_img.forEach<ushort>(set_depth_zero);
            }
        }
        catch (const cv::Exception& e) 
        {
            RCLCPP_ERROR(get_logger(), "Exception in applyDepthMask: %s", e.what());
            return false;
        }

        RCLCPP_DEBUG(get_logger(), "applyDepthMask success! Depth type: %s, extract_roi: %s",
                    (depth_type == CV_32FC1 ? "CV_32FC1" : "CV_16UC1"),
                    (extract_roi ? "true" : "false"));
        return true;
    }

    bool AISegMaskPointCloudROIExtractor::generateMaskByDepth(const cv::Mat& depth_img, cv::Mat& mask)
    {
        if (depth_img.empty())
        {
            RCLCPP_ERROR(get_logger(), "Input depth_img is empty!");
            return false;
        }

        int depth_type = depth_img.type();
        if (depth_type != CV_32FC1 && depth_type != CV_16UC1)
        {
            RCLCPP_ERROR(get_logger(), "Depth_img only support CV_32FC1(5)/CV_16UC1(2)! Current type: %d", depth_type);
            return false;
        }

        mask = cv::Mat::zeros(depth_img.size(), CV_8UC1);

        try
        {
            uchar* mask_ptr = mask.data;
            int mask_step = mask.isContinuous() ? mask.cols : mask.step; 
            auto genMaskFunc = [&](auto& depth_pixel, const int* pos) 
            {
                bool is_valid_depth = (depth_pixel > 0);
                if (is_valid_depth) 
                {
                    mask_ptr[pos[0] * mask_step + pos[1]] = 255;
                }
            };

            if (depth_type == CV_32FC1)
            {
                depth_img.forEach<float>(genMaskFunc);
            }
            else if (depth_type == CV_16UC1)
            {
                depth_img.forEach<ushort>(genMaskFunc);
            }
        }
        catch (const cv::Exception& e)
        {
            RCLCPP_ERROR(get_logger(), "Exception in generateMaskByDepth: %s", e.what());
            mask.release(); 
            return false;
        }

        RCLCPP_DEBUG(get_logger(), "Generate mask by depth success! Mask size: %dx%d", mask.cols, mask.rows);
        return true;
    }

} // namespace seg_mask_roi_extractor