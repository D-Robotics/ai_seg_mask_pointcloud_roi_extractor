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

#include <cmath>
#include <utility>

#include "ai_seg_mask_pointcloud_roi_extractor/ai_seg_mask_pointcloud_roi_extractor.hpp"

namespace seg_mask_roi_extractor
{
namespace
{
// 与 hobot_dnn/dnn_node_example 的 ImageUtils::Render 使用相同的颜色表。
// 来源：D-Robotics/hobot_dnn，dnn_node_example/include/image_utils.h。
constexpr uint8_t BGR_PALETTE[][3] = {
    {0, 0, 0},       {244, 35, 232},  {70, 70, 70},    {102, 102, 156},
    {190, 153, 153}, {153, 153, 153}, {250, 170, 30},  {220, 220, 0},
    {107, 142, 35},  {152, 251, 152}, {0, 130, 180},   {220, 20, 60},
    {255, 0, 0},     {0, 0, 142},     {0, 0, 70},      {0, 60, 100},
    {0, 80, 100},    {0, 0, 230},     {119, 11, 32},   {216, 191, 69},
    {50, 33, 199},   {108, 59, 247},  {249, 96, 97},   {97, 234, 195},
    {239, 202, 156}, {81, 177, 90},   {180, 100, 245}, {251, 146, 184},
    {245, 26, 209},  {56, 20, 144},   {210, 56, 241},  {19, 75, 171},
    {144, 17, 198},  {216, 105, 125}, {108, 212, 181}, {75, 189, 225},
    {137, 152, 226}, {210, 107, 81},  {130, 189, 63},  {4, 31, 139},
    {106, 202, 255}, {184, 64, 56},   {200, 69, 31},   {62, 129, 13},
    {19, 235, 0},    {255, 129, 8},   {238, 24, 80},   {176, 115, 54},
    {232, 100, 164}, {13, 192, 234},  {48, 140, 176},  {178, 145, 83},
    {115, 225, 250}, {18, 6, 98},     {34, 156, 78},   {74, 120, 22},
    {185, 5, 159},   {111, 133, 243}, {170, 252, 118}, {23, 29, 143},
    {237, 6, 163},   {104, 231, 87},  {18, 15, 185},   {45, 152, 178},
    {147, 116, 56},  {28, 197, 148},  {134, 46, 205},  {243, 200, 47},
    {5, 233, 70},    {224, 88, 0},    {237, 82, 6},    {180, 104, 75},
    {80, 91, 20},    {95, 225, 61},   {91, 37, 187},   {129, 183, 114},
    {246, 21, 181},  {26, 90, 201},   {218, 8, 81},    {97, 14, 208},
    {51, 172, 247},
};
constexpr size_t BGR_PALETTE_SIZE = sizeof(BGR_PALETTE) / sizeof(BGR_PALETTE[0]);
static_assert(BGR_PALETTE_SIZE > 80, "The segmentation palette must contain class ID 80");

const cv::Scalar BOX_COLORS[] = {
    cv::Scalar(255, 0, 0), cv::Scalar(255, 255, 0),
    cv::Scalar(0, 255, 0), cv::Scalar(0, 0, 255)};
constexpr size_t BOX_COLOR_COUNT = sizeof(BOX_COLORS) / sizeof(BOX_COLORS[0]);
}  // namespace

bool AISegMaskPointCloudROIExtractor::renderSegmentationImage(
    const ai_msgs::msg::PerceptionTargets &detect_info,
    const cv::Mat &color_bgr,
    cv::Mat &output_bgr)
{
    if (color_bgr.empty() || color_bgr.type() != CV_8UC3)
    {
        return false;
    }

    output_bgr = color_bgr.clone();
    for (size_t idx = 0; idx < detect_info.targets.size(); ++idx)
    {
        const auto &target = detect_info.targets[idx];
        const auto &color = BOX_COLORS[idx % BOX_COLOR_COUNT];
        for (const auto &roi : target.rois)
        {
            cv::rectangle(
                output_bgr,
                cv::Point(roi.rect.x_offset, roi.rect.y_offset),
                cv::Point(
                    roi.rect.x_offset + roi.rect.width,
                    roi.rect.y_offset + roi.rect.height),
                color, 3);
            const std::string &label = roi.type.empty() ? target.type : roi.type;
            if (!label.empty())
            {
                cv::putText(
                    output_bgr, label,
                    cv::Point(roi.rect.x_offset, roi.rect.y_offset - 10),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
            }
        }

        for (const auto &point_group : target.points)
        {
            for (const auto &point : point_group.point)
            {
                cv::circle(
                    output_bgr,
                    cv::Point(static_cast<int>(point.x), static_cast<int>(point.y)),
                    3, color, 3);
            }
        }

        for (const auto &capture : target.captures)
        {
            const int width = capture.img.width;
            const int height = capture.img.height;
            if (width <= 0 || height <= 0)
            {
                continue;
            }
            const size_t pixel_count = static_cast<size_t>(width) * height;
            if (capture.features.size() < pixel_count)
            {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 3000,
                    "Invalid segmentation capture: features=%zu, expected at least=%zu",
                    capture.features.size(), pixel_count);
                continue;
            }

            cv::Mat parsing(height, width, CV_8UC3);
            for (int y = 0; y < height; ++y)
            {
                cv::Vec3b *output_row = parsing.ptr<cv::Vec3b>(y);
                for (int x = 0; x < width; ++x)
                {
                    const float value = capture.features[static_cast<size_t>(y) * width + x];
                    size_t class_id = 0;
                    if (std::isfinite(value) && value >= 0.0F)
                    {
                        class_id = static_cast<size_t>(value);
                        if (class_id >= 80)
                        {
                            class_id = (class_id % 80) + 1;
                        }
                    }
                    output_row[x] = cv::Vec3b(
                        BGR_PALETTE[class_id][0],
                        BGR_PALETTE[class_id][1],
                        BGR_PALETTE[class_id][2]);
                }
            }
            cv::resize(parsing, parsing, output_bgr.size(), 0.0, 0.0, cv::INTER_LINEAR);
            cv::Mat blended;
            cv::addWeighted(output_bgr, 0.5, parsing, 0.5, 0.0, blended);
            output_bgr = std::move(blended);
        }
    }
    return true;
}

bool AISegMaskPointCloudROIExtractor::renderRoiImage(
    const cv::Mat &color_bgr,
    const cv::Mat &roi_mask,
    bool extract_roi,
    cv::Mat &output_bgr) const
{
    if (color_bgr.empty() || color_bgr.type() != CV_8UC3 ||
        roi_mask.size() != color_bgr.size() || roi_mask.type() != CV_8UC1)
    {
        return false;
    }

    // 热粉色 RGB(255,105,180)，在 OpenCV 中为 BGR(180,105,255)。
    const cv::Scalar removed_region_color(180, 105, 255);
    if (extract_roi)
    {
        output_bgr = cv::Mat(color_bgr.size(), color_bgr.type(), removed_region_color);
        color_bgr.copyTo(output_bgr, roi_mask);
    }
    else
    {
        output_bgr = color_bgr.clone();
        output_bgr.setTo(removed_region_color, roi_mask);
    }
    return true;
}

void AISegMaskPointCloudROIExtractor::publishRgbImage(
    const std_msgs::msg::Header &header,
    const cv::Mat &bgr,
    const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr &publisher)
{
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    auto message = cv_bridge::CvImage(
        header, sensor_msgs::image_encodings::RGB8, rgb).toImageMsg();
    publisher->publish(*message);
}

void AISegMaskPointCloudROIExtractor::publishRgbVisualizations(
    const ai_msgs::msg::PerceptionTargets &detect_info,
    const cv::Mat &color_bgr,
    const cv::Mat &removal_mask,
    const cv::Mat &extraction_mask,
    const std_msgs::msg::Header &header)
{
    const auto mask_is_valid = [&color_bgr](const cv::Mat &mask) {
        return !mask.empty() && mask.size() == color_bgr.size() && mask.type() == CV_8UC1;
    };
    const bool removal_requested = params_->enable_removal && roi_removal_rgb_pub_ &&
        roi_removal_rgb_pub_->get_subscription_count() > 0;
    const bool extraction_requested = params_->enable_extraction && roi_extraction_rgb_pub_ &&
        roi_extraction_rgb_pub_->get_subscription_count() > 0;
    if (color_bgr.empty() || color_bgr.type() != CV_8UC3 ||
        (removal_requested && !mask_is_valid(removal_mask)) ||
        (extraction_requested && !mask_is_valid(extraction_mask)))
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 3000,
            "Skip RGB rendering: color and enabled ROI masks must have matching sizes and types");
        return;
    }

    try
    {
        if (segmentation_rgb_pub_ && segmentation_rgb_pub_->get_subscription_count() > 0)
        {
            cv::Mat segmentation_bgr;
            if (renderSegmentationImage(detect_info, color_bgr, segmentation_bgr))
            {
                publishRgbImage(header, segmentation_bgr, segmentation_rgb_pub_);
            }
        }

        if (removal_requested)
        {
            cv::Mat removal_bgr;
            if (renderRoiImage(color_bgr, removal_mask, false, removal_bgr))
            {
                publishRgbImage(header, removal_bgr, roi_removal_rgb_pub_);
            }
        }

        if (extraction_requested)
        {
            cv::Mat extraction_bgr;
            if (renderRoiImage(color_bgr, extraction_mask, true, extraction_bgr))
            {
                publishRgbImage(header, extraction_bgr, roi_extraction_rgb_pub_);
            }
        }
    }
    catch (const cv::Exception &e)
    {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 3000, "RGB rendering failed: %s", e.what());
    }
    catch (const cv_bridge::Exception &e)
    {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 3000, "RGB cv_bridge failed: %s", e.what());
    }
}

}  // namespace seg_mask_roi_extractor
