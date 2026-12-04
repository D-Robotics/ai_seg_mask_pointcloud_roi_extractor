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
#include <cmath>
#include <deque>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace seg_mask_roi_extractor
{

class DepthVisualizer : public rclcpp::Node
{
public:
  DepthVisualizer() : rclcpp::Node("ai_mask_depth_visualizer")
  {
    color_topic_ = declare_parameter<std::string>("color_topic", "/image_left_raw");
    depth_topic_ = declare_parameter<std::string>("depth_topic", "/filtered_depth_img");
    visual_topic_ = declare_parameter<std::string>("visual_topic", "/ai_mask/depth_visual");
    max_depth_ = std::max(declare_parameter<double>("max_depth", 5.0), 0.01);

    visual_pub_ = create_publisher<sensor_msgs::msg::Image>(visual_topic_, 1);
    color_sub_ = create_subscription<sensor_msgs::msg::Image>(
      color_topic_, rclcpp::QoS(10),
      std::bind(&DepthVisualizer::colorCallback, this, std::placeholders::_1));
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
      depth_topic_, rclcpp::QoS(1),
      std::bind(&DepthVisualizer::depthCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "Depth visualizer: color=%s, depth=%s, output=%s, max_depth=%.2f m",
      color_topic_.c_str(), depth_topic_.c_str(), visual_topic_.c_str(), max_depth_);
  }

private:
  void colorCallback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(color_mutex_);
    constexpr size_t max_color_frames = 60;  // 30 FPS 下约 2 秒
    color_buffer_.push_back(msg);
    while (color_buffer_.size() > max_color_frames) {
      color_buffer_.pop_front();
    }
  }

  bool colorToBgr(const sensor_msgs::msg::Image &msg, cv::Mat &bgr)
  {
    try {
      if (msg.encoding == "nv12") {
        const size_t expected = static_cast<size_t>(msg.step) * msg.height * 3 / 2;
        if (msg.step < msg.width || msg.data.size() < expected) {
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 3000, "Invalid NV12 image layout");
          return false;
        }
        cv::Mat nv12(
          static_cast<int>(msg.height * 3 / 2), static_cast<int>(msg.width), CV_8UC1,
          const_cast<uint8_t *>(msg.data.data()), msg.step);
        cv::cvtColor(nv12, bgr, cv::COLOR_YUV2BGR_NV12);
        return true;
      }
      if (msg.encoding == sensor_msgs::image_encodings::BGR8 ||
          msg.encoding == sensor_msgs::image_encodings::RGB8) {
        bgr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
        return true;
      }
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Unsupported color encoding: %s (expected nv12, bgr8 or rgb8)", msg.encoding.c_str());
    } catch (const cv::Exception &e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 3000, "Color conversion failed: %s", e.what());
    } catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 3000, "cv_bridge failed: %s", e.what());
    }
    return false;
  }

  void drawGridAndDepthText(
    const cv::Mat &depth, cv::Mat &visual, const int single_height) const
  {
    constexpr int grid_num = 6;
    const int width = depth.cols;
    const int height = depth.rows;
    const int x_step = std::max(1, width / grid_num);
    const int y_step = std::max(1, height / grid_num);
    const double font_scale = std::max(0.35, std::min(width, height) / 700.0);

    for (int i = 1; i < grid_num; ++i) {
      const int x = i * x_step;
      const int y = i * y_step;
      cv::line(visual, {x, 0}, {x, visual.rows}, {255, 255, 255}, 1);
      cv::line(visual, {0, y}, {width, y}, {255, 255, 255}, 1);
      cv::line(
        visual, {0, single_height + y}, {width, single_height + y}, {255, 255, 255}, 1);
    }

    for (int i = 1; i < grid_num; ++i) {
      for (int j = 1; j < grid_num; ++j) {
        const int x = std::min(i * x_step, width - 1);
        const int y = std::min(j * y_step, height - 1);
        const double depth_m = depth.at<uint16_t>(y, x) * 0.001;
        std::ostringstream text;
        text << std::fixed << std::setprecision(2) << depth_m << "m";
        for (const int text_y : {y - 5, single_height + y - 5}) {
          const cv::Point origin(x + 5, text_y);
          cv::putText(
            visual, text.str(), origin, cv::FONT_HERSHEY_SIMPLEX, font_scale,
            cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
          cv::putText(
            visual, text.str(), origin, cv::FONT_HERSHEY_SIMPLEX, font_scale,
            cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
        }
      }
    }
  }

  void depthCallback(const sensor_msgs::msg::Image::SharedPtr depth_msg)
  {
    sensor_msgs::msg::Image::SharedPtr color_msg;
    double image_delta = std::numeric_limits<double>::infinity();
    {
      std::lock_guard<std::mutex> lock(color_mutex_);
      // 深度链路有数百毫秒延迟，从历史帧中选择时间戳最接近的左图。
      for (const auto &candidate : color_buffer_) {
        const double delta = std::abs(
          (rclcpp::Time(depth_msg->header.stamp) -
           rclcpp::Time(candidate->header.stamp)).seconds());
        if (delta < image_delta) {
          image_delta = delta;
          color_msg = candidate;
        }
      }
    }
    if (!color_msg) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000, "No left color image received yet");
      return;
    }

    if (image_delta > 0.1) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Color/depth frame gap too large: %.3f s", image_delta);
      return;
    }

    try {
      const auto depth_cv = cv_bridge::toCvShare(
        depth_msg, sensor_msgs::image_encodings::MONO16);
      const cv::Mat &depth = depth_cv->image;
      if (depth.empty() || depth.type() != CV_16UC1) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 3000, "Depth image must be mono16/16UC1");
        return;
      }

      cv::Mat color_bgr;
      if (!colorToBgr(*color_msg, color_bgr)) {
        return;
      }
      if (color_bgr.size() != depth.size()) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 3000,
          "Color/depth size mismatch: color=%dx%d, depth=%dx%d",
          color_bgr.cols, color_bgr.rows, depth.cols, depth.rows);
        return;
      }

      // 近距离为红色、远距离为蓝色；零深度最终强制为黑色。
      cv::Mat normalized(depth.size(), CV_8UC1);
      for (int y = 0; y < depth.rows; ++y) {
        const uint16_t *input = depth.ptr<uint16_t>(y);
        uint8_t *output = normalized.ptr<uint8_t>(y);
        for (int x = 0; x < depth.cols; ++x) {
          const uint16_t value = input[x];
          if (value == 0) {
            output[x] = 0;
            continue;
          }
          const double ratio = std::clamp(value * 0.001 / max_depth_, 0.0, 1.0);
          output[x] = static_cast<uint8_t>(std::lround((1.0 - ratio) * 255.0));
        }
      }

      cv::Mat depth_color;
      cv::applyColorMap(normalized, depth_color, cv::COLORMAP_JET);
      depth_color.setTo(cv::Scalar(0, 0, 0), normalized == 0);

      cv::Mat visual;
      cv::vconcat(color_bgr, depth_color, visual);
      drawGridAndDepthText(depth, visual, color_bgr.rows);

      auto output_msg = cv_bridge::CvImage(
        depth_msg->header, sensor_msgs::image_encodings::BGR8, visual).toImageMsg();
      visual_pub_->publish(*output_msg);
    } catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 3000, "Depth conversion failed: %s", e.what());
    } catch (const cv::Exception &e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 3000, "Depth rendering failed: %s", e.what());
    }
  }

  std::string color_topic_;
  std::string depth_topic_;
  std::string visual_topic_;
  double max_depth_{5.0};

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr visual_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  std::deque<sensor_msgs::msg::Image::SharedPtr> color_buffer_;
  std::mutex color_mutex_;
};

}  // namespace seg_mask_roi_extractor

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<seg_mask_roi_extractor::DepthVisualizer>());
  rclcpp::shutdown();
  return 0;
}
