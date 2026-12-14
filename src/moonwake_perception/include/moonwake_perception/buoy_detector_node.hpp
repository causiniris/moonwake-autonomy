#pragma once

#include "moonwake_perception/buoy_detector.hpp"
#include "moonwake_perception/buoy_filter.hpp"

#include <moonwake_interfaces/msg/buoy_detection_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <array>
#include <chrono>

namespace moonwake_perception
{

class BuoyDetectorNode : public rclcpp::Node
{
public:
  BuoyDetectorNode();

private:
  using Image = sensor_msgs::msg::Image;
  using DetectionArray = moonwake_interfaces::msg::BuoyDetectionArray;

  void imageCallback(const Image::ConstSharedPtr & image);
  void drawFps(cv::Mat & image);

  const double confidence_threshold_;
  const double iou_threshold_;
  const bool enable_filter_;
  const bool show_rejected_;
  const bool show_fps_overlay_;
  BuoyFilter filter_;
  BuoyDetector detector_;
  rclcpp::Publisher<DetectionArray>::SharedPtr publisher_;
  rclcpp::Publisher<Image>::SharedPtr debug_publisher_;
  std::array<rclcpp::Publisher<Image>::SharedPtr, class_names.size()> mask_publishers_;
  std::chrono::steady_clock::time_point last_frame_;
  double frame_interval_ = 0.0;
  rclcpp::Subscription<Image>::SharedPtr subscription_;
};

}  // namespace moonwake_perception
