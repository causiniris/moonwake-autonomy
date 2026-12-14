#pragma once

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <chrono>
#include <cstddef>
#include <memory>

namespace moonwake_camera
{

class RgbdPreflight : public rclcpp::Node
{
public:
  RgbdPreflight();

private:
  using Image = sensor_msgs::msg::Image;
  using CameraInfo = sensor_msgs::msg::CameraInfo;
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<Image, Image, CameraInfo>;

  void checkImages(
    const Image::ConstSharedPtr & rgb, const Image::ConstSharedPtr & depth,
    const CameraInfo::ConstSharedPtr & info);

  double expected_distance_;
  double distance_tolerance_;
  std::size_t count_ = 0;
  std::size_t last_count_ = 0;
  double sum_abs_ms_ = 0.0;
  double max_abs_ms_ = 0.0;
  std::chrono::steady_clock::time_point next_report_ = std::chrono::steady_clock::time_point::min();
  message_filters::Subscriber<Image> rgb_;
  message_filters::Subscriber<Image> depth_;
  message_filters::Subscriber<CameraInfo> info_;
  std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace moonwake_camera
