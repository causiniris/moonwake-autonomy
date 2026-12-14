#pragma once

#include <opencv2/core/mat.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <cstddef>
#include <string>

namespace moonwake_camera
{

class VideoPublisher : public rclcpp::Node
{
public:
  VideoPublisher();

private:
  void readVideoFrame();
  void publishFrame();

  const std::string video_path_;
  const std::string frame_id_;
  const bool loop_;
  const bool wait_for_subscriber_;
  std::size_t frames_published_ = 0;
  cv::VideoCapture capture_;
  cv::Mat bgr_;
  cv::Mat rgb_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace moonwake_camera
