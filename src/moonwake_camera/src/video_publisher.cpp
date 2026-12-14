#include "moonwake_camera/video_publisher.hpp"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/header.hpp>

#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <memory>
#include <stdexcept>

namespace moonwake_camera
{

VideoPublisher::VideoPublisher()
: Node("video_publisher"),
  video_path_(declare_parameter<std::string>("video_path", "")),
  frame_id_(declare_parameter<std::string>("frame_id", "video_color_optical_frame")),
  loop_(declare_parameter("loop", false)),
  wait_for_subscriber_(declare_parameter("wait_for_subscriber", false))
{
  const auto requested_fps = declare_parameter("fps", 0.0);
  if (!std::isfinite(requested_fps) || requested_fps < 0.0) {
    throw std::invalid_argument("fps must be zero or a positive, finite frame rate");
  }
  const auto image_path = declare_parameter<std::string>("image_path", "");
  if (image_path.empty() == video_path_.empty()) {
    throw std::invalid_argument("Set exactly one of image_path and video_path");
  }

  double fps = requested_fps;
  if (!image_path.empty()) {
    // 静态图片解码一次，定时重复发布
    bgr_ = cv::imread(image_path, cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION);
    if (bgr_.empty()) {
      throw std::runtime_error("Cannot read image: " + image_path);
    }
    cv::cvtColor(bgr_, rgb_, cv::COLOR_BGR2RGB);
    if (fps == 0.0) {
      fps = 1.0;
    }
  } else {
    if (!std::filesystem::is_regular_file(video_path_) || !capture_.open(video_path_)) {
      throw std::runtime_error("Cannot open video file: " + video_path_);
    }
    if (fps == 0.0) {
      fps = capture_.get(cv::CAP_PROP_FPS);
    }
  }
  if (!std::isfinite(fps) || fps <= 0.0) {
    throw std::runtime_error("Video has no usable frame rate. Set the fps parameter explicitly.");
  }
  const auto period = std::chrono::duration<double>(1.0 / fps);
  if (period < std::chrono::nanoseconds(1)) {
    throw std::invalid_argument("fps exceeds the timer resolution");
  }

  publisher_ = create_publisher<sensor_msgs::msg::Image>("image_raw", rclcpp::SensorDataQoS());
  timer_ = create_wall_timer(period, [this]() {publishFrame();});
  RCLCPP_INFO(
    get_logger(), "Publishing %s at %.3f fps",
    image_path.empty() ? video_path_.c_str() : image_path.c_str(), fps);
}

void VideoPublisher::readVideoFrame()
{
  if (!capture_.read(bgr_)) {
    if (frames_published_ == 0) {
      throw std::runtime_error("Could not decode the first frame of: " + video_path_);
    }
    if (!loop_) {
      timer_->cancel();
      RCLCPP_INFO(get_logger(), "End of video after %zu frames", frames_published_);
      rclcpp::shutdown();
      return;
    }
    if (!capture_.open(video_path_) || !capture_.read(bgr_)) {
      throw std::runtime_error("Could not restart video: " + video_path_);
    }
  }

  cv::cvtColor(bgr_, rgb_, cv::COLOR_BGR2RGB);
}

void VideoPublisher::publishFrame()
{
  // 检测器加载模型期间，等待订阅连接
  if (wait_for_subscriber_ && frames_published_ == 0 && publisher_->get_subscription_count() == 0) {
    return;
  }
  if (!video_path_.empty()) {
    readVideoFrame();
    if (!rclcpp::ok()) {
      return;
    }
  }
  std_msgs::msg::Header header;
  header.stamp = now();
  header.frame_id = frame_id_;
  const auto image = cv_bridge::CvImage(header, sensor_msgs::image_encodings::RGB8, rgb_);
  publisher_->publish(*image.toImageMsg());
  ++frames_published_;
}

}  // namespace moonwake_camera

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<moonwake_camera::VideoPublisher>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("video_publisher"), "%s", error.what());
    code = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return code;
}
