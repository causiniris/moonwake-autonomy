#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

namespace
{

class VideoPublisher : public rclcpp::Node
{
public:
  VideoPublisher()
  : Node("video_publisher"),
    video_path_(declare_parameter<std::string>("video_path", "")),
    frame_id_(declare_parameter<std::string>("frame_id", "video_color_optical_frame")),
    loop_(declare_parameter("loop", false))
  {
    const auto requested_fps = declare_parameter("fps", 0.0);
    if (!std::isfinite(requested_fps) || requested_fps < 0.0) {
      throw std::invalid_argument("fps must be zero or a positive, finite frame rate");
    }
    if (!std::filesystem::is_regular_file(video_path_) || !capture_.open(video_path_)) {
      throw std::runtime_error("Cannot open video file: " + video_path_);
    }

    const double fps = requested_fps > 0.0 ? requested_fps : capture_.get(cv::CAP_PROP_FPS);
    if (!std::isfinite(fps) || fps <= 0.0) {
      throw std::runtime_error("Video has no usable frame rate. Set the fps parameter explicitly.");
    }
    const auto period = std::chrono::duration<double>(1.0 / fps);
    if (period < std::chrono::nanoseconds(1)) {
      throw std::invalid_argument("fps exceeds the timer resolution");
    }

    publisher_ = create_publisher<sensor_msgs::msg::Image>("image_raw", rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(period, [this]() {publish_frame();});
    RCLCPP_INFO(
      get_logger(), "Publishing %s at %.3f fps (loop=%s)",
      video_path_.c_str(), fps, loop_ ? "true" : "false");
  }

private:
  void publish_frame()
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
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = frame_id_;
    const auto image = cv_bridge::CvImage(header, sensor_msgs::image_encodings::RGB8, rgb_);
    publisher_->publish(*image.toImageMsg());
    ++frames_published_;
  }

  const std::string video_path_;
  const std::string frame_id_;
  const bool loop_;
  std::size_t frames_published_ = 0;
  cv::VideoCapture capture_;
  cv::Mat bgr_;
  cv::Mat rgb_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<VideoPublisher>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("video_publisher"), "%s", error.what());
    code = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return code;
}
