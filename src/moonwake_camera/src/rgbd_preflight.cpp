#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

namespace
{

using Image = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;
using SyncPolicy = message_filters::sync_policies::ApproximateTime<Image, Image, CameraInfo>;
namespace encodings = sensor_msgs::image_encodings;

struct CenterDepth
{
  double meters = std::numeric_limits<double>::quiet_NaN();
  std::size_t valid = 0;
  std::size_t total = 0;
};

CenterDepth sample_center(const Image::ConstSharedPtr & depth, bool millimeters)
{
  // cv_bridge also handles row padding and a source byte order different from the host.
  const auto view = cv_bridge::toCvShare(depth);
  const auto & image = view->image;
  std::vector<double> values;
  CenterDepth result;
  for (int row = std::max(0, image.rows / 2 - 5); row < std::min(image.rows, image.rows / 2 + 6);
    ++row)
  {
    for (int col = std::max(0, image.cols / 2 - 5); col < std::min(image.cols, image.cols / 2 + 6);
      ++col)
    {
      const double meters = millimeters ?
        image.at<std::uint16_t>(row, col) * 0.001 : image.at<float>(row, col);
      ++result.total;
      if (std::isfinite(meters) && meters > 0.0) {
        values.push_back(meters);
      }
    }
  }
  result.valid = values.size();
  if (!values.empty()) {
    const auto middle = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), middle, values.end());
    result.meters = *middle;
    if (values.size() % 2 == 0) {
      result.meters = (result.meters + *std::max_element(values.begin(), middle)) / 2;
    }
  }
  return result;
}

class RgbdPreflight : public rclcpp::Node
{
public:
  RgbdPreflight()
  : Node("rgbd_preflight"),
    expected_distance_(declare_parameter("expected_distance_m", 0.0)),
    distance_tolerance_(declare_parameter("distance_tolerance_m", 0.05))
  {
    const auto sync_window = declare_parameter("max_sync_ms", 20.0);
    if (!std::isfinite(sync_window) || sync_window <= 0.0 ||
      !std::isfinite(expected_distance_) || expected_distance_ < 0.0 ||
      !std::isfinite(distance_tolerance_) || distance_tolerance_ <= 0.0)
    {
      throw std::invalid_argument("Invalid max_sync_ms, expected_distance_m or distance_tolerance_m");
    }

    const auto qos = rclcpp::SensorDataQoS().keep_last(10).get_rmw_qos_profile();
    rgb_.subscribe(this, "image_raw", qos);
    depth_.subscribe(this, "aligned_depth/image_raw", qos);
    info_.subscribe(this, "camera_info", qos);
    SyncPolicy policy(20);
    policy.setMaxIntervalDuration(rclcpp::Duration::from_seconds(sync_window / 1000.0));
    sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(policy);
    sync_->connectInput(rgb_, depth_, info_);
    sync_->registerCallback(&RgbdPreflight::check_images, this);
    RCLCPP_INFO(
      get_logger(), "Waiting for RGB, aligned depth and CameraInfo (stamp window %.2f ms, "
      "BEST_EFFORT/VOLATILE/KEEP_LAST 10)", sync_window);
    timer_ = create_wall_timer(std::chrono::seconds(5), [this]() {
        if (count_ == last_count_) {
          RCLCPP_WARN(
            get_logger(), "No synchronized RGB-D and CameraInfo received in the last 5 seconds");
        }
        last_count_ = count_;
      });
  }

private:
  void check_images(
    const Image::ConstSharedPtr & rgb, const Image::ConstSharedPtr & depth,
    const CameraInfo::ConstSharedPtr & info)
  {
    const auto & rgb_stamp = rgb->header.stamp;
    const auto & depth_stamp = depth->header.stamp;
    const auto & info_stamp = info->header.stamp;
    const double rgb_depth_ms = (rclcpp::Time(depth_stamp) - rclcpp::Time(rgb_stamp)).seconds() * 1e3;
    const double rgb_info_ms = (rclcpp::Time(info_stamp) - rclcpp::Time(rgb_stamp)).seconds() * 1e3;
    ++count_;
    sum_abs_ms_ += std::abs(rgb_depth_ms);
    max_abs_ms_ = std::max(max_abs_ms_, std::abs(rgb_depth_ms));

    const auto now = std::chrono::steady_clock::now();
    if (next_report_ > now) {
      return;
    }
    next_report_ = now + std::chrono::seconds(5);

    const auto & frame = rgb->header.frame_id;
    const bool consistent =
      !frame.empty() && frame == depth->header.frame_id && frame == info->header.frame_id &&
      rgb->width > 0 && rgb->height > 0 &&
      rgb->width == depth->width && rgb->height == depth->height &&
      rgb->width == info->width && rgb->height == info->height &&
      std::isfinite(info->k[0]) && std::isfinite(info->k[4]) &&
      info->k[0] > 0.0 && info->k[4] > 0.0;
    RCLCPP_INFO(
      get_logger(), "Matched=%zu RGB=%d.%09u depth=%d.%09u info=%d.%09u "
      "depth-RGB=%+.3f ms info-RGB=%+.3f ms mean_abs=%.3f ms max_abs=%.3f ms",
      count_, rgb_stamp.sec, rgb_stamp.nanosec, depth_stamp.sec, depth_stamp.nanosec,
      info_stamp.sec, info_stamp.nanosec, rgb_depth_ms, rgb_info_ms,
      sum_abs_ms_ / count_, max_abs_ms_);
    RCLCPP_INFO(
      get_logger(), "RGB %ux%u %s [%s], aligned depth %ux%u %s [%s], "
      "CameraInfo %ux%u [%s] model=%s D size=%zu K(fx,fy,cx,cy)=(%.3f,%.3f,%.3f,%.3f)",
      rgb->width, rgb->height, rgb->encoding.c_str(), frame.c_str(),
      depth->width, depth->height, depth->encoding.c_str(), depth->header.frame_id.c_str(),
      info->width, info->height, info->header.frame_id.c_str(), info->distortion_model.c_str(),
      info->d.size(), info->k[0], info->k[4], info->k[2], info->k[5]);
    if (!consistent) {
      RCLCPP_WARN(get_logger(), "Inspect mismatched frame IDs, dimensions or CameraInfo intrinsics");
    }
    if (rgb->encoding != encodings::RGB8 && rgb->encoding != encodings::BGR8) {
      RCLCPP_WARN(get_logger(), "Expected RGB encoding rgb8 or bgr8");
    }

    const bool millimeters = depth->encoding == encodings::TYPE_16UC1;
    if (!millimeters && depth->encoding != encodings::TYPE_32FC1) {
      RCLCPP_WARN(get_logger(), "Unsupported aligned depth encoding: %s", depth->encoding.c_str());
      return;
    }
    try {
      const auto center = sample_center(depth, millimeters);
      RCLCPP_INFO(
        get_logger(), "Depth unit=%s; central ROI median=%.3f m (%zu/%zu valid pixels)",
        millimeters ? "mm" : "m", center.meters, center.valid, center.total);
      if (expected_distance_ > 0.0) {
        const double error = std::abs(center.meters - expected_distance_);
        const bool within_tolerance = std::isfinite(error) && error <= distance_tolerance_;
        if (within_tolerance) {
          RCLCPP_INFO(
            get_logger(), "Known-distance check passed: target=%.3f m, error=%.3f m",
            expected_distance_, error);
        } else {
          RCLCPP_WARN(
            get_logger(), "Known-distance check failed: target=%.3f m, error=%.3f m, tolerance=%.3f m",
            expected_distance_, error, distance_tolerance_);
        }
      }
    } catch (const cv_bridge::Exception & error) {
      RCLCPP_WARN(get_logger(), "Invalid depth image: %s", error.what());
    } catch (const cv::Exception & error) {
      RCLCPP_WARN(get_logger(), "Invalid depth image: %s", error.what());
    }
  }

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

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<RgbdPreflight>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("rgbd_preflight"), "%s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
