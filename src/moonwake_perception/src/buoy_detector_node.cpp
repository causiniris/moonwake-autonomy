#include "moonwake_perception/buoy_detector_node.hpp"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>

namespace moonwake_perception
{

namespace
{

double declareThreshold(rclcpp::Node & node, const std::string & name, double default_value)
{
  const double value = node.declare_parameter(name, default_value);
  if (!(value > 0.0 && value <= 1.0)) {
    throw std::invalid_argument(name + " must be in (0, 1]");
  }
  return value;
}

void drawLabel(cv::Mat & image, const std::string & text, cv::Point origin, const cv::Scalar & color)
{
  int baseline = 0;
  const auto size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 0.55, 1, &baseline);
  origin.x = std::clamp(origin.x, 0, std::max(0, image.cols - size.width - 6));
  origin.y = std::clamp(origin.y, 0, std::max(0, image.rows - size.height - baseline - 6));
  cv::rectangle(
    image, cv::Rect(origin.x, origin.y, size.width + 6, size.height + baseline + 6),
    cv::Scalar(20, 20, 20), cv::FILLED);
  cv::putText(image, text, origin + cv::Point(3, size.height + 3), cv::FONT_HERSHEY_SIMPLEX,
    0.55, color, 1, cv::LINE_AA);
}

void drawDetection(cv::Mat & image, const Detection & detection, bool accepted)
{
  const cv::Rect box = detection.box;
  cv::Scalar color = detection.class_id == 0 ? cv::Scalar(0, 255, 0) : cv::Scalar(255, 255, 255);
  if (!accepted) {
    color = cv::Scalar(0, 0, 255);
  }
  cv::rectangle(image, box, color, 2);
  const auto label = cv::format("%s %.2f%s", class_names[detection.class_id],
    detection.confidence, accepted ? "" : " rejected");
  drawLabel(image, label, cv::Point(box.x, box.y >= 26 ? box.y - 26 : box.y + 2), color);
}

}  // namespace

BuoyDetectorNode::BuoyDetectorNode()
: Node("buoy_detector"),
  confidence_threshold_(declareThreshold(*this, "confidence_threshold", 0.25)),
  iou_threshold_(declareThreshold(*this, "iou_threshold", 0.45)),
  enable_filter_(declare_parameter("enable_filter", true)),
  show_rejected_(declare_parameter("show_rejected", true)),
  show_fps_overlay_(declare_parameter("show_fps_overlay", true)),
  filter_(
    declare_parameter("green_min_ratio", 0.15),
    declare_parameter("white_min_ratio", 0.35),
    declare_parameter("max_aspect_ratio", 2.5)),
  detector_(declare_parameter<std::string>("model_path", "")) //node启动时加载一次模型
{
  publisher_ = create_publisher<DetectionArray>("detections", 10);
  const auto debug_qos = rclcpp::SensorDataQoS().keep_last(1);
  if (declare_parameter("publish_debug", true)) {
    debug_publisher_ = create_publisher<Image>("debug/image", debug_qos);
  }
  if (declare_parameter("publish_mask", true)) {
    mask_publishers_[0] = create_publisher<Image>("debug/green_mask", debug_qos);
    mask_publishers_[1] = create_publisher<Image>("debug/white_mask", debug_qos);
  }
  // 推理速度低于相机帧率时，只保留最新一帧等待处理
  subscription_ = create_subscription<Image>(
    "image_raw", rclcpp::SensorDataQoS().keep_last(1),
    [this](Image::ConstSharedPtr image) {imageCallback(image);});
  RCLCPP_INFO(get_logger(), "Detecting buoys on %s", subscription_->get_topic_name());
}

void BuoyDetectorNode::drawFps(cv::Mat & image)
{
  // 用相邻处理帧的实际时间间隔估算帧率，平滑短时波动
  const auto now = std::chrono::steady_clock::now();
  if (last_frame_ != std::chrono::steady_clock::time_point{}) {
    const double elapsed = std::chrono::duration<double>(now - last_frame_).count();
    frame_interval_ = frame_interval_ > 0 ? 0.8 * frame_interval_ + 0.2 * elapsed : elapsed;
  }
  last_frame_ = now;
  const auto label = frame_interval_ > 0 ? cv::format("FPS %.1f", 1.0 / frame_interval_) : "FPS --";
  drawLabel(image, label, cv::Point(6, 6), cv::Scalar(0, 220, 255));
}

void BuoyDetectorNode::imageCallback(const Image::ConstSharedPtr & image)
{
  try {
    const auto frame = cv_bridge::toCvShare(image, sensor_msgs::image_encodings::BGR8);
    const auto detections = detector_.detect(frame->image, confidence_threshold_, iou_threshold_);
    // 绘制操作只修改副本
    cv::Mat annotated;
    if (debug_publisher_ && debug_publisher_->get_subscription_count() > 0) {
      annotated = frame->image.clone();
    } else {
      // 重新打开查看器时，从首帧重新统计帧率
      last_frame_ = {};
      frame_interval_ = 0.0;
    }
    std::array<cv::Mat, class_names.size()> masks;
    for (std::size_t id = 0; id < masks.size(); ++id) {
      if (mask_publishers_[id] && mask_publishers_[id]->get_subscription_count() > 0) {
        masks[id] = cv::Mat::zeros(frame->image.size(), CV_8UC1);
      }
    }
    DetectionArray result;
    result.header = image->header; //保留原图采集时间
    result.detections.reserve(detections.size());
    for (const auto & detection : detec
      tions) {
      auto & mask = masks.at(detection.class_id);
      bool accepted = true;
      if (enable_filter_ || !mask.empty()) {
        const bool passed = filter_.accepts(frame->image, detection, mask.empty() ? nullptr : &mask);
        accepted = !enable_filter_ || passed;
      }
      if (!annotated.empty() && (accepted || show_rejected_)) {
        drawDetection(annotated, detection, accepted);
      }
      if (!accepted) {
        continue;
      }
      auto & item = result.detections.emplace_back();
      item.class_id = detection.class_id;
      item.confidence = detection.confidence;
      item.x = detection.box.x;
      item.y = detection.box.y;
      item.width = detection.box.width;
      item.height = detection.box.height;
    }
    publisher_->publish(result); //未检测到浮漂时发布空数组
    if (!annotated.empty()) {
      if (show_fps_overlay_) {
        drawFps(annotated);
      }
      debug_publisher_->publish(*cv_bridge::CvImage(image->header, "bgr8", annotated).toImageMsg());
    }
    for (std::size_t id = 0; id < masks.size(); ++id) {
      if (!masks[id].empty()) {
        const cv_bridge::CvImage mask_image(image->header, "mono8", masks[id]);
        mask_publishers_[id]->publish(*mask_image.toImageMsg());
      }
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Frame failed: %s", error.what());
  }
}

}  // namespace moonwake_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<moonwake_perception::BuoyDetectorNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("buoy_detector"), "%s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
