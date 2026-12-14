#include "moonwake_perception/buoy_filter.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace moonwake_perception
{

BuoyFilter::BuoyFilter(double green_min_ratio, double white_min_ratio, double max_aspect_ratio)
: green_min_ratio_(green_min_ratio),
  white_min_ratio_(white_min_ratio),
  max_aspect_ratio_(max_aspect_ratio)
{
  if (!(green_min_ratio > 0 && green_min_ratio <= 1 && white_min_ratio > 0 &&
    white_min_ratio <= 1 && std::isfinite(max_aspect_ratio) && max_aspect_ratio > 0))
  {
    throw std::invalid_argument("Invalid buoy filter ratios");
  }
}

bool BuoyFilter::accepts(
  const cv::Mat & bgr, const Detection & detection, cv::Mat * debug_mask) const
{
  // 裁剪到图像边界，向外取整
  const auto box = detection.box & cv::Rect2d(0, 0, bgr.cols, bgr.rows);
  if (box.empty() || detection.class_id >= class_names.size()) {
    return false;
  }
  const bool too_wide = box.width > max_aspect_ratio_ * box.height;
  if (too_wide && !debug_mask) {
    return false;
  }
  const cv::Rect roi(
    cv::Point(cvFloor(box.x), cvFloor(box.y)),
    cv::Point(std::min(bgr.cols, cvCeil(box.x + box.width)),
    std::min(bgr.rows, cvCeil(box.y + box.height))));

  cv::Mat hsv;
  cv::cvtColor(bgr(roi), hsv, cv::COLOR_BGR2HSV);
  cv::Mat mask;
  const bool green = detection.class_id == 0;
  if (green) {

    cv::inRange(hsv, cv::Scalar(32, 45, 35), cv::Scalar(92, 255, 255), mask);

  }
  else {

    cv::inRange(hsv, cv::Scalar(0, 0, 155), cv::Scalar(179, 65, 255), mask);

  }

  if (std::min(roi.width, roi.height) >= 9) {
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::Mat());
  }

  if (debug_mask) {
    // 同类框重叠时取并集，保留被过滤目标的颜色分割结果
    cv::Mat region = (*debug_mask)(roi);
    cv::bitwise_or(region, mask, region);
  }
  if (too_wide) {
    return false;
  }

  // 统计最大连通区域
  cv::Mat labels, stats, centroids;
  const int count = cv::connectedComponentsWithStats(mask, labels, stats, centroids);
  int largest_area = 0;
  for (int label = 1; label < count; ++label) {
    largest_area = std::max(largest_area, stats.at<int>(label, cv::CC_STAT_AREA));
  }
  const double min_ratio = green ? green_min_ratio_ : white_min_ratio_;
  return largest_area >= min_ratio * mask.total();
}

}  // namespace moonwake_perception
