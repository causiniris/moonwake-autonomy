#pragma once

#include "moonwake_perception/buoy_detector.hpp"

namespace moonwake_perception
{

class BuoyFilter
{
public:
  BuoyFilter(double green_min_ratio, double white_min_ratio, double max_aspect_ratio);

  // 调试时传入与原图同尺寸的单通道掩膜，累积当前类别各检测框的分割结果
  bool accepts(
    const cv::Mat & bgr, const Detection & detection, cv::Mat * debug_mask = nullptr) const;

private:
  const double green_min_ratio_;
  const double white_min_ratio_;
  const double max_aspect_ratio_;
};

}  // 命名空间 moonwake_perception
