#pragma once

#include <onnxruntime_cxx_api.h>
#include <opencv2/core/mat.hpp>

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace moonwake_perception
{

// 数组索引对应模型的类别 ID，0 是绿浮漂，1 是白浮漂
inline constexpr std::array<const char *, 2> class_names{"green_buoy", "white_buoy"};

struct Detection
{
  cv::Rect2d box;  // 原图像素坐标，包含左上角 (x, y) 和宽高
  float confidence;
  std::size_t class_id;
};

class BuoyDetector
{
public:
  explicit BuoyDetector(const std::string & model_path);

  /* bgr 是 OpenCV 读取的一帧 8 位三通道 BGR 图像
  confidence_threshold 是候选框最高类别分数的下限
  iou_threshold 用于去掉同类重复框。候选框按分数从高到低处理
  与已保留的同类框的 IoU 超过该阈值时，丢弃当前候选框
  IoU 是交集面积除以并集面积，阈值越低，去重越严格*/

  std::vector<Detection> detect(
    const cv::Mat & bgr, double confidence_threshold, double iou_threshold);

private:
  Ort::Env env_;
  Ort::Session session_;
  Ort::MemoryInfo memory_;
};

}  // namespace moonwake_perception
