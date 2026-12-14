#include "moonwake_perception/buoy_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace moonwake_perception
{

namespace
{

// 固定输入边长和每张图的候选框数量
constexpr int input_size = 960;
constexpr int candidate_count = 18900;
// 输入按 NCHW 排列
constexpr std::array<std::int64_t, 4> input_shape{1, 3, input_size, input_size};
// 输出为 [批大小, 属性数, 候选框数]，六个属性依次为中心 x/y、宽/高、绿/白类别分数
constexpr std::array<std::int64_t, 3> output_shape{1, 6, candidate_count};
constexpr const char * input_name = "images";
constexpr const char * output_name = "output0";

struct Letterbox //把输入的640*480转换成960*960的图像，并且记录缩放比例和补边偏移
{
  std::vector<float> pixels;
  int left;
  int top;
  double scale_x;
  double scale_y;
};

template<std::size_t rank, typename TensorInfo> //检查输入输出张量的类型和形状 函数模板
void requireTensor(
  const TensorInfo & info, const std::array<std::int64_t, rank> & expected_shape,
  const std::string & name) //通用张量规格校验工具函数
{
  const auto shape = info.GetShape();
  if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
    !std::equal(shape.begin(), shape.end(), expected_shape.begin(), expected_shape.end()))
  {
    throw std::runtime_error("Unexpected dtype or shape for tensor " + name);
  }
}

void validateModel(const Ort::Session & session)
{
  if (session.GetInputCount() != 1 || session.GetOutputCount() != 1) {
    throw std::runtime_error("Expected one ONNX input and one output");
  }
  Ort::AllocatorWithDefaultOptions allocator;
  const auto actual_input_name = session.GetInputNameAllocated(0, allocator);
  const auto actual_output_name = session.GetOutputNameAllocated(0, allocator);
  if (std::string(actual_input_name.get()) != input_name ||
    std::string(actual_output_name.get()) != output_name)
  {
    throw std::runtime_error("Expected ONNX tensor names images and output0");
  }
  const auto input = session.GetInputTypeInfo(0);
  const auto output = session.GetOutputTypeInfo(0);
  if (input.GetONNXType() != ONNX_TYPE_TENSOR || output.GetONNXType() != ONNX_TYPE_TENSOR) {
    throw std::runtime_error("Expected tensor input and output");
  }
  requireTensor(input.GetTensorTypeAndShapeInfo(), input_shape, input_name);
  requireTensor(output.GetTensorTypeAndShapeInfo(), output_shape, output_name);
}

Letterbox preprocess(const cv::Mat & bgr)
{
  const double scale = static_cast<double>(input_size) / std::max(bgr.cols, bgr.rows);
  const int width = std::max(1, static_cast<int>(std::round(bgr.cols * scale)));
  const int height = std::max(1, static_cast<int>(std::round(bgr.rows * scale)));
  const int left = (input_size - width) / 2;
  const int top = (input_size - height) / 2;

  cv::Mat resized;
  cv::resize(bgr, resized, cv::Size(width, height), 0, 0, cv::INTER_LINEAR);
  cv::Mat letterboxed;

  cv::copyMakeBorder(
    resized, letterboxed, top, input_size - height - top, left, input_size - width - left,
    cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114)); // 保持长宽比缩放后，用灰色补齐到 960×960

  cv::Mat rgb;
  cv::cvtColor(letterboxed, rgb, cv::COLOR_BGR2RGB);
  cv::Mat normalized;
  rgb.convertTo(normalized, CV_32F, 1.0 / 255.0);
  constexpr std::size_t plane_size = input_size * input_size;
  Letterbox result{
    std::vector<float>(3 * plane_size), left, top,
    static_cast<double>(width) / bgr.cols, static_cast<double>(height) / bgr.rows};
  std::vector<cv::Mat> planes;
  for (std::size_t channel = 0; channel < 3; ++channel) {
    planes.emplace_back(input_size, input_size, CV_32F, result.pixels.data() + channel * plane_size);
  }
  cv::split(normalized, planes);
  return result;
}

double intersectionOverUnion(const cv::Rect2d & a, const cv::Rect2d & b)
{
  const double intersection = (a & b).area();
  return intersection / (a.area() + b.area() - intersection);
}

std::vector<Detection> decode(
  const float * output, const Letterbox & letterbox, const cv::Size & original,
  double confidence_threshold, double iou_threshold) //后处理
{
  std::vector<Detection> candidates;
  for (int i = 0; i < candidate_count; ++i) {
    const float green = output[4 * candidate_count + i];
    const float white = output[5 * candidate_count + i];
    const std::size_t class_id = white > green ? 1 : 0;
    const float confidence = class_id == 0 ? green : white;
    if (!std::isfinite(green) || !std::isfinite(white) || confidence < confidence_threshold) {
      continue;
    }

    const double cx = output[i];
    const double cy = output[candidate_count + i];
    const double width = output[2 * candidate_count + i];
    const double height = output[3 * candidate_count + i];
    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(width) ||
      !std::isfinite(height) || width <= 0.0 || height <= 0.0)
    {
      continue;
    }
    candidates.push_back({{cx - width / 2, cy - height / 2, width, height}, confidence, class_id});
  }
  std::stable_sort(
    candidates.begin(), candidates.end(),
    [](const Detection & a, const Detection & b) {return a.confidence > b.confidence;});

  // NMS
  std::array<std::vector<cv::Rect2d>, class_names.size()> kept_by_class;
  std::vector<Detection> detections;
  const cv::Rect2d image_bounds(0, 0, original.width, original.height);
  for (const auto & candidate : candidates) {
    const auto & box = candidate.box;
    const cv::Rect2d original_box(
      (box.x - letterbox.left) / letterbox.scale_x, (box.y - letterbox.top) / letterbox.scale_y,
      box.width / letterbox.scale_x, box.height / letterbox.scale_y);
    const auto clipped = original_box & image_bounds;
    if (clipped.empty()) {
      continue;
    }
    auto & kept = kept_by_class[candidate.class_id];
    if (std::any_of(kept.begin(), kept.end(), [&](const cv::Rect2d & other) {
      return intersectionOverUnion(box, other) > iou_threshold;
    })) {
      continue;
    }
    kept.push_back(box);
    detections.push_back({clipped, candidate.confidence, candidate.class_id});
  }
  return detections;
}

Ort::SessionOptions createSessionOptions() //配置 ONNX Runtime 推理参数
{
  Ort::SessionOptions session_options;
  session_options.SetIntraOpNumThreads(2); //单个算子内部并行计算的 CPU 线程数
  return session_options;
}

}  // namespace

BuoyDetector::BuoyDetector(const std::string & model_path)
: env_(ORT_LOGGING_LEVEL_WARNING, "buoy_detector"), //初始化
  session_(env_, model_path.c_str(), createSessionOptions()), //加载模型并创建推理会话
  memory_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)) //输入张量所在的 CPU 内存
{
  validateModel(session_); //检查模型的输入输出名称、类型和形状
}

std::vector<Detection> BuoyDetector::detect(
  const cv::Mat & bgr, double confidence_threshold, double iou_threshold)
{
  if (bgr.empty() || bgr.type() != CV_8UC3) {
    throw std::invalid_argument("Expected a nonempty 8-bit BGR image");
  }
  auto letterbox = preprocess(bgr);
  auto input = Ort::Value::CreateTensor<float>(
    memory_, letterbox.pixels.data(), letterbox.pixels.size(),
    input_shape.data(), input_shape.size());
  const auto outputs = session_.Run(
    Ort::RunOptions{nullptr}, &input_name, &input, 1, &output_name, 1);
  if (outputs.size() != 1 || !outputs.front().IsTensor()) {
    throw std::runtime_error("Inference did not return the output0 tensor");
  }
  requireTensor(outputs.front().GetTensorTypeAndShapeInfo(), output_shape, output_name);
  return decode(
    outputs.front().GetTensorData<float>(), letterbox, bgr.size(), confidence_threshold, iou_threshold);
}

}  // namespace moonwake_perception
