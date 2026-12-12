#include <onnxruntime_cxx_api.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

constexpr int input_size = 960;
constexpr int candidate_count = 18900;
constexpr std::array<std::int64_t, 4> input_shape{1, 3, input_size, input_size};
constexpr std::array<std::int64_t, 3> output_shape{1, 6, candidate_count};
constexpr std::array<const char *, 2> class_names{"green_buoy", "white_buoy"};
constexpr const char * input_name = "images";
constexpr const char * output_name = "output0";

struct Options
{
  std::string model;
  std::vector<std::string> images;
  double confidence = 0.25;
  double iou = 0.45;
};

struct Letterbox
{
  std::vector<float> pixels;
  int left;
  int top;
  double scale_x;
  double scale_y;
};

struct Detection
{
  cv::Rect2d box;
  float confidence;
  std::size_t class_id;
};

void print_usage(std::ostream & out)
{
  out << "Usage: buoy_onnx_offline --model best.onnx --image file.jpg [--image file2.jpg] "
      "[--confidence 0.25] [--iou 0.45]\n";
}

double parse_threshold(const std::string & value, const std::string & flag)
{
  std::size_t consumed = 0;
  const double threshold = std::stod(value, &consumed);
  if (consumed != value.size() || !std::isfinite(threshold) || threshold <= 0.0 ||
    threshold > 1.0)
  {
    throw std::invalid_argument(flag + " must be in (0, 1]");
  }
  return threshold;
}

Options parse_options(int argc, char ** argv)
{
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string flag = argv[i];
    if (flag != "--model" && flag != "--image" && flag != "--confidence" && flag != "--iou") {
      throw std::invalid_argument("Unknown option: " + flag);
    }
    if (++i == argc || std::string(argv[i]).empty() || std::string(argv[i]).rfind("--", 0) == 0) {
      throw std::invalid_argument("Missing value for " + flag);
    }
    const std::string value = argv[i];
    if (flag == "--model") {
      options.model = value;
    } else if (flag == "--image") {
      options.images.push_back(value);
    } else if (flag == "--confidence") {
      options.confidence = parse_threshold(value, flag);
    } else {
      options.iou = parse_threshold(value, flag);
    }
  }
  if (options.model.empty() || options.images.empty()) {
    throw std::invalid_argument("--model and at least one --image are required");
  }
  return options;
}

template<std::size_t Rank, typename TensorInfo>
void require_tensor(
  const TensorInfo & info, const std::array<std::int64_t, Rank> & expected_shape,
  const std::string & name)
{
  const auto shape = info.GetShape();
  if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
    !std::equal(shape.begin(), shape.end(), expected_shape.begin(), expected_shape.end()))
  {
    throw std::runtime_error("Unexpected dtype or shape for tensor " + name);
  }
}

void validate_model(const Ort::Session & session)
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
  require_tensor(input.GetTensorTypeAndShapeInfo(), input_shape, input_name);
  require_tensor(output.GetTensorTypeAndShapeInfo(), output_shape, output_name);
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
    cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));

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

double intersection_over_union(const cv::Rect2d & a, const cv::Rect2d & b)
{
  const double intersection = (a & b).area();
  return intersection / (a.area() + b.area() - intersection);
}

std::vector<Detection> decode(
  const float * output, const Letterbox & letterbox, const cv::Size & original,
  const Options & options)
{
  std::vector<Detection> candidates;
  for (int i = 0; i < candidate_count; ++i) {
    const float green = output[4 * candidate_count + i];
    const float white = output[5 * candidate_count + i];
    const std::size_t class_id = white > green ? 1 : 0;
    const float confidence = class_id == 0 ? green : white;
    if (!std::isfinite(green) || !std::isfinite(white) || confidence < options.confidence) {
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
      return intersection_over_union(box, other) > options.iou;
    })) {
      continue;
    }
    kept.push_back(box);
    detections.push_back({clipped, candidate.confidence, candidate.class_id});
  }
  return detections;
}

int infer(const Options & options)
{
  Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "buoy_onnx_offline");
  Ort::SessionOptions session_options;
  session_options.SetIntraOpNumThreads(2);
  Ort::Session session(env, options.model.c_str(), session_options);
  validate_model(session);
  const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  std::cout << "onnxruntime=" << Ort::GetVersionString() << " provider=CPU"
            << " images=FP32[1,3,960,960] output0=FP32[1,6,18900]"
            << " confidence=" << options.confidence << " iou=" << options.iou << '\n';

  std::array<std::size_t, class_names.size()> counts{};
  for (const auto & path : options.images) {
    const auto bgr = cv::imread(path, cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION);
    if (bgr.empty()) {
      throw std::runtime_error("Cannot read image: " + path);
    }
    auto letterbox = preprocess(bgr);
    auto input = Ort::Value::CreateTensor<float>(
      memory, letterbox.pixels.data(), letterbox.pixels.size(),
      input_shape.data(), input_shape.size());
    const auto outputs = session.Run(
      Ort::RunOptions{nullptr}, &input_name, &input, 1, &output_name, 1);
    if (outputs.size() != 1 || !outputs.front().IsTensor()) {
      throw std::runtime_error("Inference did not return the output0 tensor");
    }
    require_tensor(outputs.front().GetTensorTypeAndShapeInfo(), output_shape, output_name);
    const auto detections = decode(
      outputs.front().GetTensorData<float>(), letterbox, bgr.size(), options);
    std::cout << "image=" << std::quoted(path) << " width=" << bgr.cols << " height=" << bgr.rows
              << " detections=" << detections.size() << '\n';
    for (const auto & detection : detections) {
      const auto & box = detection.box;
      ++counts[detection.class_id];
      std::cout << "  class=" << class_names[detection.class_id] << " id=" << detection.class_id
                << std::fixed << std::setprecision(4) << " score=" << detection.confidence
                << std::setprecision(2) << " xyxy=[" << box.x << ',' << box.y << ','
                << box.x + box.width << ',' << box.y + box.height << "]\n";
    }
  }
  std::cout << "summary images=" << options.images.size();
  for (std::size_t id = 0; id < class_names.size(); ++id) {
    std::cout << ' ' << class_names[id] << '=' << counts[id];
  }
  std::cout << '\n';
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--help") {
    print_usage(std::cout);
    return 0;
  }

  try {
    return infer(parse_options(argc, argv));
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    print_usage(std::cerr);
    return 1;
  }
}
