cmake_minimum_required(VERSION 3.8)
project(moonwake_perception)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(moonwake_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
  HINTS ${ONNXRUNTIME_ROOT} ENV ONNXRUNTIME_ROOT
  PATH_SUFFIXES include include/onnxruntime include/onnxruntime/core/session)
find_library(ONNXRUNTIME_LIBRARY NAMES onnxruntime
  HINTS ${ONNXRUNTIME_ROOT} ENV ONNXRUNTIME_ROOT
  PATH_SUFFIXES lib lib64)
if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY)
  message(FATAL_ERROR
    "ONNX Runtime C++ headers and library are required. Set ONNXRUNTIME_ROOT to their prefix.")
endif()

add_library(buoy_detector STATIC src/buoy_detector.cpp src/buoy_filter.cpp)
target_compile_features(buoy_detector PUBLIC cxx_std_17)
target_compile_options(buoy_detector PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(buoy_detector PUBLIC include)
target_include_directories(buoy_detector SYSTEM PUBLIC
  ${ONNXRUNTIME_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(buoy_detector PUBLIC ${ONNXRUNTIME_LIBRARY} ${OpenCV_LIBS})

add_executable(buoy_detector_node src/buoy_detector_node.cpp)
ament_target_dependencies(buoy_detector_node cv_bridge moonwake_interfaces rclcpp sensor_msgs)
target_compile_options(buoy_detector_node PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(buoy_detector_node buoy_detector)
get_filename_component(onnxruntime_lib_dir "${ONNXRUNTIME_LIBRARY}" DIRECTORY)
set_target_properties(buoy_detector_node PROPERTIES INSTALL_RPATH "${onnxruntime_lib_dir}")
install(TARGETS buoy_detector_node DESTINATION lib/${PROJECT_NAME})
ament_package()
