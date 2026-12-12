cmake_minimum_required(VERSION 3.8)
project(moonwake_perception)

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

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

add_executable(buoy_onnx_offline src/buoy_onnx_offline.cpp)
target_compile_features(buoy_onnx_offline PRIVATE cxx_std_17)
target_compile_options(buoy_onnx_offline PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(buoy_onnx_offline SYSTEM PRIVATE
  ${ONNXRUNTIME_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(buoy_onnx_offline PRIVATE ${ONNXRUNTIME_LIBRARY} ${OpenCV_LIBS})
get_filename_component(onnxruntime_lib_dir "${ONNXRUNTIME_LIBRARY}" DIRECTORY)
set_target_properties(buoy_onnx_offline PROPERTIES INSTALL_RPATH "${onnxruntime_lib_dir}")
install(TARGETS buoy_onnx_offline DESTINATION lib/${PROJECT_NAME})
ament_package()
