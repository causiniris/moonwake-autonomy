cmake_minimum_required(VERSION 3.8)
project(moonwake_camera)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(rgbd_preflight src/rgbd_preflight.cpp)
target_compile_features(rgbd_preflight PRIVATE cxx_std_17)
target_compile_options(rgbd_preflight PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(rgbd_preflight cv_bridge message_filters rclcpp sensor_msgs)

install(TARGETS rgbd_preflight DESTINATION lib/${PROJECT_NAME})
ament_package()
