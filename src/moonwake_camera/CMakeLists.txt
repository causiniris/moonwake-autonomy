cmake_minimum_required(VERSION 3.8)
project(moonwake_camera)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(rgbd_preflight src/rgbd_preflight.cpp)
target_compile_features(rgbd_preflight PRIVATE cxx_std_17)
target_compile_options(rgbd_preflight PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(rgbd_preflight cv_bridge message_filters rclcpp sensor_msgs)

add_executable(video_publisher src/video_publisher.cpp)
target_compile_features(video_publisher PRIVATE cxx_std_17)
target_compile_options(video_publisher PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(video_publisher cv_bridge rclcpp sensor_msgs std_msgs)
target_link_libraries(video_publisher ${OpenCV_LIBS})

install(TARGETS rgbd_preflight video_publisher DESTINATION lib/${PROJECT_NAME})
ament_package()
