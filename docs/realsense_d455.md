# D455 RGB-D 与浮漂 ONNX 离线验证

## 构建环境

使用 Ubuntu 22.04、ROS 2 Humble、C++17 和官方 RealSense ROS 2 驱动。本分支固定了驱动 4.56.4，要求 `librealsense2` ≥ 2.56 及开发文件。安装 SDK 后运行 `rs-enumerate-devices`，核对型号、序列号、固件、USB 连接和流配置。[RealSense SDK Linux 安装说明](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md) · [驱动源码及版本记录](../third_party/realsense_ros/README.md)

推理需要 OpenCV 和 ONNX Runtime C++ CPU 版的头文件及共享库。已验证 ONNX Runtime 1.15.1。ONNX Runtime 装在自定义位置时，在构建前把 `ONNXRUNTIME_ROOT` 设为含 `include/` 和 `lib/` 的目录。希望先单独验证相机时，可从以下命令的 `--packages-up-to` 中去掉 `moonwake_perception`。[ONNX Runtime 安装说明](https://onnxruntime.ai/docs/install/)

首次使用 rosdep 时，先执行 `sudo rosdep init` 和 `rosdep update`。从仓库根目录执行以下构建命令。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/realsense2_camera src/realsense2_camera_msgs \
  src/moonwake_bringup src/moonwake_camera src/moonwake_perception \
  --ignore-src --skip-keys=librealsense2 -r -y
colcon build --symlink-install --packages-up-to moonwake_bringup moonwake_camera moonwake_perception \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

## 切换视频和 D455 输入

`camera.launch.py` 通过 `source` 选择输入，每次启动只运行选中的发布端。切换时先用 Ctrl-C 停止当前 launch，再用另一组参数启动。两种模式都向 `/sensors/camera/image_raw` 发布 `sensor_msgs/msg/Image`，下游 RGB 节点可订阅同一个 Topic。

```bash
# 本地视频按文件帧率播放，到末尾退出
ros2 launch moonwake_bringup camera.launch.py source:=video video_path:=/path/to/video.mp4

# 本地视频循环播放，可指定帧率
ros2 launch moonwake_bringup camera.launch.py source:=video video_path:=/path/to/video.mp4 \
  video_loop:=true video_fps:=20.0

# D455 实时 RGB-D，接上相机后启动
rs-enumerate-devices
ros2 launch moonwake_bringup camera.launch.py source:=d455
```

视频节点发布 `rgb8`，用发布时刻作为 ROS 消息时间戳，光学帧为 `video_color_optical_frame`，QoS 为 `BEST_EFFORT / VOLATILE / KEEP_LAST 5`。视频模式仅发布 RGB。需要对齐深度及相机内参的处理节点使用 D455 模式。`video_fps:=0.0` 使用文件标注的帧率。

## D455 接口

`source` 默认选用 D455，原有 `ros2 launch moonwake_bringup d455.launch.py` 仍可直接启动设备。多台 D455 可加 `serial_no:=123456789012` 选定序列号。默认彩色为 `640x480x30 / RGB8`，原始深度为 `848x480x30 / Z16`，深度通过官方驱动配准到彩色网格。此组合来自同版本驱动的 D455 对齐测试。若实机支持列表不同，用 `config_file:=/绝对路径/d455.yaml` 加载修改后的配置，保留 YAML 节点名 `/sensors/d455`。[默认参数](../src/moonwake_bringup/config/d455.yaml) · [上游 D455 流配置用例](../src/realsense2_camera/test/live_camera/test_camera_aligned_tests.py)

| 标准 Topic | ROS 2 类型 | 约定 |
| --- | --- | --- |
| `/sensors/camera/image_raw` | `sensor_msgs/msg/Image` | D455 默认 `rgb8`，使用彩色光学坐标系 |
| `/sensors/camera/aligned_depth/image_raw` | `sensor_msgs/msg/Image` | D455 默认 `16UC1`，毫米，`0` 为无效点。像素网格、分辨率和光学 `frame_id` 与 RGB 一致 |
| `/sensors/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | 彩色流的内参、畸变、分辨率和光学 `frame_id` |

Launch 将驱动的相对私有 Topic `~/color/image_raw`、`~/aligned_depth_to_color/image_raw`、`~/color/camera_info` 映射到标准接口。数据沿用驱动生成的 `header.stamp` 和 `frame_id`，D455 的预期光学帧为 `d455_color_optical_frame`。同一 frameset 的消息可能使用同一个驱动时间戳，时间戳差只能说明 ROS 消息在该时钟下的配对情况。D455 配置使用 `SENSOR_DATA`，预期发布端为 `BEST_EFFORT / VOLATILE / KEEP_LAST 5`。配准深度的发布端沿用彩色流 QoS。请通过实际端点核对。后续 Gemini 335L 继续使用这些 Topic 和标准类型，迁移时核对光学帧、时间戳及深度编码和单位。检查工具也支持以米为单位的 `32FC1`，忽略非正值及非有限值。现有接口使用 `sensor_msgs`，团队自定义消息统一归 `moonwake_interfaces`。[D455 remap](../src/moonwake_bringup/launch/d455.launch.py) · [驱动发布端](../src/realsense2_camera/src/rs_node_setup.cpp) · [深度单位转换](../src/realsense2_camera/src/base_realsense_node.cpp)

## 真机检查

在另一个终端加载同一工作区，检查端点、内参和帧率。

```bash
for topic in image_raw aligned_depth/image_raw camera_info; do
  ros2 topic info -v "/sensors/camera/$topic"
done
ros2 topic echo /sensors/camera/camera_info --qos-reliability best_effort --once
ros2 topic hz /sensors/camera/image_raw
ros2 topic hz /sensors/camera/aligned_depth/image_raw
```

把较大、边缘清晰的哑光平板正对相机，居中并覆盖图像中心的 11×11 像素。沿光轴测量彩色光学中心到平板正面的距离，例如 1.00 m，然后启动检查节点。以 2.00 m 再测一轮，用实际量得的距离替换 `expected_distance_m`。示例容差为 0.05 m。

```bash
ros2 run moonwake_camera rgbd_preflight --ros-args -r __ns:=/sensors/camera \
  -p expected_distance_m:=1.0 -p distance_tolerance_m:=0.05
```

检查节点订阅相对 Topic，接收 QoS 为 `BEST_EFFORT / VOLATILE / KEEP_LAST 10`，默认按采集时间戳在 20 ms 窗口内匹配 RGB、深度和 CameraInfo。日志报告原始时间戳、`depth-RGB` 与 `info-RGB`、已匹配帧的平均及最大绝对 RGB-D 时间差、分辨率、编码、光学帧、内参和中心深度中位数。归档时同时保留完整 CameraInfo 和端点 QoS 输出。缺少已知距离时，省略 `expected_distance_m` 仍可查看测量值。

在 RViz2 分别加载两个 Image 显示项，把订阅设为 Best Effort。移动平板使边缘也经过画面非中心区域，比较相同像素处的 RGB 边缘和深度突变，记录代表位置的像素偏差、实测深度和有效像素比例。以检查时的光照和距离为准记录结果。

## 录包与回放

相机启动后将数据录入工作区外。用 Ctrl-C 正常结束录制。

```bash
mkdir -p "$HOME/moonwake-data"
BAG="$HOME/moonwake-data/d455_rgbd_$(date +%Y%m%d_%H%M%S)"
ros2 bag record -o "$BAG" \
  /sensors/camera/image_raw /sensors/camera/aligned_depth/image_raw \
  /sensors/camera/camera_info /tf /tf_static
ros2 bag info "$BAG"
```

停止采集驱动后先启动 `rgbd_preflight`，把 `BAG` 设为要回放的录包目录，再启动回放。

```bash
ros2 bag play "$BAG" --delay 2
```

上面的检查节点直接比较消息头时间戳，常规回放即可。其他消费者需要仿真时钟时，可为 `ros2 bag play` 加 `--clock` 并启用消费者的 `use_sim_time`。

## ONNX 离线推理

使用 [本地模型目录](../model/README.md) 的任务权重。输入可为原始图片或保存的 D455 彩色帧，`--image` 可重复传入多张。

```bash
sha256sum model/best.onnx
ros2 run moonwake_perception buoy_onnx_offline \
  --model "$PWD/model/best.onnx" --image /path/to/original.jpg \
  --confidence 0.25 --iou 0.45
```

程序通过 ONNX Runtime C++ CPU 会话校验模型张量名称、FP32 类型和固定维度，并再次检查实际推理输出。按 960×960 等比例缩放及居中补边（像素值 114），以 RGB、NCHW、[0,1] 送入 `images[1,3,960,960]`。解析 opset 17 模型的 `output0[1,6,18900]`，前四个通道为 `cx,cy,w,h`，末两个通道为类别分数，类别索引 0 为 `green_buoy`、1 为 `white_buoy`。每个候选取最高类别分数，按类执行 IoU NMS。输出按置信度排序，`xyxy` 为去除补边、缩放回原图并裁剪后的像素边界。

## 本次验收

| 项目 | 结果 |
| --- | --- |
| 已编译 | Ubuntu 22.04.5、ROS 2 Humble。驱动 4.56.4 与 librealsense 2.59.1、三个 Moonwake 包共五个包构建通过。D455 launch 启动后驱动进入设备发现。 |
| 已验证输入切换 | 通过 `camera.launch.py` 依次启动两种输入。测试视频按文件的 8 FPS 发布全部 12 帧后退出，循环模式以指定的 12 FPS 继续发布。D455 模式用合成 SDK 录包验证三个标准 Topic。两种模式各自只有一个 RGB 发布端。 |
| 已录制和回放 | 合成 RGB-D rosbag2，三条标准 Topic 各 96 条，回放发布端均为 `BEST_EFFORT / VOLATILE`。RGB 和深度同为 64×48、`rgb8 / 16UC1`，三者共用合成光学帧，`depth-RGB=+2.000 ms`，`info-RGB=0.000 ms`。CameraInfo 的 `fx=fy=55`，`cx=31.5`，`cy=23.5`。中心 121/121 像素有效，1250 mm 解读为 1.250 m。 |
| 已验证官方驱动发布 | 用带合成设备内外参的原生 RealSense SDK 录包启动同一 launch。驱动将 848×480 原始深度对齐到 640×480 彩色网格，三个标准 Topic 均为 `BEST_EFFORT / VOLATILE`，同一组消息的时间戳一致且共用 `d455_color_optical_frame`。在图像中心行，彩色目标和深度突变边缘同为 x=220、419。输入深度单位为 0.5 mm，中心原始值 2500 经驱动转为 1250 mm。 |
| 已接真机 | 待验证。本机 `rs-enumerate-devices` 和驱动均未枚举到 D455，实际流配置、时差、光学帧、配准和实测距离待接入后核对。 |
| 离线推理 | ONNX Runtime C++ 1.15.1 CPU，模型 SHA-256、opset 17 和张量规格核对通过。按类 NMS、坐标恢复、边界裁剪和错误输出张量规格的拒绝行为用固定候选另行验证。原图覆盖结果见下文。 |

- 团队本地 `green_buoy v0.1.1` 的 68 张 test 原图共产生 73 个绿框。每张图至少有一个绿框与标注 IoU ≥ 0.5，逐图最佳匹配的平均 IoU 为 0.895。五个白类输出经目视复核，落在水面、船体或字幕处。
- 用 `pdfimages -f 30 -l 30 -j` 提取公开资料第 30 页内嵌的两张白浮球原图。第一张为 1390×658，模型定位到 `white_buoy`，分数 0.7560，`xyxy=[625.02,420.79,816.75,568.04]`。第二张嵌图保留了侧转方向，模型未检出。另测一张橙色系泊浮漂照片，被模型判成白类，分数 0.6186。[白浮球原图来源](https://www.qldc.govt.nz/media/2mui5zps/rm220763-application-as-notified.pdf#page=30) · [橙色浮漂原图来源](https://commons.wikimedia.org/wiki/File:Mooring_Buoy.jpg)

上述结果采用置信度 0.25、NMS IoU 0.45。白类结果只记录样例及观察到的误检，后续按绿白两类分别验证传统视觉过滤时可复核这些情况。
