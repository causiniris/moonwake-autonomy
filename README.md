# Moonwake Autonomy

`moonwake-autonomy` 是 Moonwake 战队无人船的上位机自主系统总仓库，用于集中维护相机采集、视觉感知、定位与多传感器融合、规划导航、上位机与 MCU 通信桥接，以及整船启动配置。

本仓库采用 **ROS 2 Monorepo**：一个 Git 仓库对应一个 ROS 2 Workspace，所有上位机 Package 在同一个版本下构建、联调和部署。MCU 固件不放在本仓库中，但双方使用的接口和协议必须具有明确、可追踪的版本。

> 当前工作区包含 VLP-16 点云检查与 GLIM 调参台，以及 D455 的 RGB-D 启动配置、采集检查和浮漂 ONNX 离线推理。

## 开发环境

- Ubuntu 22.04
- ROS 2 Humble
- C++17
- Python 3（主要用于 Launch 和工具脚本）
- CMake、`ament_cmake` 与 `colcon`
- Git 与 GitHub Fork 工作流

运行时代码以 C++ 为主。开发环境以 Ubuntu 22.04 为准；Windows 主要用于仓库管理和文档维护，不作为 ROS 2 运行环境。

## 仓库结构

```text
moonwake-autonomy/
├── src/                         # 所有 ROS 2 Package
│   ├── glim/                    # GLIM 核心库（Git 子模块）
│   ├── glim_ros2/               # GLIM ROS 2 接口（Git 子模块）
│   ├── moonwake_bringup/        # 设备启动与配置
│   ├── moonwake_camera/         # RGB-D 输入检查
│   ├── moonwake_localization/   # VLP-16 与 GLIM
│   └── moonwake_perception/     # 浮漂识别
├── docs/                        # 设备接入与验证文档
├── build/                       # colcon 生成，不提交
├── install/                     # colcon 生成，不提交
├── log/                         # colcon 生成，不提交
├── .github/
│   └── pull_request_template.md
├── .editorconfig
├── .gitattributes
├── .gitignore
├── CONTRIBUTING.md
└── README.md
```

仓库根目录只有一套 `build/`、`install/` 和 `log/`。每个 Package 根据实际需要维护自己的 `src/`、`include/`、`launch/`、`config/` 和 `test/`，不得在 Package 内部重复创建工作区级构建目录。

当前自有包为 `moonwake_bringup`、`moonwake_camera`、`moonwake_localization` 和 `moonwake_perception`。官方 RealSense ROS 2 驱动由系统或外部工作区提供。

| Package | 职责 |
| --- | --- |
| `moonwake_interfaces` | 自定义 Message、Service、Action 与接口兼容约定 |
| `moonwake_camera` | RGB-D 输入、时间戳、内参与深度单位检查 |
| `moonwake_perception` | 目标检测、跟踪与视觉测量 |
| `moonwake_localization` | 定位观测与位姿估计 |
| `moonwake_fusion` | GNSS、IMU、视觉等多传感器状态估计 |
| `moonwake_planning` | 任务与路径规划 |
| `moonwake_navigation` | 导航决策与局部目标生成 |
| `moonwake_mcu_bridge` | 上位机与 MCU 之间的通信桥接 |
| `moonwake_bringup` | 整船 Launch、参数组合与统一启动入口 |

## 获取代码

正式开发采用 Fork 工作流。请先在 GitHub 上 Fork 本仓库，再 Clone 自己的 Fork：

```bash
git clone git@github.com:<你的GitHub用户名>/moonwake-autonomy.git
cd moonwake-autonomy

git remote add upstream git@github.com:moonwake-vision/moonwake-autonomy.git
git remote -v
git submodule update --init --recursive
```

GLIM 子模块固定在主仓库记录的提交，目前使用个人 Fork 的 SSH 地址；获取时需要能够访问对应仓库。团队集成时应共同确认子模块仓库的长期维护方式和访问权限。

固定约定为：

```text
origin    = 个人 GitHub Fork
upstream  = moonwake-vision/moonwake-autonomy
```

开始新任务前，从最新的正式 `main` 创建短期任务分支：

```bash
git switch main
git fetch upstream
git merge --ff-only upstream/main
git push origin main
git switch -c feat/camera-usb-capture
```

不要直接在个人 Fork 的 `main` 上开发。完整的分支、Commit、PR 与 Review 规则见 [CONTRIBUTING.md](CONTRIBUTING.md)。

## 构建与测试

D455 启动、官方驱动安装、参数和回放见 [D455 与 ONNX 验证](docs/realsense_d455.md)。

在 Ubuntu 22.04 上，从仓库根目录构建当前点云检查节点：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select moonwake_localization
source install/setup.bash
ros2 run moonwake_localization pointcloud_preflight_node
```

修改 C++ 源码后必须重新构建。不要把 `--symlink-install` 理解为 C++ 代码无需编译。

该节点默认订阅 `/velodyne_points`，检查消息结构、坐标系、时间戳及每点的 `time`、`ring`，并输出诊断信息。它不修改或转发点云；使用时需另行启动 Velodyne ROS 2 驱动。当前实现仅在收到消息时报告，尚不能独立检测持续断流。

### VLP-16 无 IMU 的 GLIM 测试

GLIM 的源码构建需要额外的 GTSAM、gtsam_points 等依赖；本配置的全局建图使用 GPU，还需要 CUDA 工具链和图形依赖。当前分支尚未提供完整依赖安装步骤，必须先完成 GLIM 和 `glim_ros` 的构建。

在雷达已供电、网络已配置好后，先单独启动 Velodyne 驱动：

```bash
source /opt/ros/humble/setup.bash
ros2 launch velodyne velodyne-all-nodes-VLP16-launch.py
```

在另一个终端构建本包并启动 GLIM 和点云检查节点：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select moonwake_localization
source install/setup.bash
ros2 launch moonwake_localization glim_vlp16_lidar_only.launch.py
```

启动文件默认使用 `config/glim/vlp16_building_loop/`。GLIM 使用 CT LiDAR-only 里程计和逐点时间去畸变，关闭子图和全局建图中的 IMU 因子，并订阅 `/velodyne_points`。预处理和里程计使用单线程。更换驱动配置后，应重新核对发布端与 `RELIABLE / VOLATILE` 订阅 QoS 的兼容性。需要通用预设时，用 `config_path` 指向已安装的 `config/glim/vlp16_lidar_only/`。

此版本 GLIM 仍会建立一个未使用的 IMU 订阅，配置中的 `/moonwake_unused_imu` 是占位话题，不表示需要接入 IMU。`velodyne` 暂时作为位姿和点云坐标系，不代表已经完成雷达到船体的外参标定。

GLIM 正常退出时会保存结果；启动文件默认使用 `/tmp` 下每次不同的目录，并在启动参数中显示该路径。`/tmp` 不保证长期保存，需要保留结果时可通过 `dump_path` 指定一个未使用的目录。

已使用真实 VLP-16 点云录包验证 LiDAR-only GPU 建图。GLIM 自带窗口和 RViz 模块默认启用；RViz 中可使用 `map` 固定坐标系和 `/glim_ros/map` 点云话题观察地图。

### GLIM 调参台

在 Ubuntu 桌面的终端中，进入工作区根目录运行以下命令。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run moonwake_localization glim_tuner
```

首次构建时，先初始化两个 GLIM 子模块并安装 GLIM 所需的 GTSAM 和 gtsam_points。启用 GPU 时还需要 CUDA 工具链。安装桌面依赖并构建工作区中的 GLIM、`glim_ros` 和调参台。

```bash
sudo apt install python3-pyqt5 python3-yaml
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to moonwake_localization
```

构建后执行上面的启动命令。在线模式由调参台启动 `glim_rosnode`，启动雷达驱动后即可选择对应的 ROS 2 点云话题。

#### 算法模式与传感器

「算法模式」默认选择 VLP-16 LiDAR-only（建筑物大场景）。也可选择通用 VLP-16 LiDAR-only、LiDAR + IMU（CPU）或 LiDAR + IMU（GPU）。CPU 和 GPU 预设读取安装的 GLIM 配置，使用各自的前端和建图参数。也可以在「配置模板」加载现有的、含 `config.json` 的目录。选择模式后，「前端」页显示当前模块和适用参数。

LiDAR + IMU 模式需要配置点云和 IMU 话题。录包回放会检查两种消息及其数量，在线模式提供每个话题的 QoS 设置，并显示发布者和 IMU 数据是否到达。「传感器」页可编辑 IMU 噪声和 `T_lidar_imu`，该变换把 IMU 坐标中的点变换到 LiDAR 坐标，格式为 `x y z qx qy qz qw`。上游预设里的外参是示例，实际建图应填入你的设备标定结果。「时间与坐标系」页可编辑两个传感器的时间偏移（秒）和坐标系名称。

#### VLP-16 建筑物大场景预设

默认 [建筑物大场景配置](src/moonwake_localization/config/glim/vlp16_building_loop/config.json) 对应 2026-12-08 完成的在线调参记录。该轮接收 3,837 个位姿样本，使用 iVox 0.75 m、远点阈值 40 m、30 个协方差近邻及关闭的 CT dogleg。通用预设使用 iVox 0.25 m、远点阈值 100 m。

以该建筑场景预设从头回放 12 月 6 日的 VLP-16 建筑物大圈录包，输入包含 3,983 帧点云。关闭可视化扩展的 GPU 回放保存了 3,973 个雷达位姿，优化轨迹的首尾距离为 17.23 m。该距离反映这次回放的残余闭环偏差，现场验收时仍需核对真实轨迹。

#### 录包回放

1. 选择含 `metadata.yaml` 的 ROS 2 录包目录。界面显示当前配置所需的点云话题、帧数和包时长。选择起始偏移和处理时长，时长填 `0` 时运行到包尾。
2. 先用默认 VLP-16 配置跑一轮，在「轨迹对比」里设为对照。回到「参数与运行」，修改一个参数并在相同区段复跑。每轮通过 `glim_rosbag` 直接读取录包，在结果目录下保存独立的 `config/`、`glim.log`、`run.json` 和 `map/`。可以用「用此轮参数」载入之前保存的配置。
3. 在「轨迹对比」中查看前端、全局优化和对照轨迹。前端失稳时先看最大单帧位移、轨迹和地图形状。首尾位置差适用于确实回到起点的区段。拖动平移或使用滚轮缩放，可通过「打开 GLIM 地图」在原生三维窗口里查看输出。
4. 「因子图」读取已保存的 `graph.txt` 及子图位姿，显示全局子图匹配约束。用子图编号间隔过滤跨段匹配，点击节点可高亮相关约束。结合实际路线和地图核对疑似回环。此前保存的 GLIM 地图可通过「打开已有结果」直接导入。

调参台默认写入当前目录下的 `rosbag2_glim_tuning/`。如果录包区段很短，GLIM 可能尚未形成可保存的子图，可延长处理时长后重试。

#### 在线 ROS 2

1. 启动雷达驱动，在同一 ROS 2 域启动调参台。输入模式切换为「在线 ROS 2」，选择点云话题（VLP-16 默认 `/velodyne_points`）和匹配驱动的 QoS。也可以用 `ros2 bag play` 发布 ROS 话题测试这一模式。
2. 点击「开始在线建图」。轨迹页随 GLIM 的 LiDAR 里程计更新，并显示话题发现情况和位姿接收频率。勾选「打开 GLIM 实时三维窗口」可看实时点云和地图。
3. 修改参数后点击「应用参数并重启」。GLIM 在启动时读取 JSON 配置，这个操作会保存当前建图，并以新参数开始一轮独立的建图。点击「停止并保存」后可看完整的全局轨迹和因子图。

## 版本与验证含义

- 任务分支：正在开发或等待 Review；
- `main`：已经完成 Review、可以构建，并通过当前阶段约定的岸上验证；
- `onboard-YYYYMMDD-NN` Tag：已经记录一次指定的船上或下水验证；
- `release/*`：仅在比赛版本需要冻结，而 `main` 仍需继续开发时由 Maintainer 创建。

岸上编译成功不代表代码已经安全通过实船验证。与推进器、舵机或安全链有关的输出，在完成接口评审、岸上联调和规定的实船验证前，不得作为真实控制指令使用。

## 数据、模型与秘密信息

下列内容不得直接提交到普通 Git 历史：

- `build/`、`install/`、`log/` 和其他生成物；
- 数据集、模型权重、TensorRT Engine、rosbag、原始视频和大体积日志；
- 密码、Token、SSH 私钥、设备密钥和真实 `.env`；
- 个人绝对路径和只适用于单台电脑的临时配置。

ROS 2 参数、传感器标定和正式运行配置通常是可复现性的一部分，不应被笼统排除。含秘密或本地信息的配置应提交脱敏的 `.example` 模板，并忽略真实文件。

## 参与协作

所有修改通过任务分支和 Pull Request 进入 `main`。PR 必须说明修改背景、主要改动、实际验证、影响范围和已知限制。接口、依赖、参数、启动方式或部署步骤发生变化时，应在同一 PR 更新对应文档。

问题、设计讨论和无法复现的异常优先通过 GitHub Issue 记录，避免重要结论只保留在个人聊天记录中。

## License

本仓库目前尚未选择开源许可证。在正式添加 `LICENSE` 前，请勿假定仓库内容已经获得对外复制、修改或再发布授权。
