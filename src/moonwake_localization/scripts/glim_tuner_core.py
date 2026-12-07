"""Read GLIM inputs and results, and create reproducible offline runs."""

import json
import math
import re
import shutil
import tempfile
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import yaml


@dataclass(frozen=True)
class Parameter:
    key: str
    description: str
    low: float = 0
    high: float = math.inf
    choices: tuple[str, ...] = ()


ODOMETRY_LABELS = {
    "libodometry_estimation_ct.so": "CT LiDAR-only",
    "libodometry_estimation_cpu.so": "LiDAR + IMU（CPU）",
    "libodometry_estimation_gpu.so": "LiDAR + IMU（GPU）",
}

CPU_MODULES = {
    "config_odometry": "config_odometry_cpu.json",
    "config_sub_mapping": "config_sub_mapping_cpu.json",
    "config_global_mapping": "config_global_mapping_cpu.json",
}


PARAMETERS = {
    "config_sensors": ("传感器", "sensors", (
        Parameter("T_lidar_imu", "将 IMU 坐标变换到 LiDAR 坐标。顺序 x y z qx qy qz qw，平移单位 m。"),
        Parameter("global_shutter_lidar", "开启时按刚性扫描处理，适合做去畸变对照。"),
        Parameter("autoconf_perpoint_times", "自动识别逐点时间的单位和类型。"),
        Parameter("autoconf_prefer_frame_time", "自动识别时保留点云消息头的帧时间。"),
        Parameter("perpoint_relative_time", "关闭自动识别时，将逐点时间解释为相对帧时间。"),
        Parameter("perpoint_time_scale", "关闭自动识别时，将逐点时间乘以此系数转成秒。", 1e-12),
        Parameter("imu_acc_noise", "加速度计噪声。", 1e-12),
        Parameter("imu_gyro_noise", "陀螺仪噪声。", 1e-12),
        Parameter("imu_int_noise", "IMU 积分噪声。", 1e-12),
        Parameter("imu_bias_noise", "IMU 偏置随机游走噪声。", 1e-12),
    )),
    "config_ros": ("时间与坐标系", "glim_ros", (
        Parameter("points_time_offset", "加到点云帧时间上的偏移，单位 s。", -math.inf),
        Parameter("imu_time_offset", "加到 IMU 时间戳上的偏移，单位 s。", -math.inf),
        Parameter("acc_scale", "加速度比例系数。0 表示让 GLIM 自动识别。"),
        Parameter("lidar_frame_id", "LiDAR 坐标系，留空时从点云消息读取。"),
        Parameter("imu_frame_id", "IMU 坐标系，留空时从 IMU 消息读取。"),
        Parameter("base_frame_id", "基座坐标系，留空时使用 IMU 坐标系。"),
        Parameter("publish_imu2lidar", "发布 IMU 与 LiDAR 之间的 TF。"),
    )),
    "config_preprocess": ("点云预处理", "preprocess", (
        Parameter("k_correspondences", "估计局部协方差的近邻数。VLP-16 已验证 30。", 3),
        Parameter("downsample_resolution", "降采样体素分辨率，单位 m。", 1e-6),
        Parameter("use_random_grid_downsampling", "使用随机体素采样。"),
        Parameter("random_downsample_target", "随机采样目标点数。0 表示用采样比例。"),
        Parameter("random_downsample_rate", "目标点数为 0 时使用的采样比例。", 1e-6, 1),
        Parameter("distance_near_thresh", "GLIM 输入的近距过滤门限，单位 m。"),
        Parameter("distance_far_thresh", "GLIM 输入的远距过滤门限，单位 m。", 1e-6),
        Parameter("enable_outlier_removal", "启用统计离群点过滤。"),
        Parameter("num_threads", "预处理线程数。单线程便于同包对照。", 1),
    )),
    "config_odometry": ("前端", "odometry_estimation", (
        Parameter("initialization_mode", "LOOSE 使用 LiDAR 和 IMU 初始化，NAIVE 从加速度方向估计重力。",
                  choices=("LOOSE", "NAIVE")),
        Parameter("initialization_window_size", "LOOSE 初始化的时间窗口，单位 s。", 1e-6),
        Parameter("fix_imu_bias", "固定 IMU 初始偏置。"),
        Parameter("validate_imu", "检查并记录 IMU 数据质量。"),
        Parameter("use_isam2_dogleg", "使用 iSAM2 Dogleg 更新策略。"),
        Parameter("isam2_relinearize_skip", "iSAM2 重线性化检查间隔。", 1),
        Parameter("isam2_relinearize_thresh", "iSAM2 重线性化门限。", 1e-12),
        Parameter("ivox_resolution", "前端局部地图的 iVox 体素大小，单位 m。", 1e-6),
        Parameter("ivox_min_points_dist", "iVox 格内保留点的最小间距，单位 m。"),
        Parameter("ivox_min_dist", "CPU GICP 的 iVox 格内最小点间距，单位 m。"),
        Parameter("ivox_lru_thresh", "局部地图体素保留窗口。", 1),
        Parameter("lru_thresh", "CPU GICP 的 iVox 体素保留窗口。", 1),
        Parameter("registration_type", "CPU 前端的配准方法。", choices=("GICP", "VGICP")),
        Parameter("target_downsampling_rate", "配准目标点云的采样比例。", 1e-6, 1),
        Parameter("vgicp_resolution", "CPU VGICP 体素大小，单位 m。", 1e-6),
        Parameter("voxel_resolution", "GPU VGICP 基础体素大小，单位 m。", 1e-6),
        Parameter("voxel_resolution_max", "自适应 VGICP 的最大体素大小，单位 m。", 1e-6),
        Parameter("full_connection_window_size", "近期帧的全连接窗口大小。", 2),
        Parameter("keyframe_update_strategy", "GPU 前端关键帧插入策略。",
                  choices=("OVERLAP", "DISPLACEMENT", "ENTROPY")),
        Parameter("max_num_keyframes", "前端保留的最大关键帧数。", 1),
        Parameter("keyframe_max_overlap", "重叠率策略的关键帧插入门限。", 0, 1),
        Parameter("max_iterations", "CPU 前端配准的最大迭代次数。", 1),
        Parameter("max_correspondence_distance", "配准最大对应距离，单位 m。", 1e-6),
        Parameter("location_consistency_inf_scale", "相邻扫描之间的位姿连续性权重。", 1e-12),
        Parameter("constant_velocity_inf_scale", "扫描内运动约束权重。", 1e-12),
        Parameter("lm_max_iterations", "每帧配准的最大 LM 迭代次数。", 1),
        Parameter("smoother_lag", "固定滞后窗口，单位 s。", 0.1),
        Parameter("num_threads", "前端线程数。单线程便于同包对照。", 1),
    )),
    "config_sub_mapping": ("子图", "sub_mapping", (
        Parameter("max_num_keyframes", "每张子图的最大关键帧数。", 1),
        Parameter("max_keyframe_overlap", "重叠率策略使用的关键帧门限。", 0, 1),
        Parameter("keyframe_update_interval_trans", "距离策略的关键帧间隔，单位 m。"),
        Parameter("submap_downsample_resolution", "子图点云的降采样分辨率，单位 m。", 1e-6),
    )),
    "config_global_mapping": ("全局建图", "global_mapping", (
        Parameter("min_implicit_loop_overlap", "添加隐式匹配约束所需的重叠率。", 0, 1),
        Parameter("max_implicit_loop_distance", "搜索潜在重叠子图的距离上限，单位 m。", 1e-6),
        Parameter("submap_voxel_resolution", "全局子图匹配的基础体素分辨率，单位 m。", 1e-6),
    )),
}

# GLIM accepts comments in JSON. Preserve tokens inside quoted strings.
JSON_TOKEN = re.compile(r'"(?:[^"\\]|\\.)*"|//[^\n]*|/\*.*?\*/', re.DOTALL)


def read_json(path):
    source = path.read_text(encoding="utf-8")
    return json.loads(JSON_TOKEN.sub(lambda m: m[0] if m[0].startswith('"') else " ", source))


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


class Config:
    def __init__(self, directory, module_files=None):
        self.directory = Path(directory).expanduser().resolve()
        manifest = read_json(self.directory / "config.json")
        self.module_files = module_files or {}
        self.files = manifest["global"] | self.module_files
        self.values = {
            group: read_json(self.path(group))[section]
            for group, (_, section, _) in PARAMETERS.items()
        }
        self.ros = self.values["config_ros"]
        self.odometry = self.values["config_odometry"].get("so_name", "libodometry_estimation_cpu.so")
        self.requires_imu = self.odometry != "libodometry_estimation_ct.so" or any(
            self.ros.get(f"enable_{stage}_mapping", True)
            and self.values[group].get("enable_imu", self.values[group].get("so_name", module) == module)
            for stage, group, module in (("local", "config_sub_mapping", "libsub_mapping.so"),
                                         ("global", "config_global_mapping", "libglobal_mapping.so"))
        )

    def path(self, group):
        relative_path = Path(self.files.get(group, f"{group}.json"))
        if relative_path.is_absolute() or ".." in relative_path.parts:
            raise ValueError(f"{group} 必须引用配置目录内的相对路径。")
        return self.directory / relative_path

    def snapshot(self, directory, changes, source):
        shutil.copytree(self.directory, directory)
        if self.module_files:
            manifest_path = directory / "config.json"
            manifest = read_json(manifest_path)
            manifest["global"].update(self.module_files)
            write_json(manifest_path, manifest)
        resulting = Config(directory)
        for group, values in changes.items():
            section = PARAMETERS[group][1]
            path = resulting.path(group)
            data = read_json(path)
            data[section].update(values)
            write_json(path, data)
        path = resulting.path("config_ros")
        data = read_json(path)
        ros = data["glim_ros"]
        ros["points_topic"] = source.topic
        if source.imu_topic:
            ros["imu_topic"] = source.imu_topic
        ros["extension_modules"] = [module for module in ros.get("extension_modules", [])
                                    if module not in ("librviz_viewer.so", "libstandard_viewer.so")]
        if isinstance(source, LiveInput):
            ros.setdefault("points_qos", {})["reliability"] = source.reliability
            if source.imu_topic:
                ros.setdefault("imu_qos", {})["reliability"] = source.imu_reliability
            ros["extension_modules"].append("librviz_viewer.so")
            if source.viewer:
                ros["extension_modules"].append("libstandard_viewer.so")
        write_json(path, data)


def parameter_value(spec, current, typed):
    if isinstance(current, bool):
        if isinstance(typed, bool):
            return typed
        raise ValueError(f"{spec.key} 需要开关值。")
    if isinstance(current, str):
        return typed.strip()
    if spec.key == "T_lidar_imu":
        return transform_value(typed)
    try:
        value = int(typed) if isinstance(current, int) else float(typed)
    except ValueError as error:
        raise ValueError(f"{spec.key} 的数值格式有误。") from error
    upper = min(spec.high, 2**31 - 1) if isinstance(current, int) else spec.high
    if not spec.low <= value <= upper or (isinstance(value, float) and not math.isfinite(value)):
        if not math.isfinite(spec.low):
            raise ValueError(f"{spec.key} 需要有限数值。")
        bounds = f"{spec.low:g}–{upper:g}" if math.isfinite(upper) else f"≥ {spec.low:g}"
        raise ValueError(f"{spec.key} 需要在 {bounds} 范围内。")
    return value


def transform_value(text):
    try:
        values = [float(part) for part in re.split(r"[\s,]+", text.strip().strip("[]").strip())]
    except ValueError as error:
        raise ValueError("T_lidar_imu 需要 7 个数字，顺序为 x y z qx qy qz qw。") from error
    if len(values) != 7 or not all(map(math.isfinite, values)):
        raise ValueError("T_lidar_imu 需要 7 个有限数值，顺序为 x y z qx qy qz qw。")
    if not math.isclose(math.hypot(*values[3:]), 1.0, abs_tol=0.005):
        raise ValueError("T_lidar_imu 的四元数长度应接近 1。")
    return values


@dataclass(frozen=True)
class Bag:
    directory: Path
    duration: float
    count: int
    topic: str
    imu_topic: str | None = None
    imu_count: int = 0


@dataclass(frozen=True)
class LiveInput:
    topic: str
    reliability: str
    viewer: bool
    imu_topic: str | None = None
    imu_reliability: str | None = None


def load_bag(directory, points_topic, imu_topic=None):
    folder = Path(directory).expanduser().resolve()
    with (folder / "metadata.yaml").open(encoding="utf-8") as metadata:
        info = yaml.safe_load(metadata)["rosbag2_bagfile_information"]
    for filename in info["relative_file_paths"]:
        payload = folder / filename
        if not payload.is_file():
            raise ValueError(f"录包缺少数据文件 {filename}。")
    counts = {(entry["topic_metadata"]["name"], entry["topic_metadata"]["type"]): entry["message_count"]
              for entry in info["topics_with_message_count"]}
    point_count = counts.get((points_topic, "sensor_msgs/msg/PointCloud2"), 0)
    if not point_count:
        raise ValueError(f"录包中没有有效的 {points_topic} 点云帧。")
    imu_count = counts.get((imu_topic, "sensor_msgs/msg/Imu"), 0)
    if imu_topic and not imu_count:
        raise ValueError(f"当前模式需要 IMU。录包中没有 {imu_topic} 的 sensor_msgs/msg/Imu 数据。")
    duration = info["duration"]["nanoseconds"] / 1e9
    return Bag(folder, duration, point_count, points_topic, imu_topic, imu_count)


def new_run(output_root, config, source, changes, label, offset, duration):
    output_root = Path(output_root).expanduser().resolve()
    if output_root.is_relative_to(config.directory):
        raise ValueError("结果目录应位于配置模板目录之外。")
    output_root.mkdir(parents=True, exist_ok=True)
    prefix = datetime.now().strftime("%Y%m%d_%H%M%S_")
    folder = Path(tempfile.mkdtemp(prefix=prefix, dir=output_root))
    metadata = {
        "label": label or folder.name,
        "time": datetime.now().isoformat(timespec="seconds"),
        "topic": source.topic,
        "imu_topic": source.imu_topic,
        "odometry": config.odometry,
        "status": "running",
        "changes": [
            {"parameter": f"{PARAMETERS[group][1]}.{key}",
             "before": config.values[group][key], "after": value}
            for group, values in changes.items() for key, value in values.items()
        ],
    }
    live = source if isinstance(source, LiveInput) else None
    if live:
        metadata.update(mode="online", reliability=live.reliability, imu_reliability=live.imu_reliability,
                        viewer=live.viewer)
    else:
        metadata.update(mode="bag", bag=str(source.directory), offset=offset, duration=duration)
    write_json(folder / "run.json", metadata)
    try:
        config.snapshot(folder / "config", changes, source)
    except (OSError, ValueError, KeyError, TypeError) as error:
        metadata.update(status="failed", error=str(error))
        write_json(folder / "run.json", metadata)
        raise
    return folder, metadata


def ros_arguments(folder):
    return [
        "--ros-args",
        "-p", f"config_path:={json.dumps(str(folder / 'config'), ensure_ascii=False)}",
        "-p", f"dump_path:={json.dumps(str(folder / 'map'), ensure_ascii=False)}",
    ]


def replay_arguments(bag, folder, offset, duration):
    # glim_rosbag expands paths with POSIX glob even when passed through argv.
    path = str(bag.directory).translate({ord(ch): "\\" + ch for ch in r"\[]?*"})
    return [
        path, *ros_arguments(folder), "-p", "auto_quit:=true",
        "-p", f"start_offset:={offset:.9f}",
        "-p", f"playback_duration:={duration:.9f}",
    ]


def online_arguments(folder, node_name):
    return [
        *ros_arguments(folder), "-r", f"__node:={node_name}",
        "-r", f"/tf:=/{node_name}/tf", "-r", f"/tf_static:=/{node_name}/tf_static",
    ]


def poses(path):
    if not path.is_file():
        return []
    points = []
    with path.open(encoding="utf-8") as source:
        for line in source:
            parts = line.split()
            if not parts:
                continue
            if len(parts) < 4:
                raise ValueError(f"无法读取 {path.name} 的轨迹格式。")
            point = tuple(float(value) for value in parts[1:4])
            if not all(map(math.isfinite, point)):
                raise ValueError(f"{path.name} 包含无效位置。")
            points.append(point)
    return points


def trajectory_metrics(points):
    if len(points) < 2:
        return (len(points), None, None, None)
    steps = [math.dist(a, b) for a, b in zip(points, points[1:])]
    return (len(points), math.dist(points[0], points[-1]), max(steps), sum(steps))


@dataclass(frozen=True)
class Factor:
    kind: str
    a: int
    b: int

    @property
    def separation(self):
        return abs(self.b - self.a)


def load_graph(dump):
    points = {}
    for path in sorted(dump.glob("[0-9][0-9][0-9][0-9][0-9][0-9]/data.txt")):
        with path.open(encoding="utf-8") as source:
            identifier = source.readline().split()
            heading = source.readline().strip()
            rows = [source.readline().split() for _ in range(3)]
        if len(identifier) != 2 or identifier[0] != "id:" or heading != "T_world_origin:":
            continue
        if any(len(row) != 4 for row in rows):
            continue
        point = tuple(float(row[3]) for row in rows)
        if all(map(math.isfinite, point)):
            points[int(identifier[1])] = point
    factors = []
    with (dump / "graph.txt").open(encoding="utf-8") as source:
        for line in source:
            parts = line.split()
            if len(parts) == 4 and parts[0] == "matching_cost":
                factor = Factor(parts[1], int(parts[2]), int(parts[3]))
                factors.append(factor)
    return points, factors
