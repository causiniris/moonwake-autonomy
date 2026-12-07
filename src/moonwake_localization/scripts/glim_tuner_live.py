"""Read live LiDAR odometry and discover point cloud publishers through ROS 2."""

import math
import time
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu


class LiveMonitor:
    def __init__(self, source, node_name):
        self.source = source
        self.points = deque(maxlen=10000)
        self.arrivals = deque(maxlen=25)
        self.last_imu = None
        self.count = 0
        self.context = Context()
        self.node = self.executor = None
        try:
            rclpy.init(args=[], context=self.context, signal_handler_options=SignalHandlerOptions.NO)
            self.node = rclpy.create_node(f"{node_name}_monitor", context=self.context,
                                          enable_rosout=False, start_parameter_services=False)
            self.node.create_subscription(Odometry, f"/{node_name}/lidar_odom_corrected",
                                          self.on_odometry, qos_profile_sensor_data)
            if source.imu_topic:
                self.node.create_subscription(Imu, source.imu_topic, self.on_imu, qos_profile_sensor_data)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
        except Exception:
            self.close()
            raise

    def on_odometry(self, msg):
        position = msg.pose.pose.position
        point = position.x, position.y, position.z
        if all(map(math.isfinite, point)):
            self.points.append(point)
            self.arrivals.append(time.monotonic())
            self.count += 1

    def poll(self):
        for _ in range(8 if self.source.imu_topic else 1):
            self.executor.spin_once(timeout_sec=0)

    def on_imu(self, _msg):
        self.last_imu = time.monotonic()

    def input_status(self, topic, msg_type, reliability, label):
        publishers = [
            endpoint for endpoint in self.node.get_publishers_info_by_topic(topic)
            if endpoint.topic_type == msg_type
        ]
        if not publishers:
            return f"等待 {topic} 的{label}发布者。请检查驱动和 ROS_DOMAIN_ID。"
        if reliability == "reliable" and all(
                endpoint.qos_profile.reliability == QoSReliabilityPolicy.BEST_EFFORT for endpoint in publishers):
            return f"{topic} 发布者提供 Best effort。将{label} QoS 改为 Best effort 后应用并重启。"
        return ""

    def status(self):
        source = self.source
        issues = [self.input_status(source.topic, "sensor_msgs/msg/PointCloud2", source.reliability, "点云")]
        now = time.monotonic()
        if source.imu_topic:
            imu_issue = self.input_status(source.imu_topic, "sensor_msgs/msg/Imu", source.imu_reliability, "IMU")
            if not imu_issue:
                if self.last_imu is None:
                    imu_issue = f"已发现 {source.imu_topic}，等待 IMU 数据。"
                elif now - self.last_imu > 2:
                    imu_issue = f"{source.imu_topic} 已有 {now - self.last_imu:.1f} 秒无新数据。"
            issues.append(imu_issue)
        if any(issues):
            return "  ·  ".join(filter(None, issues))
        imu = f"  ·  {source.imu_topic} 正在接收" if source.imu_topic else ""
        if not self.arrivals:
            return f"已发现 {source.topic} 的点云发布者，等待 GLIM 输出雷达位姿。{imu}"
        age = now - self.arrivals[-1]
        if age > 2:
            return f"{source.topic}  ·  已收到 {self.count:,} 个位姿  ·  {age:.1f} 秒未收到新位姿{imu}"
        interval = self.arrivals[-1] - self.arrivals[0]
        rate = f"  ·  {(len(self.arrivals) - 1) / interval:.1f} Hz" if interval else ""
        return f"{source.topic}  ·  已收到 {self.count:,} 个位姿{rate}{imu}"

    def close(self):
        if self.executor is not None:
            self.executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        if self.context.ok():
            self.context.shutdown()
