from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare('moonwake_bringup'), 'config', 'd455.yaml']
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=default_config,
            description='D455 驱动参数文件',
        ),
        DeclareLaunchArgument(
            'serial_no', default_value='',
            description='多台相机时指定 D455 序列号',
        ),
        DeclareLaunchArgument('image_topic', default_value='/sensors/camera/image_raw'),
        # -------- RealSense D455 驱动节点 --------
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            namespace='sensors',
            name='d455',
            output='screen',
            parameters=[
                LaunchConfiguration('config_file'),
                {'serial_no': ParameterValue(LaunchConfiguration('serial_no'), value_type=str)},
            ],
            # 将驱动的私有话题映射到统一的相机接口
            remappings=[
                ('~/color/image_raw', LaunchConfiguration('image_topic')),
                ('~/aligned_depth_to_color/image_raw', 'camera/aligned_depth/image_raw'),
                ('~/color/camera_info', 'camera/camera_info'),
            ],
        ),
    ])
