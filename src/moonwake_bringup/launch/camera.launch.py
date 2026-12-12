from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    d455_launch = PathJoinSubstitution([
        FindPackageShare('moonwake_bringup'), 'launch', 'd455.launch.py',
    ])
    return LaunchDescription([
        DeclareLaunchArgument(
            'source', default_value='d455', choices=['d455'],
            description='Camera input source',
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(d455_launch)),
    ])
