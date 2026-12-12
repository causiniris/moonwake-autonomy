from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_video(context):
    video_path = LaunchConfiguration('video_path').perform(context)
    if not video_path or not Path(video_path).is_file():
        raise RuntimeError('source:=video requires video_path:=<existing video file>')

    return [Node(
        package='moonwake_camera',
        executable='video_publisher',
        namespace='sensors/camera',
        name='video_publisher',
        output='screen',
        parameters=[{
            'video_path': ParameterValue(video_path, value_type=str),
            'loop': ParameterValue(LaunchConfiguration('video_loop'), value_type=bool),
            'fps': ParameterValue(LaunchConfiguration('video_fps'), value_type=float),
        }],
    )]


def generate_launch_description():
    bringup_share = FindPackageShare('moonwake_bringup')
    d455_config = PathJoinSubstitution([bringup_share, 'config', 'd455.yaml'])
    d455_launch = PathJoinSubstitution([bringup_share, 'launch', 'd455.launch.py'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'source', default_value='d455', choices=['d455', 'video'],
            description='RGB-D from a live D455 or RGB from a local video file',
        ),
        DeclareLaunchArgument(
            'video_path', default_value='', description='Local video file for source:=video',
        ),
        DeclareLaunchArgument(
            'video_loop', default_value='false', choices=['true', 'false'],
            description='Repeat the video at end of file',
        ),
        DeclareLaunchArgument(
            'video_fps', default_value='0.0',
            description='Video playback rate in frames per second (0 uses the file rate)',
        ),
        DeclareLaunchArgument(
            'config_file', default_value=d455_config,
            description='ROS 2 parameter YAML for /sensors/d455',
        ),
        DeclareLaunchArgument(
            'serial_no', default_value='', description='Optional D455 serial number',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(d455_launch),
            condition=LaunchConfigurationEquals('source', 'd455'),
            launch_arguments={
                'config_file': LaunchConfiguration('config_file'),
                'serial_no': LaunchConfiguration('serial_no'),
            }.items(),
        ),
        OpaqueFunction(function=launch_video, condition=LaunchConfigurationEquals('source', 'video')),
    ])
