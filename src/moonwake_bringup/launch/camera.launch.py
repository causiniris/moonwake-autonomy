from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def prepareInputs(context):
    # 启动前只检查当前输入源使用的文件，统一解析相对路径和话题名
    args = context.launch_configurations
    source = args['source']
    if source == 'external' and not args['model_path']:
        raise RuntimeError('订阅外部图像时请指定 model_path')

    args['image_topic'] = '/' + args['image_topic'].lstrip('/')
    args['enable_detection'] = 'true' if args['model_path'] else 'false'
    files = ['model_path'] if args['model_path'] else []
    if source in ('image', 'video'):
        files.append(source + '_path')
    for key in files:
        path = Path(args[key]).expanduser()
        if not path.is_file():
            raise RuntimeError(f'请为 {key} 指定有效文件，当前路径为 {path}')
        args[key] = str(path.resolve())


def parameter(name, value_type):
    # 将命令行传入的字符串转换成节点声明的参数类型
    return ParameterValue(LaunchConfiguration(name), value_type=value_type)


def generate_launch_description():
    bringup = FindPackageShare('moonwake_bringup')
    image_topic = LaunchConfiguration('image_topic')

    return LaunchDescription([
        # -------- 公共参数 --------
        DeclareLaunchArgument(
            'source', default_value='d455', choices=['d455', 'image', 'video', 'external'],
            description='选择 D455、图片、视频或外部 ROS 图像话题'),
        DeclareLaunchArgument('image_topic', default_value='/sensors/camera/image_raw'),
        DeclareLaunchArgument('detections_topic', default_value='/perception/buoy_detections'),
        DeclareLaunchArgument('model_path', default_value='', description='留空时仅采集图像'),

        # -------- 相机与文件播放参数 --------
        DeclareLaunchArgument('config_file', default_value=PathJoinSubstitution(
            [bringup, 'config', 'd455.yaml'])),
        DeclareLaunchArgument('serial_no', default_value=''),
        DeclareLaunchArgument('image_path', default_value=''),
        DeclareLaunchArgument('image_fps', default_value='1.0'),  # 每秒重复发布图片的次数
        DeclareLaunchArgument('video_path', default_value=''),
        DeclareLaunchArgument('video_fps', default_value='0.0'),  # 0 表示使用视频原帧率
        DeclareLaunchArgument('video_loop', default_value='false', choices=['true', 'false']),

        # -------- 浮漂检测与传统视觉过滤参数 --------
        DeclareLaunchArgument('confidence_threshold', default_value='0.25'),  # 最低置信度
        DeclareLaunchArgument('iou_threshold', default_value='0.45'),  # 同类框 NMS 阈值
        DeclareLaunchArgument('enable_filter', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('green_min_ratio', default_value='0.15'),  # 最大绿色连通域最低占比
        DeclareLaunchArgument('white_min_ratio', default_value='0.35'),  # 最大白色连通域最低占比
        DeclareLaunchArgument('max_aspect_ratio', default_value='2.5'),  # 检测框宽高比上限

        # -------- 调试图像与显示开关 --------
        DeclareLaunchArgument('publish_debug', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('publish_mask', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('show_rejected', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('show_fps_overlay', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_rqt', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=prepareInputs),

        # -------- RealSense D455 驱动 --------
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [bringup, 'launch', 'd455.launch.py'])),
            condition=LaunchConfigurationEquals('source', 'd455'),
            launch_arguments={
                'config_file': LaunchConfiguration('config_file'),
                'serial_no': LaunchConfiguration('serial_no'),
                'image_topic': image_topic,
            }.items(),
        ),

        # -------- 图片发布节点 --------
        Node(
            condition=LaunchConfigurationEquals('source', 'image'),
            package='moonwake_camera',
            executable='video_publisher',
            name='camera_node',
            namespace='sensors/camera',
            output='screen',
            parameters=[{
                'image_path': parameter('image_path', str),
                'fps': parameter('image_fps', float),
                'frame_id': 'image_color_optical_frame',
                'wait_for_subscriber': parameter('enable_detection', bool),
            }],
            remappings=[('image_raw', image_topic)],
        ),

        # -------- 视频发布节点 --------
        Node(
            condition=LaunchConfigurationEquals('source', 'video'),
            package='moonwake_camera',
            executable='video_publisher',
            name='camera_node',
            namespace='sensors/camera',
            output='screen',
            parameters=[{
                'video_path': parameter('video_path', str),
                'fps': parameter('video_fps', float),
                'loop': parameter('video_loop', bool),
                'frame_id': 'video_color_optical_frame',
                'wait_for_subscriber': parameter('enable_detection', bool),
            }],
            remappings=[('image_raw', image_topic)],
        ),

        # -------- 浮漂检测节点，外部话题模式下只启动此节点 --------
        Node(
            condition=IfCondition(LaunchConfiguration('enable_detection')),
            package='moonwake_perception',
            executable='buoy_detector_node',
            name='buoy_detector',
            namespace='perception',
            output='screen',
            on_exit=Shutdown(reason='浮漂检测节点退出'),
            parameters=[{
                'model_path': parameter('model_path', str),
                'confidence_threshold': parameter('confidence_threshold', float),
                'iou_threshold': parameter('iou_threshold', float),
                'enable_filter': parameter('enable_filter', bool),
                'green_min_ratio': parameter('green_min_ratio', float),
                'white_min_ratio': parameter('white_min_ratio', float),
                'max_aspect_ratio': parameter('max_aspect_ratio', float),
                'publish_debug': parameter('publish_debug', bool),  # 绘制检测框、类别和置信度
                'publish_mask': parameter('publish_mask', bool),    # 分别发布绿、白浮漂掩膜
                'show_rejected': parameter('show_rejected', bool),  # 红框标出被过滤的目标
                'show_fps_overlay': parameter('show_fps_overlay', bool),  # 帧率
            }],
            remappings=[
                ('image_raw', image_topic),
                ('detections', LaunchConfiguration('detections_topic')),
            ],
        ),

        # -------- 可选图像查看器，在下拉菜单选择原图、检测图或掩膜 --------
        Node(
            condition=IfCondition(LaunchConfiguration('use_rqt')),
            package='rqt_image_view',
            executable='rqt_image_view',
            name='rqt_image_view',
            output='screen',
        ),
    ])
