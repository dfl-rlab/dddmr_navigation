import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _get_target_topic_from_config(config_path: str) -> str:
    try:
        with open(config_path, 'r', encoding='utf-8') as f:
            cfg = yaml.safe_load(f) or {}
        params = cfg.get('mcl_ip', {}).get('ros__parameters', {})
        lidars = params.get('lidars', [])
        if lidars:
            first_lidar = lidars[0]
            topic = params.get(first_lidar, {}).get('topic', '')
            if topic:
                return topic
    except Exception:
        pass
    return '/dome_lidar/points'


def _inspect_bag_point_cloud(bag_path: str, preferred_topic: str = '/dome_lidar/points'):
    """Return (topic_name, frame_id) for the bag's PointCloud2 stream, or ('', '')."""
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import PointCloud2

        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=bag_path),
            rosbag2_py.ConverterOptions('', ''),
        )
        pc_topics = [
            t.name for t in reader.get_all_topics_and_types()
            if t.type == 'sensor_msgs/msg/PointCloud2'
        ]
        if not pc_topics:
            return '', ''

        selected_topic = preferred_topic if preferred_topic in pc_topics else pc_topics[0]
        reader.set_filter(rosbag2_py.StorageFilter(topics=[selected_topic]))
        frame_id = ''
        if reader.has_next():
            _, data, _ = reader.read_next()
            msg = deserialize_message(data, PointCloud2)
            frame_id = msg.header.frame_id
        return selected_topic, frame_id
    except Exception:
        return '', ''


def _build_bag_and_tf_actions(context, *args, **kwargs):
    bag_path = LaunchConfiguration('bag_path').perform(context).strip()
    bag_topic_arg = LaunchConfiguration('bag_topic').perform(context).strip()
    config_path = LaunchConfiguration('config_file').perform(context).strip()
    base_frame = LaunchConfiguration('base_frame').perform(context).strip()
    sensor_frame_arg = LaunchConfiguration('sensor_frame').perform(context).strip()
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() in ('true', '1', 'yes')

    target_topic = _get_target_topic_from_config(config_path)
    detected_topic, detected_frame = ('', '')
    if bag_path:
        preferred = bag_topic_arg if bag_topic_arg else target_topic
        detected_topic, detected_frame = _inspect_bag_point_cloud(bag_path, preferred_topic=preferred)

    source_topic = bag_topic_arg if bag_topic_arg else detected_topic
    if sensor_frame_arg and sensor_frame_arg.lower() != 'auto':
        resolved_sensor_frame = sensor_frame_arg
    elif detected_frame:
        resolved_sensor_frame = detected_frame
    else:
        resolved_sensor_frame = 'dome_lidar'

    actions = [
        LogInfo(
            msg=(
                f'[mcl_feature_trt_bag_debug] Static TF: {base_frame} -> {resolved_sensor_frame} '
                f'(x=0.0, y=0.0, z=1.69, yaw=0.0, pitch=1.5707, roll=0.0)'
            )
        ),
        # Static TF from base_frame -> sensor_frame (x=0.0, y=0.0, z=1.69, yaw=0.0, pitch=1.5707, roll=0.0)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='sensor2baselink',
            arguments=[
                '--x', '0.0',
                '--y', '0.0',
                '--z', '1.69',
                '--roll', '0.0',
                '--pitch', '1.5707',
                '--yaw', '0.0',
                '--frame-id', base_frame,
                '--child-frame-id', resolved_sensor_frame,
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ]

    if not bag_path:
        return actions

    bag_rate = LaunchConfiguration('bag_rate').perform(context).strip()
    bag_loop = LaunchConfiguration('bag_loop').perform(context).strip().lower() in ('true', '1', 'yes')
    bag_delay = float(LaunchConfiguration('bag_start_delay').perform(context).strip())

    cmd = ['ros2', 'bag', 'play', bag_path, '--clock', '--rate', bag_rate]
    if bag_loop:
        cmd.append('--loop')
    if source_topic and source_topic != target_topic:
        cmd.extend(['--remap', f'{source_topic}:={target_topic}'])
        actions.append(
            LogInfo(msg=f'[mcl_feature_trt_bag_debug] Remapping bag topic: {source_topic} -> {target_topic}')
        )

    actions.append(
        TimerAction(
            period=bag_delay,
            actions=[ExecuteProcess(cmd=cmd, output='screen')],
        )
    )
    return actions


def generate_launch_description():
    lego_loam_share = get_package_share_directory('lego_loam_bor')
    default_config = os.path.join(lego_loam_share, 'config', 'mcl_dome_lidar_trt_debug_config.yaml')
    default_rviz = os.path.join(lego_loam_share, 'rviz', 'lego_loam_airy.rviz')

    bag_path_arg = DeclareLaunchArgument(
        'bag_path',
        default_value='',
        description='Path to ROS 2 bag directory containing a PointCloud2 topic (leave empty to play manually).',
    )
    bag_topic_arg = DeclareLaunchArgument(
        'bag_topic',
        default_value='',
        description='PointCloud2 topic inside the bag (leave empty to auto-detect and remap to mcl_ip topic).',
    )
    bag_rate_arg = DeclareLaunchArgument(
        'bag_rate',
        default_value='1.0',
        description='Playback rate for ros2 bag play (e.g. 0.5 for slower TRT debugging).',
    )
    bag_loop_arg = DeclareLaunchArgument(
        'bag_loop',
        default_value='true',
        description='Loop the ros2 bag during debugging.',
    )
    bag_start_delay_arg = DeclareLaunchArgument(
        'bag_start_delay',
        default_value='2.0',
        description='Seconds to wait before starting ros2 bag play so TRT engine & TF initialize first.',
    )
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='YAML config file for mcl_ip and mcl_fa.',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use /clock from ros2 bag play.',
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 for visualizing /projected_image and /objects_excluding_cloud.',
    )
    base_frame_arg = DeclareLaunchArgument(
        'base_frame',
        default_value='base_link',
        description='Robot base frame (must match mcl_ip laser.odom_child_frame).',
    )
    sensor_frame_arg = DeclareLaunchArgument(
        'sensor_frame',
        default_value='auto',
        description='LiDAR sensor frame_id ("auto" reads frame_id from bag, falling back to "dome_lidar").',
    )

    config_file = LaunchConfiguration('config_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')

    # Note: do NOT set name= here so mcl_ip and mcl_fa keep their own node names inside mcl_feature
    mcl_feature_node = Node(
        package='lego_loam_bor',
        executable='mcl_feature',
        output='screen',
        parameters=[config_file],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', default_rviz],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        bag_path_arg,
        bag_topic_arg,
        bag_rate_arg,
        bag_loop_arg,
        bag_start_delay_arg,
        config_file_arg,
        use_sim_time_arg,
        use_rviz_arg,
        base_frame_arg,
        sensor_frame_arg,
        mcl_feature_node,
        rviz_node,
        OpaqueFunction(function=_build_bag_and_tf_actions),
    ])
