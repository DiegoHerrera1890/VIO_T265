from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    odom_input_topic = LaunchConfiguration('odom_input_topic')
    odom_throttled_topic = LaunchConfiguration('odom_throttled_topic')
    odom_rate_hz = LaunchConfiguration('odom_rate_hz')

    realsense_launch = PathJoinSubstitution([
        FindPackageShare('realsense2_camera'),
        'launch',
        'rs_launch.py',
    ])

    return LaunchDescription([
        DeclareLaunchArgument('odom_input_topic',
                              default_value='/camera/odom/sample'),
        DeclareLaunchArgument('odom_throttled_topic',
                              default_value='/camera/odom/sample_throttled'),
        DeclareLaunchArgument('odom_rate_hz', default_value='25.0'),

        # base_link -> camera_pose_frame (T265 mounting offset)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_baseLink_cameraPose',
            arguments=['0.10', '0.01', '-0.032', '0', '0', '0',
                       'base_link', 'camera_pose_frame'],
        ),

        # odom -> camera_odom_frame (identity)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_odom_cameraOdom',
            arguments=['0', '0', '0', '0', '0', '0',
                       'odom', 'camera_odom_frame'],
        ),

        # Throttle T265 odometry from ~200 Hz down to ~25 Hz for PX4.
        Node(
            package='topic_tools',
            executable='throttle',
            name='odom_throttler',
            arguments=['messages', odom_input_topic, odom_rate_hz,
                       odom_throttled_topic],
        ),

        # RealSense T265 driver
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(realsense_launch),
            launch_arguments={
                'device_type': 't265',
                'enable_fisheye1': 'true',
                'enable_fisheye2': 'true',
                'enable_gyro': 'false',
                'enable_accel': 'false',
                'publish_odom_tf': 'false',
            }.items(),
        ),

        # VIO -> PX4 bridge (publishes /fmu/in/vehicle_visual_odometry)
        Node(
            package='px4_realsense_bridge',
            executable='px4_realsense_bridge_node',
            name='px4_realsense_bridge',
            output='screen',
        ),
    ])
