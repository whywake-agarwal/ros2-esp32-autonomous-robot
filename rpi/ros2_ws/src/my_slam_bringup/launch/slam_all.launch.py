from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    # -------------------------
    # RPLidar
    # -------------------------
    rplidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_node',
        name='rplidar',
        output='screen',
        parameters=[{
            'serial_port': '/dev/ttyUSB0',
            'frame_id': 'laser',
        }]
    )

    # -------------------------
    # TF: base_link -> laser
    # -------------------------
    tf_base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0','0','0','0','0','0','base_link','laser'],
        output='screen'
    )

    # -------------------------
    # TF: odom -> base_link (TEMP FAKE until encoders)
    # -------------------------
    tf_odom_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0','0','0','0','0','0','odom','base_link'],
        output='screen'
    )

    # -------------------------
    # SLAM Toolbox (IMPORTANT: lifecycle node)
    # -------------------------
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'map_frame': 'map',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'use_odometry': False,
        }],
        remappings=[
            ('scan', '/scan')
        ]
    )


    return LaunchDescription([
        rplidar_node,
        tf_base_to_laser,
        tf_odom_to_base,
        slam_toolbox
    ])
