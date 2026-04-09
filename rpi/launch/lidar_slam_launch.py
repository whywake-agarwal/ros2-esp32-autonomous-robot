"""
lidar_slam_launch.py  —  RPLidar C1 + SLAM Toolbox + ESP32 Odometry, ROS2 Jazzy
=================================================================================
Usage:
    ros2 launch lidar_slam_launch.py

Optional args:
    lidar_port:=/dev/ttyUSB0      (RPLidar serial port)
    serial_baudrate:=460800
    rviz:=true

Save map when done:
    ros2 run nav2_map_server map_saver_cli -f ~/my_map

Prerequisites:
    sudo apt install ros-jazzy-slam-toolbox ros-jazzy-rplidar-ros ros-jazzy-nav2-map-server ros-jazzy-robot-localization
    sudo usermod -aG dialout $USER   # then re-login

Before launching:
    Start micro-ROS agent in a separate terminal:
    ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB1 -b 115200
    (adjust port — RPLidar is usually ttyUSB0, ESP32 is usually ttyUSB1)
"""

import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


RVIZ_CONFIG = """\
Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.7
      Class: rviz_default_plugins/Map
      Color Scheme: map
      Enabled: true
      Name: Map
      Topic:
        Depth: 1
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /map
      Value: true
    - Class: rviz_default_plugins/LaserScan
      Enabled: true
      Name: LaserScan
      Size (m): 0.03
      Style: Flat Squares
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Best Effort
        Value: /scan
      Value: true
    - Class: rviz_default_plugins/Odometry
      Enabled: true
      Name: Odometry
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Best Effort
        Value: /odom
      Value: true
    - Class: rviz_default_plugins/TF
      Enabled: true
      Marker Scale: 0.5
      Name: TF
      Value: true
    - Class: rviz_default_plugins/RobotModel
      Enabled: false
      Name: RobotModel
      Value: true
  Enabled: true
  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: map
    Frame Rate: 30
  Name: root
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Name: Current View
      Scale: 80
      Target Frame: <Fixed Frame>
      Value: TopDownOrtho (rviz_default_plugins)
      X: 0
      Y: 0
Window Geometry:
  Height: 800
  Width: 1200
  X: 0
  Y: 0
"""


def launch_setup(context, *args, **kwargs):
    lidar_port      = LaunchConfiguration("lidar_port").perform(context)
    serial_baudrate = LaunchConfiguration("serial_baudrate").perform(context)
    open_rviz       = LaunchConfiguration("rviz").perform(context)

    rviz_cfg_file = tempfile.NamedTemporaryFile(
        mode="w", suffix=".rviz", delete=False, prefix="slam_mapping_"
    )
    rviz_cfg_file.write(RVIZ_CONFIG)
    rviz_cfg_file.flush()
    rviz_config_path = rviz_cfg_file.name

    nodes = []

    # ── RPLidar C1 ────────────────────────────────────────────────────────────
    nodes.append(Node(
        package="rplidar_ros",
        executable="rplidar_node",
        name="rplidar_node",
        parameters=[{
            "serial_port":      lidar_port,
            "serial_baudrate":  int(serial_baudrate),
            "frame_id":         "laser",
            "angle_compensate": True,
            "scan_mode":        "Standard",
        }],
        output="screen",
    ))

    # ── Static transform: base_link → laser only ──────────────────────────────
    # odom → base_link is now published DYNAMICALLY by the ESP32 via micro-ROS.
    # Only the static lidar mounting transform remains here.
    nodes.append(Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_link_to_laser",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0.1",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "base_link",
            "--child-frame-id", "laser",
        ],
        output="screen",
    ))

    # ── Robot Localization EKF (fuses /odom for smoother SLAM input) ──────────
    nodes.append(Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        parameters=[{
            "frequency":          30.0,
            "sensor_timeout":     0.1,
            "two_d_mode":         True,
            "odom_frame":         "odom",
            "base_link_frame":    "base_link",
            "world_frame":        "odom",
            "publish_tf":         True,
            "odom0":              "/odom",
            "odom0_config": [
                True,  True,  False,   # x, y, z
                False, False, True,    # roll, pitch, yaw
                True,  True,  False,   # vx, vy, vz
                False, False, True,    # vroll, vpitch, vyaw
                False, False, False,   # ax, ay, az
            ],
        }],
        output="screen",
    ))

    # ── SLAM Toolbox ──────────────────────────────────────────────────────────
    slam_params = {
        "solver_plugin":                      "solver_plugins::CeresSolver",
        "ceres_linear_solver":                "SPARSE_NORMAL_CHOLESKY",
        "ceres_preconditioner":               "SCHUR_JACOBI",
        "ceres_trust_strategy":               "LEVENBERG_MARQUARDT",
        "ceres_dogleg_type":                  "TRADITIONAL_DOGLEG",
        "ceres_loss_function":                "None",
        "odom_frame":                         "odom",
        "map_frame":                          "map",
        "base_frame":                         "base_link",
        "scan_topic":                         "/scan",
        "mode":                               "mapping",
        "debug_logging":                      False,
        "throttle_scans":                     1,
        "transform_publish_period":           0.02,
        "map_update_interval":                2.0,
        "resolution":                         0.05,
        "max_laser_range":                    8.0,
        "minimum_time_interval":              0.5,
        "transform_timeout":                  0.5,
        "tf_buffer_duration":                 30.0,
        "stack_size_to_use":                  40000000,
        "use_scan_matching":                  True,
        "use_scan_barycenter":                True,
        "minimum_travel_distance":            0.05,
        "minimum_travel_heading":             0.02,
        "scan_buffer_size":                   10,
        "scan_buffer_maximum_scan_distance":  10.0,
        "link_match_minimum_response_fine":   0.2,
        "distance_variance_penalty":          0.3,
        "angle_variance_penalty":             0.3,
        "fine_search_angle_offset":           0.00349,
        "coarse_search_angle_offset":         0.349,
        "coarse_angle_resolution":            0.0349,
        "minimum_angle_penalty":              0.9,
        "minimum_distance_penalty":           0.5,
        "use_response_expansion":             True,
        "do_loop_closing":                    True,
        "loop_search_space_dimension":        8.0,
        "loop_match_minimum_response_coarse": 0.35,
        "loop_match_maximum_variance_coarse": 3.0,
        "loop_match_minimum_response_fine":   0.55,
        "loop_match_maximum_variance_fine":   0.5,
        "correlative_scan_sensor_range":      5.0,
        "correlative_scan_step_size":         0.025,
    }

    nodes.append(Node(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        parameters=[slam_params],
        output="screen",
    ))

    # ── RViz2 ─────────────────────────────────────────────────────────────────
    if open_rviz.lower() in ("true", "1", "yes"):
        nodes.append(Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config_path],
            output="screen",
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "lidar_port", default_value="/dev/ttyUSB0",
            description="Serial port for RPLidar C1",
        ),
        DeclareLaunchArgument(
            "serial_baudrate", default_value="460800",
            description="Baud rate for RPLidar C1",
        ),
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="Launch RViz2",
        ),
        LogInfo(msg=(
            "\n"
            "==============================================================\n"
            "  Lidar SLAM mapping started (encoder + odometry mode)\n"
            "--------------------------------------------------------------\n"
            "  Make sure micro-ROS agent is running in another terminal:\n"
            "    ros2 run micro_ros_agent micro_ros_agent serial \\\n"
            "         --dev /dev/ttyUSB1 -b 115200\n"
            "\n"
            "  Drive with teleop in another terminal:\n"
            "    ros2 run teleop_twist_keyboard teleop_twist_keyboard\n"
            "\n"
            "  When done, save the map:\n"
            "    ros2 run nav2_map_server map_saver_cli -f ~/my_map\n"
            "\n"
            "  TIP: slow, deliberate movement gives much better maps.\n"
            "  TIP: revisit areas to trigger loop closure.\n"
            "=============================================================="
        )),
        OpaqueFunction(function=launch_setup),
    ])
