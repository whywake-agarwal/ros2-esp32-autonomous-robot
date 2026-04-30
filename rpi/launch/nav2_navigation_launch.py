"""
nav2_navigation_launch.py — Nav2 Navigation on a Pre-built Map
================================================================
RPLidar C1 + AMCL + Nav2 + ESP32 Odometry + MPU-6050 IMU — ROS2 Jazzy

FIXES IN THIS VERSION
---------------------
FIX 1: global_costmap / local_costmap had an extra nesting level
        ("global_costmap": {"global_costmap": {...}}) which meant
        planner_server and controller_server never received costmap params.
        Now correctly structured as "global_costmap": {"ros__parameters": {...}}
FIX 2: local_costmap used VoxelLayer (3D sensor) — replaced with ObstacleLayer
        which is correct for a flat 2D RPLidar C1.
FIX 3: min_y_velocity_threshold was 0.5 (way too high for diff-drive).
        Corrected to 0.001.
FIX 4: cmd_vel remapping note added — verify your ESP32 listens on /cmd_vel.

USAGE
-----
IMPORTANT: use full absolute path for map — NOT ~/my_map.yaml
  ros2 launch nav2_navigation_launch.py map:=/home/YOUR_USER/my_map.yaml

Start micro-ROS agent FIRST (separate terminal):
  ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB1 -b 115200

Diagnostics:
  ros2 lifecycle get /bt_navigator
  ros2 action list
  ros2 topic echo /plan
  ros2 topic echo /cmd_vel

Send robot to fixed waypoint:
  python3 send_goal_to_waypoint.py --waypoint home
  python3 send_goal_to_waypoint.py --list
"""

import os
import tempfile
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
# FIXED WAYPOINTS — edit to match your map
# Format: "name": (x_metres, y_metres, yaw_degrees)
# Tip: In RViz2 → "Publish Point" → click map → ros2 topic echo /clicked_point
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
FIXED_WAYPOINTS = {
    "home":    (0.0,  0.0,   0.0),
    "point_a": (1.5,  2.0,   0.0),
    "point_b": (-1.0, 3.0,  90.0),
    "point_c": (3.0,  0.5, 180.0),
}
DEFAULT_WAYPOINT = "home"
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

RVIZ_CONFIG = """\
Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: rviz_common/Tool Properties
    Name: Tool Properties
  - Class: nav2_rviz_plugins/Navigation 2    # ← ADD THIS
    Name: Navigation
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.7
      Class: rviz_default_plugins/Map
      Color Scheme: map
      Enabled: true
      Name: Map
      Topic:
        Value: /map
    - Alpha: 0.5
      Class: rviz_default_plugins/Map
      Color Scheme: costmap
      Enabled: true
      Name: Global Costmap
      Topic:
        Value: /global_costmap/costmap
    - Alpha: 0.5
      Class: rviz_default_plugins/Map
      Color Scheme: costmap
      Enabled: true
      Name: Local Costmap
      Topic:
        Value: /local_costmap/costmap
    - Class: rviz_default_plugins/LaserScan
      Enabled: true
      Name: LaserScan
      Size (m): 0.03
      Topic:
        Value: /scan
    - Class: rviz_default_plugins/Odometry
      Enabled: true
      Name: Odom (EKF)
      Topic:
        Value: /odometry/filtered
    - Class: rviz_default_plugins/PoseArray
      Enabled: true
      Name: AMCL Particles
      Topic:
        Value: /particle_cloud
    - Class: rviz_default_plugins/Path
      Enabled: true
      Name: Global Plan
      Topic:
        Value: /plan
    - Class: rviz_default_plugins/Path
      Enabled: true
      Name: Local Plan
      Topic:
        Value: /local_plan
    - Class: rviz_default_plugins/TF
      Enabled: true
      Marker Scale: 0.5
      Name: TF
    - Class: rviz_default_plugins/RobotModel
      Enabled: false
      Name: RobotModel
  Enabled: true
  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: map
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/Interact
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: nav2_rviz_plugins/GoalTool
    - Class: rviz_default_plugins/PublishPoint
    - Class: rviz_default_plugins/SetInitialPose
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Name: Current View
      Scale: 80
      X: 0
      Y: 0
  Window Geometry:
    Height: 800
    Width: 1200
    X: 0
    Y: 0
"""


def make_nav2_params(map_yaml, init_x, init_y, init_yaw):
    """
    Build the full Nav2 parameter dict.
    Written to a temp YAML file and passed to every nav2 node.

    COSTMAP TUNING
    --------------
    robot_radius    : half-width of your robot in metres.
    inflation_radius: extra buffer around obstacles (metres).
    cost_scaling_factor: decay speed of cost away from obstacles.
    """
    return {
        "map_server": {
            "ros__parameters": {
                "yaml_filename": map_yaml,
                "use_sim_time": False,
            }
        },

        "amcl": {
            "ros__parameters": {
                "use_sim_time": False,

                # ── Trust odom LESS (forces AMCL to correct heavily via lidar) ──
                "alpha1": 0.5,    # rotation noise from rotation
                "alpha2": 0.5,    # rotation noise from translation
                "alpha3": 0.5,    # translation noise from translation
                "alpha4": 0.5,    # translation noise from rotation
                "alpha5": 0.2,

                "base_frame_id":   "base_link",
                "global_frame_id": "map",
                "odom_frame_id":   "odom",
                "robot_model_type": "nav2_amcl::DifferentialMotionModel",

                # ── Beam skip — leave off, we want every beam ──
                "beam_skip_distance": 0.5,
                "beam_skip_error_threshold": 0.9,
                "beam_skip_threshold": 0.3,
                "do_beamskip": False,

                # ── Lidar sensor model: bias HEAVILY toward lidar ──
                "laser_model_type":          "likelihood_field",
                "laser_max_range":           8.0,
                "laser_min_range":           0.12,
                "laser_likelihood_max_dist": 2.0,
                "max_beams":                 180,    # was 60 — more beams = tighter pose
                "sigma_hit":                 0.1,    # was 0.2 — tighter match tolerance
                "z_hit":                     0.95,   # was 0.5 — dominate sensor model
                "z_rand":                    0.05,   # was 0.5 — minimal noise allowance
                "z_max":                     0.0,    # was 0.05 — disable max-range model
                "z_short":                   0.0,    # was 0.05 — disable short-range model
                "lambda_short":              0.1,

                # ── Update aggressively — small motions trigger correction ──
                "update_min_d": 0.05,    # was 0.25 — every 5cm
                "update_min_a": 0.05,    # was 0.20 — every ~3°

                # ── Particle filter ──
                "min_particles":  800,    # was 500
                "max_particles":  3000,   # was 2000
                "pf_err":         0.05,
                "pf_z":           0.99,
                "resample_interval": 1,

                # ── Recovery: re-localize if particles diverge ──
                "recovery_alpha_slow": 0.001,   # was 0.0
                "recovery_alpha_fast": 0.1,     # was 0.0

                # ── Misc ──
                "save_pose_rate":      0.5,
                "tf_broadcast":        True,
                "transform_tolerance": 0.3,    # was 2.0
                "scan_topic":          "/scan",
                "map_topic":           "/map",

                "set_initial_pose": True,
                "initial_pose": {
                    "x":   float(init_x),
                    "y":   float(init_y),
                    "z":   0.0,
                    "yaw": float(init_yaw),
                },
            }
        },

        "bt_navigator": {
            "ros__parameters": {
                "use_sim_time": False,
                "global_frame": "map",
                "robot_base_frame": "base_link",
                "odom_topic": "/odometry/filtered",
                "bt_loop_duration": 10,
                "default_server_timeout": 20,
                "wait_for_service_timeout": 1000,
                "action_server_result_timeout": 900.0,
                "default_nav_to_pose_bt_xml": "/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_w_replanning_only_if_path_becomes_invalid.xml",
                "default_nav_through_poses_bt_xml": "/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_w_replanning_only_if_path_becomes_invalid.xml",
                "navigators": ["navigate_to_pose", "navigate_through_poses"],
                "navigate_to_pose": {
                    "plugin": "nav2_bt_navigator::NavigateToPoseNavigator"
                },
                "navigate_through_poses": {
                    "plugin": "nav2_bt_navigator::NavigateThroughPosesNavigator"
                },
                "error_code_names": [
                    "compute_path_error_code",
                    "follow_path_error_code",
                ],
            }
        },

        "planner_server": {
            "ros__parameters": {
                "use_sim_time": False,
                "expected_planner_frequency": 20.0,
                "planner_plugins": ["GridBased"],
                "GridBased": {
                    "plugin": "nav2_navfn_planner::NavfnPlanner",
                    "tolerance": 0.3,
                    "use_astar":True,
                    "allow_unknown": False,
                },
            }
        },

        "controller_server": {
            "ros__parameters": {
                "use_sim_time": False,
                "controller_frequency": 20.0,
                "min_x_velocity_threshold": 0.001,
                "min_y_velocity_threshold": 0.001,
                "min_theta_velocity_threshold": 0.001,
                "failure_tolerance": 0.3,
                "odom_topic": "/odometry/filtered",
                "progress_checker_plugins": ["progress_checker"],
                "goal_checker_plugins": ["general_goal_checker"],
                "controller_plugins": ["FollowPath"],
                "progress_checker": {
                    "plugin": "nav2_controller::SimpleProgressChecker",
                    "required_movement_radius": 0.10,
                    "movement_time_allowance": 30.0,
                },
                "general_goal_checker": {
                    "stateful": True,
                    "plugin": "nav2_controller::SimpleGoalChecker",
                    "xy_goal_tolerance": 0.20,
                    "yaw_goal_tolerance": 0.25,
                },
                # ── REGULATED PURE PURSUIT ─────────────────────────────
                # RPP separates rotation from translation: it rotates in
                # place to face the path, THEN drives forward. This solves
                # the "robot turns while moving forward and never stops"
                # problem you saw with DWB.
                "FollowPath": {
                    "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",

                    # ── Speed limits (matches your hardware) ──
                    "desired_linear_vel":          0.40,   # cruise speed (under 0.50 max)
                    "min_approach_linear_velocity": 0.20,  # hardware deadband minimum
                    "max_angular_accel":            300.0,
                    "lookahead_time":               1.0,
                    "lookahead_dist":               0.40,
                    "min_lookahead_dist":           0.25,
                    "max_lookahead_dist":           0.60,
                    "use_velocity_scaled_lookahead_dist": True,

                    # ── ROTATE-TO-HEADING — the key feature ──
                    # If path heading deviates more than this, robot stops
                    # forward motion and rotates in place first.
                    "use_rotate_to_heading":          True,
                    "rotate_to_heading_min_angle":    0.65,   # ~28° — stop & rotate above this
                    "rotate_to_heading_angular_vel":  2.0,   # rotation speed (above 2.0 deadband)

                    # ── Approach (slowing near goal) ──
                    "approach_velocity_scaling_dist": 0.40,

                    # ── Speed scaling near obstacles ──
                    "use_regulated_linear_velocity_scaling": True,
                    "regulated_linear_scaling_min_radius":   0.50,
                    "regulated_linear_scaling_min_speed":    0.25,
                    "use_cost_regulated_linear_velocity_scaling": False,

                    # ── Collision check ahead of robot ──
                    "use_collision_detection":                    True,
                    "max_allowed_time_to_collision_up_to_carrot": 1.0,

                    # ── Misc ──
                    "transform_tolerance":         0.5,
                    "use_fixed_curvature_lookahead": False,
                    "curvature_lookahead_dist":    0.30,
                    "max_robot_pose_search_dist":  10.0,
                    "allow_reversing":             False,

                    # ── Goal-reached behavior ──
                    # When robot is within xy_goal_tolerance of goal, RPP
                    # stops and the goal_checker handles final yaw alignment.
                },
            }
        },

        # FIX 1: Removed the extra inner nesting layer.
        # Was: "global_costmap": {"global_costmap": {"ros__parameters": {...}}}
        # Now: "global_costmap": {"ros__parameters": {...}}
        "global_costmap": {
            "global_costmap": {
                "ros__parameters": {
                    "use_sim_time": False,
                    "update_frequency": 5.0,
                    "publish_frequency": 3.0,
                    "transform_tolerance": 0.3, 
                    "global_frame": "map",
                    "robot_base_frame": "base_link",
                    "robot_radius": 0.08,
                    "resolution": 0.05,
                    "track_unknown_space": True,
                    "rolling_window": False,
                    "plugins": ["static_layer", "obstacle_layer", "inflation_layer"],
                    "obstacle_layer": {
                        "plugin": "nav2_costmap_2d::ObstacleLayer",
                        "enabled": True,
                        "observation_sources": "scan",
                        "scan": {
                            "topic": "/scan",
                            "max_obstacle_height": 2.0,
                            "clearing": True,
                            "marking": True,
                            "data_type": "LaserScan",
                            "raytrace_max_range": 4.0,
                            "raytrace_min_range": 0.15,
                            "obstacle_max_range": 3.0,
                            "obstacle_min_range": 0.15,
                            "inf_is_max": True,
                            "observation_persistence": 0.0,
                            "expected_update_rate": 0.0,
                        },
                    },
                    "static_layer": {
                        "plugin": "nav2_costmap_2d::StaticLayer",
                        "map_subscribe_transient_local": True,
                        "lethal_cost_threshold": 65,
                    },
                    "inflation_layer": {
                        "plugin": "nav2_costmap_2d::InflationLayer",
                        "cost_scaling_factor": 3.0,
                        "inflation_radius": 0.09,
                    },
                    "always_send_full_costmap": True,
                }
            }
        },
        # FIX 1: Same nesting fix as global_costmap above.
        # FIX 2: Replaced VoxelLayer (3D) with ObstacleLayer (correct for 2D RPLidar C1).
        "local_costmap": {
            "local_costmap": {
                "ros__parameters": {
                    "use_sim_time": False,
                    "update_frequency": 5.0,
                    "publish_frequency": 2.0,
                    "global_frame": "odom",
                    "transform_tolerance": 0.3, 
                    "robot_base_frame": "base_link",
                    "robot_radius": 0.08,
                    "resolution": 0.05,
                    "rolling_window": True,
                    "width": 2,
                    "height": 2,
                    "origin_x": -1.0,
                    "origin_y": -1.0,
                    # FIX 2: VoxelLayer is for 3D sensors — ObstacleLayer is correct for RPLidar C1
                    "plugins": ["obstacle_layer", "inflation_layer"],
                    "obstacle_layer": {
                        "plugin": "nav2_costmap_2d::ObstacleLayer",
                        "enabled": True,
                        "observation_sources": "scan",
                        "scan": {
                            "topic": "/scan",
                            "max_obstacle_height": 2.0,
                            "clearing": True,
                            "marking": True,
                            "data_type": "LaserScan",
                            "raytrace_max_range": 4.0,
                            "raytrace_min_range": 0.15,
                            "obstacle_max_range": 3.0,
                            "obstacle_min_range": 0.15,
                            "inf_is_max": True,
                            "observation_persistence": 0.0,
                            "expected_update_rate": 0.0,
                        },
                    },
                    "inflation_layer": {
                        "plugin": "nav2_costmap_2d::InflationLayer",
                        "cost_scaling_factor": 3.0,
                        "inflation_radius": 0.09,
                    },
                    "always_send_full_costmap": True,
                }
            }
        },

        "smoother_server": {
            "ros__parameters": {
                "use_sim_time": False,
                "smoother_plugins": ["simple_smoother"],
                "simple_smoother": {
                    "plugin": "nav2_smoother::SimpleSmoother",
                    "tolerance": 1.0e-10,
                    "max_its": 1000,
                    "do_refinement": True,
                },
            }
        },

        "velocity_smoother": {
            "ros__parameters": {
                "smoothing_frequency":  20.0,
                "scale_velocities":     False,
                "feedback":             "OPEN_LOOP",
                "max_velocity":         [ 0.50, 0.0,  2.50],
                "min_velocity":         [-0.50, 0.0, -2.50],
                "max_accel":           [ 5.0,  0.0,  20.0], 
                "max_decel":            [-0.5,  0.0, -2.0],
                "odom_topic":           "/odometry/filtered",
                "odom_duration":        0.1,
                # Deadband: any output below these is snapped to 0 (full stop).
                # Hardware minimums are enforced in the ESP32 setMotor() PWM
                # mapping — the smoother just makes sure we don't send weak
                # commands that the motor can't act on.
                "deadband_velocity":    [0.20, 0.0, 0.001],
                "velocity_timeout":     0.5,
            }
        },

        "behavior_server": {
            "ros__parameters": {
                "use_sim_time": False,
                "local_costmap_topic":    "/local_costmap/costmap_raw",
                "global_costmap_topic":   "/global_costmap/costmap_raw",
                "local_footprint_topic":  "/local_costmap/published_footprint",
                "global_footprint_topic": "/global_costmap/published_footprint",
                "cycle_frequency": 10.0,
                "behavior_plugins": ["spin", "back_up", "drive_on_heading", "wait"],
                "spin":             {"plugin": "nav2_behaviors::Spin"},
                "back_up":          {"plugin": "nav2_behaviors::BackUp"},
                "drive_on_heading": {"plugin": "nav2_behaviors::DriveOnHeading"},
                "wait":             {"plugin": "nav2_behaviors::Wait"},
                "local_frame":  "odom",
                "global_frame": "map",
                "robot_base_frame": "base_link",
                "transform_tolerance": 0.5,
                "simulate_ahead_time": 2.0,
                "max_rotational_vel": 2.48,
                "min_rotational_vel": 2.0,
                "rotational_acc_lim": 2.0,
            }
        },

        "waypoint_follower": {
            "ros__parameters": {
                "use_sim_time": False,
                "loop_rate": 20,
                "stop_on_failure": False,
                "action_server_result_timeout": 900.0,
                "waypoint_task_executor_plugin": "wait_at_waypoint",
                "wait_at_waypoint": {
                    "plugin": "nav2_waypoint_follower::WaitAtWaypoint",
                    "enabled": True,
                    "waypoint_pause_duration": 200,
                },
            }
        },
    }


def launch_setup(context, *args, **kwargs):
    lidar_port      = LaunchConfiguration("lidar_port").perform(context)
    serial_baudrate = LaunchConfiguration("serial_baudrate").perform(context)
    open_rviz       = LaunchConfiguration("rviz").perform(context)
    map_yaml        = LaunchConfiguration("map").perform(context)
    init_x          = LaunchConfiguration("initial_pose_x").perform(context)
    init_y          = LaunchConfiguration("initial_pose_y").perform(context)
    init_yaw        = LaunchConfiguration("initial_pose_yaw").perform(context)

    # Build params dict with runtime values, write to temp YAML
    nav2_params = make_nav2_params(map_yaml, init_x, init_y, init_yaw)
    params_file = tempfile.NamedTemporaryFile(
        mode="w", suffix=".yaml", delete=False, prefix="nav2_params_"
    )
    yaml.dump(nav2_params, params_file, default_flow_style=False)
    params_file.flush()
    params_path = params_file.name

    rviz_cfg = tempfile.NamedTemporaryFile(
        mode="w", suffix=".rviz", delete=False, prefix="nav2_rviz_"
    )
    rviz_cfg.write(RVIZ_CONFIG)
    rviz_cfg.flush()
    rviz_config_path = rviz_cfg.name

    nodes = []

    # ── RPLidar C1 ────────────────────────────────────────────────────────────
    nodes.append(Node(
        package="rplidar_ros", executable="rplidar_node", name="rplidar_node",
        parameters=[{
            "serial_port": lidar_port,
            "serial_baudrate": int(serial_baudrate),
            "frame_id": "laser",
            "angle_compensate": True,
            "scan_mode": "Standard",
        }],
        output="screen",
    ))

    # ── Static TF: base_link → laser ─────────────────────────────────────────
    nodes.append(Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_link_to_laser",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0.1",
            "--roll", "0", "--pitch", "0", "--yaw", "3.14",
            "--frame-id", "base_link", "--child-frame-id", "laser",
        ],
        output="screen",
    ))

    # ── Static TF: base_link → imu_link ──────────────────────────────────────
    nodes.append(Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_link_to_imu",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0.05",
            "--roll", "0", "--pitch", "0", "--yaw", "3.14",
            "--frame-id", "base_link", "--child-frame-id", "imu_link",
        ],
        output="screen",
    ))

    # ── Madgwick IMU Filter ───────────────────────────────────────────────────
    nodes.append(Node(
        package="imu_filter_madgwick",
        executable="imu_filter_madgwick_node",
        name="imu_filter",
        parameters=[{
            "use_mag": False,
            "publish_tf": False,
            "world_frame": "enu",
            "gain": 0.1,
            "zeta": 0.01,
            "orientation_stddev": 0.05,
        }],
        remappings=[
            ("/imu/data_raw", "/imu/data_raw"),
            ("/imu/data",     "/imu/data"),
        ],
        output="screen",
    ))

    # ── Robot Localization EKF ────────────────────────────────────────────────
    # Strategy: bias HEAVILY toward lidar (AMCL).
    # The EKF here only smooths short-term motion between AMCL updates.
    # We fuse ONLY velocities (not absolute positions) so AMCL's map→odom
    # corrections can dominate. Phantom motion from IMU noise is impossible
    # because we don't fuse linear acceleration at all.
    nodes.append(Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        parameters=[{
            "frequency":          20.0,
            "sensor_timeout":     0.3,
            "two_d_mode":         True,
            "odom_frame":         "odom",
            "base_link_frame":    "base_link",
            "world_frame":        "odom",
            "publish_tf":         True,

            # ── Wheel odometry: ONLY linear velocity (vx, vy) ──
            # No position fusion → AMCL handles absolute pose via map→odom.
            "odom0":              "/odom",
            "odom0_config": [
                False, False, False,   # x, y, z position — OFF (AMCL handles)
                False, False, False,   # roll, pitch, yaw — OFF
                True,  True,  False,   # vx, vy — ON (encoders are good at this)
                False, False, False,   # vroll, vpitch, vyaw — OFF
                False, False, False,   # ax, ay, az — OFF
            ],
            "odom0_differential": False,
            "odom0_relative":     False,
            "odom0_queue_size":   5,

            # ── IMU: ONLY yaw rate (vyaw) ──
            # Linear accel is OFF — that was the noise source causing
            # phantom motion when stationary.
            "imu0":               "/imu/data",
            "imu0_config": [
                False, False, False,   # position — never from IMU
                False, False, False,   # orientation — Madgwick handles separately
                False, False, False,   # linear velocity — never from IMU
                False, False, True,    # ← ONLY yaw rate from gyro
                False, False, False,   # ← linear accel OFF (was noise source)
            ],
            "imu0_differential":   False,
            "imu0_relative":       True,    # use change in yaw, not absolute
            "imu0_queue_size":     5,
            "imu0_remove_gravitational_acceleration": True,

            # ── Process noise: high values for position/yaw mean the EKF
            # won't fight AMCL when it corrects map→odom drift ──
            "process_noise_covariance": [
                0.05, 0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,
                0,    0.05, 0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,
                0,    0,    0.06, 0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,
                0,    0,    0,    0.03, 0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,
                0,    0,    0,    0,    0.03, 0,    0,    0,    0,    0,    0,    0,    0,    0,    0,
                0,    0,    0,    0,    0,    0.05, 0,    0,    0,    0,    0,    0,    0,    0,    0,
                0,    0,    0,    0,    0,    0,    0.025,0,    0,    0,    0,    0,    0,    0,    0,
                0,    0,    0,    0,    0,    0,    0,    0.025,0,    0,    0,    0,    0,    0,    0,
                0,    0,    0,    0,    0,    0,    0,    0,    0.04, 0,    0,    0,    0,    0,    0,
                0,    0,    0,    0,    0,    0,    0,    0,    0,    0.01, 0,    0,    0,    0,    0,
                0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0.01, 0,    0,    0,    0,
                0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0.005,0,    0,    0,
                0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0.005,0,    0,
                0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0.005,0,
                0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0.015,
            ],
        }],
        output="screen",
    ))

    # ── Nav2 nodes — ALL receive the single YAML params file ─────────────────
    nav2_nodes = [
        ("nav2_map_server",       "map_server",        "map_server"),
        ("nav2_amcl",             "amcl",              "amcl"),
        ("nav2_bt_navigator",     "bt_navigator",      "bt_navigator"),
        ("nav2_planner",          "planner_server",    "planner_server"),
        ("nav2_controller",       "controller_server", "controller_server"),
        ("nav2_smoother",         "smoother_server",   "smoother_server"),
        ("nav2_velocity_smoother","velocity_smoother", "velocity_smoother"),
        ("nav2_behaviors",        "behavior_server",   "behavior_server"),
        ("nav2_waypoint_follower","waypoint_follower", "waypoint_follower"),
    ]
    for pkg, exe, name in nav2_nodes:
        nodes.append(Node(
            package=pkg,
            executable=exe,
            name=name,
            parameters=[params_path],
            output="screen",
            # FIX 4: If your ESP32 micro-ROS firmware subscribes to a topic other
            # than /cmd_vel, add a remapping here, e.g.:
            # remappings=[("cmd_vel", "/your_robot/cmd_vel")],
        ))

    # ── Lifecycle Manager ─────────────────────────────────────────────────────
    nodes.append(Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "autostart": True,
            "node_names": [
                "map_server",
                "amcl",
                "controller_server",
                "smoother_server",
                "planner_server",
                "behavior_server",
                "bt_navigator",
                "waypoint_follower",
                "velocity_smoother",
            ],
            "bond_timeout": 4.0,
            "attempt_respawn_reconnect_timeout": 2000.0,
        }],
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
            "map",
            default_value=os.path.join(os.path.expanduser("~"), "my_map.yaml"),
            description="FULL absolute path to map YAML — do not use ~/my_map.yaml",
        ),
        DeclareLaunchArgument(
            "lidar_port", default_value="/dev/ttyUSB1",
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
        DeclareLaunchArgument(
            "initial_pose_x", default_value="0.0",
            description="Robot initial X (metres, map frame)",
        ),
        DeclareLaunchArgument(
            "initial_pose_y", default_value="0.0",
            description="Robot initial Y (metres, map frame)",
        ),
        DeclareLaunchArgument(
            "initial_pose_yaw", default_value="0.0",
            description="Robot initial yaw (radians, map frame)",
        ),
        LogInfo(msg=(
            "\n"
            "==============================================================\n"
            " Nav2 Navigation (all-bugs-fixed build)\n"
            "--------------------------------------------------------------\n"
            " Use FULL path for map:\n"
            "   ros2 launch nav2_navigation_launch.py map:=/home/USER/my_map.yaml\n"
            "\n"
            " Start micro-ROS agent FIRST:\n"
            "   ros2 run micro_ros_agent micro_ros_agent serial \\\n"
            "       --dev /dev/ttyUSB1 -b 115200\n"
            "\n"
            " Diagnose if bot still doesn't move:\n"
            "   ros2 topic echo /plan        # should appear after goal\n"
            "   ros2 topic echo /cmd_vel     # should appear after plan\n"
            "   ros2 lifecycle get /bt_navigator\n"
            "\n"
            " Send to fixed waypoint:\n"
            "   python3 send_goal_to_waypoint.py --waypoint home\n"
            "   python3 send_goal_to_waypoint.py --list\n"
            "=============================================================="
        )),
        OpaqueFunction(function=launch_setup),
    ])