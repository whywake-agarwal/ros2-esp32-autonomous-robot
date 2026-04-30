sudo chmod 777 /dev/ttyUSB*

source ~/uros_agent_ws/install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200


source ~/ros2_ws/install/setup.bash
ros2 launch lidar_slam_launch_imu.py lidar_port:=/dev/ttyUSB1

ros2 run teleop_twist_keyboard teleop_twist_keyboard

#This command needs to be run to load the map
ros2 lifecycle set /slam_toolbox configure && ros2 lifecycle set /slam_toolbox activate

#This helps in connecting to esp32 when it is not.
ros2 daemon stop && ros2 daemon start


ros2 run nav2_map_server map_saver_cli -f ~/my_map

#This is used to launch the lidar 
ros2 launch lidar_slam_launch.py lidar_port:=/dev/ttyUSB1

ros2 launch nav2_navigation_launch.py lidar_port:=/dev/ttyUSB1 

#This is to verify if the /cmd_vel topic is working.
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.594, y: 0.807, z: 0.0}, orientation: {w: 1.0}}}}"

#These are the poses the robot has to go to in the map.
Setting pose (1777553787.478925): 1.069 -0.156 2.061
tting pose (1777553925.082070): 1.826 0.263 2.053
Setting pose (1777554250.233807): 2.425 0.743 2.159
