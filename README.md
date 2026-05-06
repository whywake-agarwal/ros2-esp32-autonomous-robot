# Autonomous Mobile Robot: Lidar SLAM, Nav2 and ESP32 Firmware

An autonomous "TREBUCHET" robot built from the ground up for **STORM**, the ME 588 Mechatronics competition at Purdue University (Spring 2026). The robot maps the arena with lidar SLAM and localizes with AMCL. It then drives between HILLs with Nav2, reads each HILL's allegiance from its IR beacon, and launches foam UNITs at enemy-held HILLs with a flywheel launcher.

<p align="center">
  <img src="docs/images/robot-on-field.jpg" width="48%" alt="Robot on the STORM field next to the HILL buckets"/>
  <img src="docs/images/robot-top.jpg" width="40%" alt="Top view: helical ball storage, flywheel launcher, Raspberry Pi"/>
</p>

**Demo:** [media/demo.mp4](media/demo.mp4)

## The game

| | |
|---|---|
| **Field** | Two 4 × 8 ft halves. Three HILLs (10 × 10 in. buckets, 12 in. tall) sit along the centre wall |
| **HILLs** | Each starts Red or Blue at random and flips allegiance whenever a UNIT lands in it. An IR LED beacon blinks at a team-specific frequency |
| **Goal** | In 2 min 30 s, own the most HILLs. The robot must stop on its own at time, or the team loses 2 points |
| **Constraints** | Fully autonomous, starts inside a 12 in. cube, home-made launcher, under $400 |
| **Required functions** | Team colour input, digital start button, hardware e-stop, a display readable from 6 ft, at least 2 sensing modalities, and an FSM with at least 5 states |

## Results

- Navigated autonomously from HOME BASE to multiple HILL waypoints and back, with no collisions.
- Identified HILL allegiance from the IR beacon and fired only at enemy-held HILLs.
- Ran the full FSM: colour selection, start button, 150 s timer and automatic stop.
- Scored positive points in an unopposed match, which was the project's completion requirement.
- The launcher redesign (single flywheel plus a servo-gated helical ramp) raised the launch success rate from about 50 % to over 90 %.

## System architecture

```
                 ┌────────────────────────── Raspberry Pi (ROS 2 Jazzy) ──────────────────────────┐
                 │                                                                                │
  RPLidar C1 ───►│ rplidar_node ─► /scan ─► slam_toolbox (mapping)  /  AMCL + Nav2 (navigation)   │
                 │                                                     │                          │
                 │ imu_filter_madgwick ─► /imu/data ─┐                 ▼                          │
                 │                                   ├─► robot_localization EKF ─► odom→base_link │
                 │ micro-ROS agent ◄─ /odom ─────────┘                                            │
                 │        │   ▲                       waypoint_navigator.py (NavigateToPose client)│
                 └────────┼───┼─────────────────────────────────────▲───────────────┬────────────┘
             /cmd_vel     │   │ /odom, /imu/data_raw                 │ start:red/blue │ moving:N
                          ▼   │                                      │ next, home     │ reached:N
             ┌─────────── Drive ESP32 ───────────┐        ┌──── Game controller ESP32 ──────┐
             │ micro-ROS node (serial transport) │        │ team colour + start buttons     │
             │ quadrature encoders → odometry    │        │ 4× IR receivers → allegiance    │
             │ MPU-6050 → IMU                    │        │ servo feed gate (fire control)  │
             │ PWM motor control + watchdog      │        │ TFT display + 150 s match timer │
             └───────────────────────────────────┘        └─────────────────────────────────┘
```

| Component | Role |
|---|---|
| **Raspberry Pi** | Runs every ROS 2 node: lidar driver, Madgwick filter, EKF, SLAM Toolbox, AMCL, Nav2 and the waypoint navigator |
| **Drive ESP32** | micro-ROS node: publishes wheel odometry (20 Hz) and raw IMU (50 Hz), subscribes to `/cmd_vel` and drives the motors |
| **Game controller ESP32** (Arduino Nano ESP32) | Reads the team colour and start buttons and four IR receivers. Decides when to fire, and fires through the servo feed gate. Runs the TFT display and match timer. Tells the RPi when to move on to the next HILL or return home |
| **RPLidar C1** | 2D lidar for SLAM and AMCL localization |
| **MPU-6050** | Gyro/accelerometer fused with wheel odometry to correct heading drift |

## Drive firmware ([firmware/drive_esp32](firmware/drive_esp32))

PlatformIO project (`espressif32@6.3.2`, Arduino framework, `micro_ros_arduino` for Jazzy).

- **Odometry:** interrupt-driven quadrature encoders (left 550 CPR, right 700 CPR), wheel radius 0.0809 m, wheel base 0.2286 m, differential-drive kinematics. Published on `odom` at 20 Hz.
- **IMU:** MPU-6050 over I²C, published on `imu/data_raw` at 50 Hz. Bias offsets come from [imu_calibration.cpp](firmware/tests/imu_calibration.cpp).
- **Motor control:** inverse kinematics from `cmd_vel` to wheel speeds, 20 kHz LEDC PWM, with a PWM deadband of 128 so small commands still overcome motor stiction.
- **Safety:** the motors brake if no `cmd_vel` arrives for 300 ms.
- **Timing:** the time is re-synced with the micro-ROS agent every 30 s so message timestamps line up with the RPi clock for the EKF and TF.

## Localization and mapping ([rpi/launch](rpi/launch))

- [lidar_slam_launch.py](rpi/launch/lidar_slam_launch.py): RPLidar plus SLAM Toolbox. Started as lidar-only mapping, then gained wheel odometry through an EKF.
- [lidar_slam_launch_imu.py](rpi/launch/lidar_slam_launch_imu.py): the final mapping stack.
  - Madgwick filter (`use_mag: false`, because the MPU-6050 has no magnetometer).
  - `robot_localization` EKF at 30 Hz in `two_d_mode`, fusing `/odom` with `/imu/data`.
  - SLAM Toolbox in synchronous mode with the Ceres solver.
- The saved arena maps are in [maps/](maps). The TF tree snapshots are in [docs/tf_tree](docs/tf_tree).

## Navigation ([nav2_navigation_launch.py](rpi/launch/nav2_navigation_launch.py))

- **Localization:** AMCL with a differential motion model, 800 to 3000 particles, and the initial pose set at the home position.
- **Planning and control:**
  - NavFn global planner.
  - Regulated Pure Pursuit controller, with a desired linear velocity of 0.40 m/s.
- **Goal and footprint:** xy goal tolerance of 0.20 m and yaw tolerance of 0.25 rad, with a robot radius of 0.08 m and inflation of 0.09 m.
- **Controller:** the RPP lookahead scales with speed between 0.25 m and 0.60 m.
- **Fixes recorded in the file header:**
  - Corrected the costmap nesting.
  - Replaced the 3D VoxelLayer with a 2D ObstacleLayer to suit the planar lidar.
  - Set the y-velocity threshold for a differential drive.
  - Verified the `cmd_vel` remap.

## Closed-loop motion

Motion is closed-loop through the navigation stack. Wheel encoders and the IMU are fused in the EKF, and lidar scan matching is fused through AMCL, into a single pose estimate. Regulated Pure Pursuit compares that estimate with the planned path at 20 Hz and issues a corrected `cmd_vel`, which the drive ESP32 converts into track speeds. Track slip, mismatched motors and battery sag all appear as pose error, and the loop corrects them.

## Tuning that made navigation reliable

The tracked chassis skid-steers, so its odometry drifts a lot. Five changes made autonomous runs reliable:

1. **Sensor fusion.** The EKF fuses encoders with the IMU, and AMCL is weighted towards lidar scan matching. Wheel odometry alone could not hold a pose through turns.
2. **Smooth motion.** Abrupt starts and stops briefly confused AMCL. Nav2's `velocity_smoother` now limits acceleration (5.0 m/s² up, 0.5 m/s² down). The minimum approach speed of 0.20 m/s and the rotation speed of 2.0 rad/s are both set above the motors' PWM deadband, so the robot never sends a stall command.
3. **Footprint and inflation.** A skid-steer turn sweeps wider than the robot itself. The fix was an inflation radius of 0.09 m with a cost scaling factor of 3.0, and an ObstacleLayer in place of the default VoxelLayer, which is meant for 3D sensors.
4. **Achievable goal tolerance.** A 3 cm goal tolerance was too tight for the skid-steer platform, whose encoders are mismatched (550 vs 700 CPR) and whose turns slip. Relaxing it to 0.20 m and 0.25 rad made goals repeatable while still lining the robot up with each HILL.
5. **Stopping.** The firmware now short-brakes (both H-bridge inputs HIGH) instead of coasting, and a 300 ms `cmd_vel` watchdog stops the robot at the goal.

## Run sequencer ([waypoint_navigator.py](rpi/scripts/waypoint_navigator.py))

A Nav2 `NavigateToPose` action client driven by the game controller ESP32 over a plain-text serial link (96500 baud):

| ESP32 → RPi | Meaning |
|---|---|
| `start:red` / `start:blue` | Pick the team's route and start the 150 s match timer |
| `next` | Go to the next waypoint |
| `home` | Return to the home pose (0, 0, 0) |
| `stop` | Cancel the current goal |

| RPi → ESP32 | Meaning |
|---|---|
| `ready` | Nav2 action server is up |
| `moving:N` / `reached:N` / `failed:N` | Status for waypoint N |
| `moving:home` / `reached:home` / `failed:home` | Status for the return home |
| `timeout` / `stopped` / `busy` | Match over, goal cancelled, or a command arrived mid-move |

Waypoints cycle in order. After each one, the robot waits 5 s for a refill before taking the next command.

### Development history

The commit history of the waypoint script shows how it evolved:
1. A test script that sends a fixed list of goals.
2. The same script with an AMCL initial pose and a timed pause at each waypoint.
3. A version triggered over serial by the game controller ESP32.
4. The final version, with team colour routes, return-home and the match timer.

## Game controller ([firmware/game_controller](firmware/game_controller))

[game_controller.ino](firmware/game_controller/game_controller.ino) runs on an Arduino Nano ESP32 and makes every decision at a HILL.

- **Match flow:**
  - **Before the match:** button 1 switches between RED and BLUE, and the 240×240 ST7789 display fills with the team colour, visible from 6 ft.
  - **Start:** button 2 starts the match and sends `start:red` or `start:blue` to the Pi.
  - **During the match:** the display shows the time left and the shots fired out of 6.
  - **End:** at 0 s the controller sends `stop` and shows TIME UP.
- **Reading the HILL beacon:** four IR receivers each trigger an interrupt on the falling edge, which timestamps the signal and measures its period.
  - A period of 600–750 µs means one team's beacon, and 1350–1600 µs means the other's. The selected team colour decides which band counts as friendly.
  - Readings more than 50 ms old are ignored.
  - Interrupt data is copied out inside a `portMUX` critical section.
- **Firing logic:** the controller only acts while the robot is stopped and the 2 s servo cooldown has passed.
  - **Enemy HILL:** sweep the servo gate open for 200 ms to feed one ball into the flywheel, up to 2 shots per HILL. After that it asks for `next`.
  - **Friendly HILL:** ask for `next` straight away, with a 1.2 s gap between requests.
  - **Out of balls** (6 shots in total): send `home` to reload, and reset the shot count on `reached:home`.

The commit history also shows the earlier stages:
- The Week 11 six-state FSM prototype ([fsm_prototype.ino](firmware/game_fsm/fsm_prototype.ino)), with the states `HOME → SEARCH → ALLEGIANCE → CLEAR_HILL → SHOOT → STOP`.
- The Week 14 display, team-select and timer subsystem ([team_select_timer.ino](firmware/game_controller/team_select_timer.ino)).

The final design splits the work in two. The ESP32 handles time-critical sensing and firing at each HILL. The Raspberry Pi handles navigation and sequencing.

## Mechanical and electrical ([hardware](hardware))

- **Chassis:** tracked, 12 × 11 × 12 in., in two decks. The lower deck carries the drivetrain, the ESP32s and the lidar. The upper deck carries the Raspberry Pi 5, the ball storage, the launcher, the IR receivers and the display.
- **Launcher:**
  - The first design used two side flywheels and fed inconsistently.
  - The final design has a single 4 in. flywheel on a 12 V DC motor that spins the whole match, fed by a gravity helical ramp. The servo gate is the only thing that triggers a launch.
  - The launch angle was set so that the ball lands in the bucket from the IR sensor's maximum detection range.
  - The 3D-print files are in [hardware/cad](hardware/cad).
- **Power:** a KiCad schematic ([hardware/electrical](hardware/electrical), with a [PDF export](hardware/electrical/ME588_power_schematic.pdf)) covering the 12 V LiPo, kill switch, LM2596 buck converters, L298N motor drivers, Nano ESP32, IMU, lidar connector and the IR photodiode front end.

<p align="center"><img src="docs/images/power-schematic.png" width="85%" alt="KiCad power and wiring schematic"/></p>

<p align="center">
  <img src="docs/images/launcher-v1-dual-flywheel.png" width="30%" alt="Launcher v1: dual flywheel"/>
  <img src="docs/images/launcher-v2-single-flywheel.png" width="30%" alt="Launcher v2: single flywheel ramp"/>
  <img src="docs/images/ball-storage-render.png" width="22%" alt="Helical ball storage"/>
</p>

## Repository layout

```
firmware/
  drive_esp32/            PlatformIO project for the drive ESP32 (micro-ROS)
  game_controller/        IR allegiance, servo firing, display, Pi serial link
  game_fsm/               Week 11 six-state FSM prototype
  tests/                  encoder bring-up and IMU calibration sketches
hardware/
  cad/                    3D-print files: launcher, ramp, ball storage, wheels
  electrical/             KiCad power and wiring schematic
rpi/
  setup/install_ros2_jazzy.sh   Raspberry Pi ROS 2 Jazzy install
  setup/run_commands.sh         bring-up and operating commands
  ros2_ws/src/my_slam_bringup   first SLAM bring-up package
  launch/                 SLAM and Nav2 launch files
  scripts/waypoint_navigator.py
maps/                     occupancy grids saved from SLAM
docs/tf_tree/             TF tree snapshots (view_frames)
docs/images/              photos and renders
media/demo.mp4            demo video
```

## Running it

```bash
# 1. micro-ROS agent for the drive ESP32
source ~/uros_agent_ws/install/local_setup.bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200

# 2a. Mapping: drive around with teleop, then save the map
ros2 launch rpi/launch/lidar_slam_launch_imu.py lidar_port:=/dev/ttyUSB1
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/my_map

# 2b. Navigation on the saved map
ros2 launch rpi/launch/nav2_navigation_launch.py lidar_port:=/dev/ttyUSB1

# 3. Run sequencer, triggered by the game controller ESP32 (defaults: /dev/ttyACM0, 96500 baud)
python3 rpi/scripts/waypoint_navigator.py
```

See [rpi/setup/run_commands.sh](rpi/setup/run_commands.sh) for the full list of commands.

## Tech stack

ROS 2 Jazzy · micro-ROS · Nav2 (AMCL, NavFn, Regulated Pure Pursuit) · SLAM Toolbox · robot_localization (EKF) · imu_filter_madgwick · ESP32 (PlatformIO, Arduino) · Raspberry Pi · RPLidar C1 · MPU-6050 · Python · C++
