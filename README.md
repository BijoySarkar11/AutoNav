# AutoNav

![OS](https://img.shields.io/ubuntu/v/ubuntu-wallpapers/noble)
![ROS_2](https://img.shields.io/ros/v/jazzy/rclcpp)

**Author:** Bijoy Sarkar

Autonomous indoor LiDAR navigation, SLAM, and omnidirectional control stack for a mecanum-wheel rover built on **ROS 2 Jazzy** and **Gazebo Sim**.

---

## What This Project Does

AutoNav simulates and navigates a 4-wheel mecanum rover equipped with a 2D LiDAR, IMU, and RGB-D camera across indoor environments:

- **Omnidirectional Drive Control (`mecanum_drive_controller`)**: Custom `ros2_control` plugin implementing mecanum wheel kinematics, velocity/acceleration limiting, and wheel odometry.
- **Robot Description (`autonav_description`)**: Modular Xacro/URDF model of the rover (`autonav_rover`), mecanum wheels, RPLIDAR S2, IMU, and RealSense D435 RGB-D camera.
- **Gazebo Simulation (`autonav_gazebo`)**: Gazebo Sim integration with `ros_gz_bridge` and `ros_gz_image`, including `house.world`, `cafe.world`, `empty.world`, and `pick_and_place_demo.world`.
- **Sensor Fusion (`autonav_localization`)**: Extended Kalman Filter (`robot_localization`) fusing `mecanum_drive_controller/odom` and `imu/data` into `/odometry/filtered`.
- **Navigation & SLAM (`autonav_navigation`, `autonav_bringup`)**: Nav2 stack configured with an omnidirectional MPPI controller (`nav2_mppi_controller::MPPIController`), supporting:
  - **Live SLAM mode** (`slam_toolbox` mapping while navigating)
  - **Pre-built Map mode** (`map_server` + `amcl` localization against a saved map)
  - Goal-pose execution (`nav_to_pose.py`), velocity relay (`cmd_vel_relay`), and assisted teleoperation (`assisted_teleoperation.py`).
- **AprilTag Dock Detection (`autonav_docking`)**: Image rectification (`image_proc`), AprilTag detection (`apriltag_ros`), and dock pose publishing (`detected_dock_pose_publisher`).
- **Custom Interfaces & System Tests (`autonav_msgs`, `autonav_system_tests`)**: Custom ROS 2 actions/services (`TimedRotation`, `SetCleaningState`) and standalone test nodes.

---

## How to Use

### 1. Build the Workspace
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 2. Launch Simulation + Autonomous Navigation
Run the bringup script (launches Gazebo, RViz2, ROS 2 controllers, EKF, AprilTag detection, and Nav2):

- **Live LiDAR SLAM mode (default):**
  ```bash
  ./autonav_bringup/scripts/autonav_navigation.sh
  ```
- **Pre-built map mode (uses `house_world_map.yaml` with AMCL, no SLAM):**
  ```bash
  ./autonav_bringup/scripts/autonav_navigation.sh map
  ```

You can also launch directly with custom arguments (e.g., to use `cafe.world` with `z:=0.28`):
```bash
ros2 launch autonav_bringup autonav_navigation.launch.py \
  world_file:=house.world \
  z:=0.10 \
  enable_odom_tf:=false \
  slam:=True
```

### 3. Send Navigation Goals
In a new terminal after the simulation and Nav2 stack have initialized:
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run autonav_navigation test_nav_to_pose.py
```
Select a preset room position (`1`–`5` for `house.world`) to send goals to `/goal_pose/goal` and view the live `/cam_1/color/image_raw` feed, or send goals directly from RViz2.

### 4. Other Launch Modes
- **Gazebo simulation + controllers only (without Nav2):**
  ```bash
  ./autonav_bringup/scripts/autonav_gazebo.sh
  ```
- **RViz2 URDF model viewer only (without Gazebo):**
  ```bash
  ros2 launch autonav_description robot_state_publisher.launch.py
  ```

---

## Packages

| Package | Description |
| :--- | :--- |
| `autonav` | Metapackage grouping the AutoNav stack |
| `autonav_bringup` | Top-level launch files and helper scripts |
| `autonav_description` | URDF/Xacro robot model, meshes, and controller config |
| `autonav_gazebo` | Gazebo worlds, models, and ROS–Gazebo bridge config |
| `autonav_localization` | EKF sensor fusion launch and configuration |
| `autonav_navigation` | Nav2 parameters, maps, RViz config, and navigation nodes |
| `autonav_docking` | AprilTag detection and dock pose publisher |
| `autonav_msgs` | Custom `.action` and `.srv` interface definitions |
| `autonav_system_tests` | Standalone C++ nodes for controller and interface testing |
| `mecanum_drive_controller` | Custom `ros2_control` mecanum drive controller plugin |

---

## License

Copyright 2026 Bijoy Sarkar. Licensed under the [Apache License, Version 2.0](LICENSE). See [NOTICE](NOTICE) for attribution details.
