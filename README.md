# AutoNav

![OS](https://img.shields.io/ubuntu/v/ubuntu-wallpapers/noble)
![ROS_2](https://img.shields.io/ros/v/jazzy/rclcpp)

**Author:** Bijoy Sarkar

Autonomous indoor LiDAR navigation, SLAM, and room-to-room cargo delivery stack for a mecanum-wheel rover built on **ROS 2 Jazzy** and **Gazebo Sim**.

---

## What This Project Does

AutoNav simulates and operates an autonomous indoor delivery rover equipped with a motorized cargo chamber, 2D LiDAR, IMU, and RGB-D camera:

- **Cargo Delivery Chamber (`autonav_description`)**: Enclosed top cargo compartment (`cargo_chamber_link`) with a motorized hinged lid (`chamber_lid_joint` controlled by `chamber_lid_controller`) and an elevated LiDAR sensor arch for unobstructed 360° scanning.
- **Autonomous LiDAR Delivery System (`autonav_navigation`, `autonav_msgs`)**: General-purpose delivery workflow (`/deliver_item` action + `/chamber/set_lid` service in `delivery_manager.py`) using live LiDAR SLAM and Nav2 dynamic path planning (no predefined paths): opens the cargo lid for loading, waits and closes it, navigates autonomously to the target coordinates, and opens/waits/closes again upon arrival.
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

### 3. Run Autonomous Delivery (Live LiDAR Navigation)
Launch simulation in **Live LiDAR SLAM mode** (`./autonav_bringup/scripts/autonav_navigation.sh`) so Nav2 plans paths dynamically from live LiDAR scans with no predefined path.

In a new terminal after initialization (~25 seconds):
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run autonav_navigation delivery_cli.py
```
From the Delivery Console you can:
1. **Load here & deliver** (or **Pickup & deliver**) to any `(x, y)` coordinates or room preset — the rover opens its cargo lid, waits, closes the lid, navigates autonomously via LiDAR to the destination, and opens/waits/closes again.
2. Manually open/close the cargo chamber lid (`/chamber/set_lid`).
3. Launch the live rover camera feed (`rqt_image_view`).

You can also send standalone point-to-point navigation goals with:
```bash
ros2 run autonav_navigation test_nav_to_pose.py
```
or directly from RViz2.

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
