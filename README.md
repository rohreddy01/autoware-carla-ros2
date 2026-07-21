# Autoware Universe + CARLA + ROS2 Jazzy

A complete autonomous vehicle simulation stack integrating CARLA simulator with Autoware Universe on ROS2 Jazzy (Ubuntu 24.04).

## System Architecture
## Hardware Requirements
- Ubuntu 24.04 LTS
- ROS2 Jazzy
- NVIDIA GPU (tested on RTX 4060 8GB)
- CARLA 0.9.15 + 0.10.0
- 16GB+ RAM recommended

## What's Implemented
- ✅ Dual CARLA setup (0.10.0 headless + 0.9.15 visualization)
- ✅ CARLA-ROS2 bridge with 0.10.0 API patches
- ✅ GNSS, IMU, LiDAR sensor pipeline
- ✅ TF coordinate frame transforms
- ✅ Autoware EKF Localizer (50Hz)
- ✅ Pure Pursuit controller with traffic light detection
- ✅ Stuck detection + auto-recovery
- ✅ RViz2 visualization

## Project Structure
├── master_startup.sh # Main startup script
├── start_bridge.sh # ROS2 bridge launcher
├── start_ekf.sh # EKF localizer with auto-activation
├── spawn_and_drive.py # Spawn ego vehicle + Traffic Manager
├── mirror_vehicle.py # Mirror vehicle in CARLA 0.9.15
├── sensor_publisher.py # GNSS/IMU/LiDAR + TF publisher
├── carla_pose_publisher.py # Pose/twist for EKF input
├── gnss_to_odom.py # GPS to odometry converter
├── trajectory_marker.py # Path visualization markers
├── simple_controller.py # Pure Pursuit + traffic light + recovery
├── ekf_localizer.param.yaml # EKF configuration
├── vehicle_info.param.yaml # Lincoln MKZ vehicle parameters
└── carla.rviz # RViz2 display configuration
## Quick Start

### Prerequisites
```bash
# ROS2 Jazzy
sudo apt install ros-jazzy-desktop

# CARLA 0.10.0 Python client
python3.12 -m pip install \
  ~/carla_0.10.0/Carla-0.10.0-Linux-Shipping/PythonAPI/carla/dist/carla-0.10.0-cp312-cp312-linux_x86_64.whl

# Autoware Universe packages
sudo apt install -y \
  ros-jazzy-autoware-core \
  ros-jazzy-autoware-ekf-localizer \
  ros-jazzy-autoware-msgs

# Build carla-ros-bridge
mkdir -p ~/carla_bridge_ws/src
cd ~/carla_bridge_ws/src
git clone https://github.com/carla-simulator/ros-bridge.git
cd ~/carla_bridge_ws
colcon build --symlink-install
```

### Startup
```bash
# Terminal 1 — CARLA 0.10.0 headless
~/carla_0.10.0/Carla-0.10.0-Linux-Shipping/CarlaUnreal.sh \
  -prefernvidia -quality-level=Low -carla-port=4000 -nullrhi

# Terminal 2 — CARLA 0.9.15 visualization
~/carla_0.9.15/CarlaUE4.sh -prefernvidia -quality-level=Low

# Terminal 3 — Full stack
~/autoware_carla_project/master_startup.sh
```

### Activate EKF (after startup)
```bash
source /opt/ros/jazzy/setup.bash
ros2 service call /trigger_node std_srvs/srv/SetBool "{data: true}"
```

## Known Issues & Patches
The carla-ros-bridge required 6 API patches for CARLA 0.10.0 compatibility:
- `wheel.tire_friction` → `wheel.friction_force_multiplier`
- `wheel.damping_rate` → `wheel.spring_rate`
- `wheel.radius` → `wheel.wheel_radius`
- `wheel.max_handbrake_torque` → `wheel.max_hand_brake_torque`
- `physics.use_gear_autobox` → `physics.use_automatic_gears`
- `physics.gear_switch_time` → `physics.gear_change_time`

## ROS2 Topics
| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/carla/ego_vehicle/gnss/fix` | NavSatFix | 25Hz | GPS position |
| `/carla/ego_vehicle/imu` | Imu | 25Hz | IMU data |
| `/carla/ego_vehicle/lidar/point_cloud` | PointCloud2 | 12Hz | LiDAR scan |
| `/carla/ego_vehicle/odometry` | Odometry | 20Hz | Ground truth |
| `/ekf_odom` | Odometry | 50Hz | EKF fused pose |
| `/carla/ego_vehicle/vehicle_control_cmd` | CarlaEgoVehicleControl | 20Hz | Control output |

## Next Steps
- [ ] NDT scan matching localization
- [ ] HD map (Lanelet2 + pointcloud) for Town10HD
- [ ] Euclidean cluster object detection
- [ ] Autoware mission + behavior + motion planner
- [ ] MPC lateral + PID longitudinal controller

## References
- [Autoware Universe](https://github.com/autowarefoundation/autoware.universe)
- [CARLA Simulator](https://carla.org)
- [carla-ros-bridge](https://github.com/carla-simulator/ros-bridge)
- [ROS2 Jazzy](https://docs.ros.org/en/jazzy)
