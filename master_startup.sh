#!/bin/bash
echo "=== CARLA + Autoware Master Startup ==="

# Check CARLA 0.10.0 is running
if ! python3.12 -c "import carla; c=carla.Client('localhost',4000); c.set_timeout(3.0); c.get_server_version()" 2>/dev/null; then
    echo "ERROR: CARLA 0.10.0 not running on port 4000!"
    echo "Start it first: ~/carla_0.10.0/Carla-0.10.0-Linux-Shipping/CarlaUnreal.sh -prefernvidia -quality-level=Low -carla-port=4000 -nullrhi"
    exit 1
fi
echo "CARLA 0.10.0 OK"

source /opt/ros/jazzy/setup.bash
source ~/carla_bridge_ws/install/setup.bash

# Kill existing nodes
echo "Cleaning up existing nodes..."
pkill -f "spawn_and_drive" 2>/dev/null
pkill -f "mirror_vehicle" 2>/dev/null
pkill -f "sensor_publisher" 2>/dev/null
pkill -f "gnss_to_odom" 2>/dev/null
pkill -f "trajectory_marker" 2>/dev/null
pkill -f "carla_pose_publisher" 2>/dev/null
pkill -f "carla_ros_bridge" 2>/dev/null
pkill -f "ekf_localizer" 2>/dev/null
pkill -f "simple_controller" 2>/dev/null
sleep 3

echo "Starting all nodes..."

# T1: Spawn vehicle
gnome-terminal --title="T1: Vehicle" -- bash -c "
  python3.12 ~/carla_project/spawn_and_drive.py
  exec bash" &
sleep 5

# T2: Mirror vehicle
gnome-terminal --title="T2: Mirror" -- bash -c "
  python3.7 ~/carla_project/mirror_vehicle.py
  exec bash" &
sleep 2

# T3: ROS2 bridge
gnome-terminal --title="T3: Bridge" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  ~/carla_project/start_bridge.sh
  exec bash" &
sleep 5

# T4: Sensor publisher
gnome-terminal --title="T4: Sensors" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  python3.12 ~/carla_project/sensor_publisher.py
  exec bash" &
sleep 2

# T5: Trajectory markers
gnome-terminal --title="T5: Trajectory" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  python3.12 ~/carla_project/trajectory_marker.py
  exec bash" &
sleep 2

# T6: Pose publisher
gnome-terminal --title="T6: Pose" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  python3.12 ~/carla_project/carla_pose_publisher.py
  exec bash" &
sleep 2

# T7: EKF with retry logic
gnome-terminal --title="T7: EKF" -- bash -c "
  ~/carla_project/start_ekf.sh
  exec bash" &
sleep 20

# T8: RViz2
gnome-terminal --title="T8: RViz2" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  rviz2 -d ~/carla_project/carla.rviz
  exec bash" &
sleep 2

# T9: Autoware controller (starts after EKF)
gnome-terminal --title="T9: Controller" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  echo 'Waiting for EKF to activate...'
  until ros2 topic hz /ekf_odom --window 5 2>/dev/null | grep -q 'average rate'; do
    sleep 2
  done
  echo 'EKF confirmed active! Disabling CARLA autopilot...'
  python3.12 -c \"
import carla
c = carla.Client('localhost', 4000)
c.set_timeout(5.0)
w = c.get_world()
v = list(w.get_actors().filter('vehicle.*'))[0]
v.set_autopilot(False)
print('CARLA autopilot disabled')
\"
  echo 'Starting Autoware pure pursuit controller...'
  python3.12 ~/carla_project/simple_controller.py
  exec bash" &

echo ""
echo "=== All nodes started! ==="
echo ""
echo "Terminal layout:"
echo "  T1: Vehicle spawn + autopilot"
echo "  T2: Mirror vehicle (0.9.15)"
echo "  T3: ROS2 bridge"
echo "  T4: Sensor publisher"
echo "  T5: Trajectory markers"
echo "  T6: Pose publisher"
echo "  T7: EKF localizer (auto-activates)"
echo "  T8: RViz2"
echo "  T9: Autoware controller (starts when EKF ready)"
echo ""
echo "Verify with:"
echo "  ros2 topic hz /ekf_odom"
echo "  ros2 topic hz /carla/ego_vehicle/vehicle_control_cmd"
