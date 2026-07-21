#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/carla_bridge_ws/install/setup.bash

echo "Starting Autoware control pipeline..."

# Relay EKF odometry to localization topic
gnome-terminal --title="Relay" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  ros2 run topic_tools relay /ekf_odom /localization/kinematic_state
  exec bash" &
sleep 2

# Trajectory generator
gnome-terminal --title="Trajectory" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  python3.12 ~/carla_project/trajectory_generator.py
  exec bash" &
sleep 2

# Pure pursuit controller
gnome-terminal --title="Pure Pursuit" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  ros2 launch autoware_simple_pure_pursuit simple_pure_pursuit.launch.xml \
    vehicle_info_param_file:=$HOME/carla_project/vehicle_info.param.yaml
  exec bash" &
sleep 2

# Autoware to CARLA control bridge
gnome-terminal --title="Control Bridge" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  python3.12 ~/carla_project/autoware_to_carla_control.py
  exec bash" &
sleep 2

# Carla ackermann control
gnome-terminal --title="Ackermann" -- bash -c "
  source /opt/ros/jazzy/setup.bash
  source ~/carla_bridge_ws/install/setup.bash
  ros2 launch carla_ackermann_control carla_ackermann_control.launch.py
  exec bash" &
sleep 5

# Disable CARLA autopilot - hand control to Autoware
echo "Disabling CARLA autopilot..."
python3.12 ~/carla_project/disable_autopilot.py &

echo ""
echo "Autoware control pipeline started!"
echo "Check topic rates:"
echo "  ros2 topic hz /control/trajectory_follower/control_cmd"
echo "  ros2 topic hz /carla/ego_vehicle/ackermann_cmd"
echo "  ros2 topic hz /carla/ego_vehicle/vehicle_control_cmd"
