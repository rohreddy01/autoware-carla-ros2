#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/carla_bridge_ws/install/setup.bash
ros2 launch carla_ros_bridge carla_ros_bridge.launch.py \
  host:=localhost \
  port:=4000 \
  timeout:=15 \
  town:=Town10HD_Opt \
  synchronous_mode:=false \
  passive:=true \
  register_all_sensors:=false
