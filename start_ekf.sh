#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/carla_bridge_ws/install/setup.bash

echo "Starting EKF localizer..."

# Launch EKF
ros2 launch autoware_ekf_localizer ekf_localizer.launch.xml \
  input_initial_pose_name:=initialpose3d \
  param_file:=$(ros2 pkg prefix autoware_ekf_localizer)/share/autoware_ekf_localizer/config/ekf_localizer.param.yaml &

EKF_PID=$!
echo "EKF PID: $EKF_PID"

# Wait for EKF node to appear
echo "Waiting for EKF node..."
until ros2 node list 2>/dev/null | grep -q ekf_localizer; do
    sleep 1
done
echo "EKF node found!"

# Wait extra 3 seconds for full initialization
sleep 3

# Trigger the node
echo "Triggering EKF..."
until ros2 service call /trigger_node std_srvs/srv/SetBool "{data: true}" 2>/dev/null | grep -q "success=True"; do
    echo "Retrying trigger..."
    sleep 2
done
echo "EKF triggered successfully!"

# Wait for node to be ready for initial pose
sleep 2

# Send initial pose with retry loop
echo "Sending initial pose..."
MAX_RETRIES=10
RETRY=0

while [ $RETRY -lt $MAX_RETRIES ]; do
    # Get fresh vehicle position each retry
    POS=$(python3.12 -c "
import carla, math
c = carla.Client('localhost', 4000)
c.set_timeout(5.0)
w = c.get_world()
vehicles = list(w.get_actors().filter('vehicle.*'))
if not vehicles:
    print('0 0 0 1')
else:
    v = vehicles[0]
    t = v.get_transform()
    yaw = math.radians(-t.rotation.yaw)
    print(f'{t.location.x:.2f} {-t.location.y:.2f} {math.sin(yaw/2):.4f} {math.cos(yaw/2):.4f}')
" 2>/dev/null)

    X=$(echo $POS | awk '{print $1}')
    Y=$(echo $POS | awk '{print $2}')
    QZ=$(echo $POS | awk '{print $3}')
    QW=$(echo $POS | awk '{print $4}')
    echo "Attempt $((RETRY+1)): Sending pose x=$X y=$Y"

    ros2 topic pub /initialpose3d \
      geometry_msgs/msg/PoseWithCovarianceStamped \
      "{header: {frame_id: 'map'},
        pose: {pose: {
          position: {x: $X, y: $Y, z: 0.0},
          orientation: {z: $QZ, w: $QW}},
        covariance: [0.25,0,0,0,0,0,
                     0,0.25,0,0,0,0,
                     0,0,0,0,0,0,
                     0,0,0,0,0,0,
                     0,0,0,0,0,0,
                     0,0,0,0,0,0.069]}}" \
      --once 2>/dev/null

    sleep 3

    # Check if EKF is now publishing
    RATE=$(ros2 topic hz /ekf_odom --window 10 2>/dev/null | grep "average rate" | awk '{print $3}' | head -1)
    if [ ! -z "$RATE" ]; then
        echo "EKF activated! Publishing at ${RATE}Hz"
        break
    fi

    RETRY=$((RETRY+1))
    echo "EKF not yet active, retrying..."
    sleep 2
done

if [ $RETRY -eq $MAX_RETRIES ]; then
    echo "WARNING: EKF may not be fully activated. Check manually."
else
    echo "=== EKF fully operational ==="
fi

# Keep EKF running
wait $EKF_PID
