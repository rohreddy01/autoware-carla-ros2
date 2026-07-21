import subprocess
import carla
import math
import time
import json

def get_waypoints():
    client = carla.Client('localhost', 4000)
    client.set_timeout(5.0)
    world = client.get_world()
    
    vehicles = list(world.get_actors().filter('vehicle.*'))
    if not vehicles:
        return None, None
    
    vehicle = vehicles[0]
    t = vehicle.get_transform()
    carla_map = world.get_map()
    current_wp = carla_map.get_waypoint(t.location)
    
    waypoints = [current_wp]
    wp = current_wp
    for _ in range(30):
        next_wps = wp.next(2.0)
        if not next_wps:
            break
        wp = next_wps[0]
        waypoints.append(wp)
    
    return waypoints, t

def publish_trajectory(waypoints):
    if not waypoints:
        return
    
    points = []
    for wp in waypoints:
        yaw = math.radians(-wp.transform.rotation.yaw)
        qz = math.sin(yaw / 2)
        qw = math.cos(yaw / 2)
        points.append({
            'x': wp.transform.location.x,
            'y': -wp.transform.location.y,
            'z': wp.transform.location.z,
            'qz': qz,
            'qw': qw
        })
    
    # Build trajectory message
    traj_points = []
    for p in points:
        traj_points.append(
            f"{{pose: {{position: {{x: {p['x']:.3f}, y: {p['y']:.3f}, z: {p['z']:.3f}}}, "
            f"orientation: {{z: {p['qz']:.4f}, w: {p['qw']:.4f}}}}}, "
            f"longitudinal_velocity_mps: 5.0, lateral_velocity_mps: 0.0, "
            f"heading_rate_rps: 0.0, acceleration_mps2: 0.0}}"
        )
    
    points_str = '[' + ', '.join(traj_points) + ']'
    msg = f"{{header: {{frame_id: 'map'}}, points: {points_str}}}"
    
    cmd = [
        'ros2', 'topic', 'pub', '--once',
        '/planning/trajectory',
        'autoware_planning_msgs/msg/Trajectory',
        msg
    ]
    
    subprocess.run(cmd, capture_output=True, timeout=5)

print("Trajectory generator v2 started")
while True:
    try:
        waypoints, transform = get_waypoints()
        if waypoints:
            publish_trajectory(waypoints)
            print(f'Published {len(waypoints)} waypoints', end='\r')
    except Exception as e:
        print(f'Error: {e}')
    time.sleep(0.5)
