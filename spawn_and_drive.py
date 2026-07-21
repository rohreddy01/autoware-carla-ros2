import carla, time, json, math

client = carla.Client('localhost', 4000)
client.set_timeout(15.0)
world = client.get_world()
print(f'Connected: CARLA {client.get_server_version()}')

# Clean up
for a in world.get_actors().filter('vehicle.*'):
    a.destroy()
for a in world.get_actors().filter('sensor.*'):
    a.destroy()
time.sleep(2)

bp_lib = world.get_blueprint_library()

# Spawn ego vehicle
vehicle_bp = bp_lib.find('vehicle.lincoln.mkz')
vehicle_bp.set_attribute('role_name', 'ego_vehicle')
spawn_points = world.get_map().get_spawn_points()

vehicle = None
for i, sp in enumerate(spawn_points[5:], start=5):
    try:
        vehicle = world.spawn_actor(vehicle_bp, sp)
        print(f'Vehicle spawned at point {i}: ({sp.location.x:.1f}, {sp.location.y:.1f})')
        break
    except:
        continue

if not vehicle:
    print('Failed to spawn vehicle!')
    exit()

time.sleep(1)

# Attach sensors
sensors = []

gnss_bp = bp_lib.find('sensor.other.gnss')
gnss_bp.set_attribute('sensor_tick', '0.05')
gnss_bp.set_attribute('role_name', 'gnss')
gnss = world.spawn_actor(gnss_bp,
    carla.Transform(carla.Location(x=0, z=2)),
    attach_to=vehicle)
sensors.append(gnss)
print('GNSS attached')

imu_bp = bp_lib.find('sensor.other.imu')
imu_bp.set_attribute('sensor_tick', '0.05')
imu_bp.set_attribute('role_name', 'imu')
imu = world.spawn_actor(imu_bp,
    carla.Transform(carla.Location(x=0, z=1)),
    attach_to=vehicle)
sensors.append(imu)
print('IMU attached')

lidar_bp = bp_lib.find('sensor.lidar.ray_cast')
lidar_bp.set_attribute('channels', '32')
lidar_bp.set_attribute('points_per_second', '100000')
lidar_bp.set_attribute('rotation_frequency', '10')
lidar_bp.set_attribute('range', '50')
lidar_bp.set_attribute('sensor_tick', '0.1')
lidar_bp.set_attribute('role_name', 'lidar')
lidar = world.spawn_actor(lidar_bp,
    carla.Transform(carla.Location(x=0, z=2.5)),
    attach_to=vehicle)
sensors.append(lidar)
print('LiDAR attached')

camera_bp = bp_lib.find('sensor.camera.rgb')
camera_bp.set_attribute('image_size_x', '640')
camera_bp.set_attribute('image_size_y', '480')
camera_bp.set_attribute('fov', '90')
camera_bp.set_attribute('sensor_tick', '0.1')
camera_bp.set_attribute('role_name', 'rgb_front')
camera = world.spawn_actor(camera_bp,
    carla.Transform(carla.Location(x=2, z=1.5),
                    carla.Rotation(pitch=-10)),
    attach_to=vehicle)
sensors.append(camera)
print('Camera attached')

print(f'All {len(sensors)} sensors attached')
time.sleep(1)

# Traffic manager
tm = client.get_trafficmanager(8000)
tm.set_synchronous_mode(False)
tm.set_global_distance_to_leading_vehicle(5.0)
tm.set_random_device_seed(42)
tm.ignore_lights_percentage(vehicle, 0)
tm.ignore_signs_percentage(vehicle, 0)
tm.ignore_vehicles_percentage(vehicle, 0)
tm.auto_lane_change(vehicle, True)
tm.vehicle_percentage_speed_difference(vehicle, 30)
tm.distance_to_leading_vehicle(vehicle, 5.0)
vehicle.set_autopilot(True, 8000)
print('Autopilot enabled!')
print('Keep this terminal open!')

while True:
    try:
        t = vehicle.get_transform()
        vel = vehicle.get_velocity()
        speed = (vel.x**2 + vel.y**2)**0.5 * 3.6
        data = {
            'x': t.location.x, 'y': t.location.y,
            'z': t.location.z, 'yaw': t.rotation.yaw
        }
        with open('/tmp/vehicle_pose.json', 'w') as f:
            json.dump(data, f)
        print(f'Speed: {speed:.1f} km/h  Pos: ({t.location.x:.1f}, {t.location.y:.1f})', end='\r')
    except Exception as e:
        print(f'\nError: {e}')
        break
    time.sleep(0.05)
