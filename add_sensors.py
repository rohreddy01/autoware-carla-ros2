import carla, time

client = carla.Client('localhost', 4000)
client.set_timeout(10.0)
world = client.get_world()
bp_lib = world.get_blueprint_library()

vehicles = list(world.get_actors().filter('vehicle.*'))
if not vehicles:
    print('No vehicle found!')
    exit()

vehicle = vehicles[0]
print(f'Attaching sensors to vehicle: {vehicle.id}')

# Destroy existing sensors
for s in world.get_actors().filter('sensor.*'):
    s.destroy()
time.sleep(1)

sensors = []

# GNSS
gnss_bp = bp_lib.find('sensor.other.gnss')
gnss_bp.set_attribute('sensor_tick', '0.05')
gnss_bp.set_attribute('role_name', 'gnss')
gnss = world.spawn_actor(gnss_bp,
    carla.Transform(carla.Location(x=0, z=2)),
    attach_to=vehicle)
sensors.append(gnss)
print('GNSS attached')

# IMU
imu_bp = bp_lib.find('sensor.other.imu')
imu_bp.set_attribute('sensor_tick', '0.05')
imu_bp.set_attribute('role_name', 'imu')
imu = world.spawn_actor(imu_bp,
    carla.Transform(carla.Location(x=0, z=1)),
    attach_to=vehicle)
sensors.append(imu)
print('IMU attached')

# LiDAR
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

# RGB Camera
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
print('RGB Camera attached')

print(f'\nAll {len(sensors)} sensors attached: {[s.id for s in sensors]}')
print('Keep this terminal open!')

while True:
    time.sleep(1)
