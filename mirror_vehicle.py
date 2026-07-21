import sys, math, time, json
sys.path.insert(0, '/home/umd-user/carla_0.9.15/PythonAPI/carla_extracted')
import carla

client = carla.Client('localhost', 2000)
client.set_timeout(10.0)
world = client.get_world()

for v in world.get_actors().filter('vehicle.*'):
    v.destroy()
time.sleep(1)

# Wait for pose file
print('Waiting for vehicle position...')
while True:
    try:
        with open('/tmp/vehicle_pose.json', 'r') as f:
            data = json.load(f)
        break
    except:
        time.sleep(0.5)

bp_lib = world.get_blueprint_library()
vehicle_bp = bp_lib.filter('vehicle.tesla.model3')[0]
start = carla.Transform(
    carla.Location(x=data['x'], y=data['y'], z=data['z']+0.5),
    carla.Rotation(yaw=data['yaw'])
)
mirror = world.spawn_actor(vehicle_bp, start)
print(f'Mirror vehicle spawned: {mirror.id}')

spectator = world.get_spectator()

while True:
    try:
        with open('/tmp/vehicle_pose.json', 'r') as f:
            data = json.load(f)

        x, y, z, yaw = data['x'], data['y'], data['z'], data['yaw']

        mirror.set_transform(carla.Transform(
            carla.Location(x=x, y=y, z=z+0.1),
            carla.Rotation(yaw=yaw)
        ))

        yaw_rad = math.radians(yaw)
        cam_x = x - 8 * math.cos(yaw_rad)
        cam_y = y - 8 * math.sin(yaw_rad)
        spectator.set_transform(carla.Transform(
            carla.Location(x=cam_x, y=cam_y, z=z+5),
            carla.Rotation(pitch=-20, yaw=yaw)
        ))
    except Exception as e:
        pass
    time.sleep(0.05)
