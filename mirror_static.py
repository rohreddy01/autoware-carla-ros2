import sys, time, json
sys.path.insert(0, '/home/umd-user/carla_0.9.15/PythonAPI/carla_extracted')
import carla

client = carla.Client('localhost', 2000)
client.set_timeout(10.0)
world = client.get_world()

for v in world.get_actors().filter('vehicle.*'):
    v.destroy()
time.sleep(1)

bp_lib = world.get_blueprint_library()
vehicle_bp = bp_lib.filter('vehicle.tesla.model3')[0]

while True:
    try:
        with open('/tmp/vehicle_pose.json', 'r') as f:
            data = json.load(f)
        break
    except:
        time.sleep(0.5)

start = carla.Transform(
    carla.Location(x=data['x'], y=data['y'], z=data['z']+0.5),
    carla.Rotation(yaw=data['yaw'])
)
mirror = world.spawn_actor(vehicle_bp, start)
print(f'Mirror spawned: {mirror.id}')
print('Camera NOT following — static view to save VRAM')

while True:
    try:
        with open('/tmp/vehicle_pose.json', 'r') as f:
            data = json.load(f)
        mirror.set_transform(carla.Transform(
            carla.Location(x=data['x'], y=data['y'], z=data['z']+0.1),
            carla.Rotation(yaw=data['yaw'])
        ))
    except:
        pass
    time.sleep(0.05)
