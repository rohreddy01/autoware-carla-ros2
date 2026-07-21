import carla, time

client = carla.Client('localhost', 4000)
client.set_timeout(5.0)
world = client.get_world()

vehicles = list(world.get_actors().filter('vehicle.*'))
if not vehicles:
    print('No vehicle found!')
    exit()

vehicle = vehicles[0]
print(f'Vehicle: {vehicle.id} {vehicle.type_id}')

# Disable CARLA autopilot
vehicle.set_autopilot(False)
print('CARLA autopilot DISABLED')
print('Autoware now has control via /carla/ego_vehicle/ackermann_cmd')
print('Keep this terminal open to maintain vehicle in world')

while True:
    t = vehicle.get_transform()
    vel = vehicle.get_velocity()
    speed = (vel.x**2 + vel.y**2)**0.5 * 3.6
    print(f'Speed: {speed:.1f} km/h  Pos: ({t.location.x:.1f}, {t.location.y:.1f})', end='\r')
    time.sleep(0.1)
