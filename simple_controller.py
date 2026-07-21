import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from carla_msgs.msg import CarlaEgoVehicleControl
import carla
import math

# Good spawn points spread across Town10HD - indices from the spawn list
GOOD_SPAWN_INDICES = [6, 8, 17, 19, 21, 24, 26, 28]

class SimplePursuitController(Node):
    def __init__(self):
        super().__init__('simple_pursuit_controller')

        self.control_pub = self.create_publisher(
            CarlaEgoVehicleControl,
            '/carla/ego_vehicle/vehicle_control_cmd', 10)

        self.odom_sub = self.create_subscription(
            Odometry, '/ekf_odom', self.odom_callback, 10)

        self.client = carla.Client('localhost', 4000)
        self.client.set_timeout(5.0)
        self.world = self.client.get_world()
        self.carla_map = self.world.get_map()
        self.spawn_points = self.world.get_map().get_spawn_points()

        self.current_odom = None
        self.lookahead_distance = 8.0
        self.target_speed = 5.0
        self.wheelbase = 2.85

        self.state = 'DRIVING'
        self.stuck_timer = 0
        self.stuck_threshold = 100
        self.reverse_cycles = 0
        self.reverse_max = 40

        # Spawn point cycling
        self.spawn_index = 0
        self.total_crashes = 0

        self.create_timer(0.05, self.control_loop)
        self.get_logger().info('Simple Pure Pursuit Controller started!')
        self.get_logger().info(
            f'Using {len(GOOD_SPAWN_INDICES)} good spawn points')

    def odom_callback(self, msg):
        self.current_odom = msg

    def check_traffic_light(self, vehicle):
        try:
            if vehicle.is_at_traffic_light():
                tl = vehicle.get_traffic_light()
                if tl is not None:
                    state = tl.get_state()
                    if state == carla.TrafficLightState.Red or \
                       state == carla.TrafficLightState.Yellow:
                        return True
        except:
            pass
        return False

    def teleport_to_next_spawn(self, vehicle):
        self.total_crashes += 1
        # Cycle through good spawn points
        idx = GOOD_SPAWN_INDICES[
            self.spawn_index % len(GOOD_SPAWN_INDICES)]
        self.spawn_index += 1

        sp = self.spawn_points[idx]
        try:
            vehicle.set_transform(sp)
            self.get_logger().warn(
                f'Crash #{self.total_crashes} — '
                f'Teleported to spawn {idx}: '
                f'({sp.location.x:.1f}, {sp.location.y:.1f})')
        except Exception as e:
            self.get_logger().warn(f'Teleport failed: {e}')

    def control_loop(self):
        if self.current_odom is None:
            return
        try:
            x = self.current_odom.pose.pose.position.x
            y = self.current_odom.pose.pose.position.y
            q = self.current_odom.pose.pose.orientation
            yaw = math.atan2(
                2*(q.w*q.z + q.x*q.y),
                1 - 2*(q.y*q.y + q.z*q.z))
            vx = self.current_odom.twist.twist.linear.x
            vy = self.current_odom.twist.twist.linear.y
            speed = math.sqrt(vx**2 + vy**2)

            vehicles = list(self.world.get_actors().filter('vehicle.*'))
            if not vehicles:
                return
            vehicle = vehicles[0]

            at_red_light = self.check_traffic_light(vehicle)

            # REVERSING state
            if self.state == 'REVERSING':
                self.reverse_cycles += 1
                if self.reverse_cycles > 10 and speed < 0.3:
                    self.teleport_to_next_spawn(vehicle)
                    self.state = 'DRIVING'
                    self.reverse_cycles = 0
                    self.stuck_timer = 0
                    return

                cmd = CarlaEgoVehicleControl()
                cmd.throttle = 0.7
                cmd.steer = 0.3
                cmd.brake = 0.0
                cmd.reverse = True
                cmd.hand_brake = False
                self.control_pub.publish(cmd)
                self.get_logger().info(
                    f'REVERSING... {self.reverse_max - self.reverse_cycles} left',
                    throttle_duration_sec=0.5)

                if self.reverse_cycles >= self.reverse_max:
                    self.state = 'DRIVING'
                    self.reverse_cycles = 0
                    self.stuck_timer = 0
                return

            # RED LIGHT
            if at_red_light:
                self.stuck_timer = 0
                cmd = CarlaEgoVehicleControl()
                cmd.throttle = 0.0
                cmd.brake = 0.5
                cmd.steer = 0.0
                cmd.reverse = False
                self.control_pub.publish(cmd)
                self.get_logger().info(
                    'Red light — waiting...',
                    throttle_duration_sec=2.0)
                return

            # Stuck detection
            if speed < 0.5:
                self.stuck_timer += 1
                if self.stuck_timer > self.stuck_threshold:
                    self.state = 'REVERSING'
                    self.reverse_cycles = 0
                    return
            else:
                self.stuck_timer = 0

            # Pure pursuit
            carla_loc = carla.Location(x=x, y=-y, z=0.5)
            current_wp = self.carla_map.get_waypoint(carla_loc)

            lookahead_wp = None
            wp = current_wp
            dist = 0.0
            while dist < self.lookahead_distance:
                next_wps = wp.next(1.0)
                if not next_wps:
                    break
                wp = next_wps[0]
                dist += 1.0
                lookahead_wp = wp

            if lookahead_wp is None:
                return

            lx = lookahead_wp.transform.location.x
            ly = -lookahead_wp.transform.location.y
            dx = lx - x
            dy = ly - y
            local_x =  dx * math.cos(yaw) + dy * math.sin(yaw)
            local_y = -dx * math.sin(yaw) + dy * math.cos(yaw)

            L = math.sqrt(dx**2 + dy**2)
            if L < 0.1:
                return

            curvature = 2.0 * local_y / (L * L)
            steering = math.atan(curvature * self.wheelbase)
            steering = max(-0.7, min(0.7, steering))

            speed_error = self.target_speed - speed
            throttle = max(0.0, min(1.0, 0.3 + 0.1 * speed_error))
            brake = 0.0
            if speed_error < -1.0:
                throttle = 0.0
                brake = 0.3

            cmd = CarlaEgoVehicleControl()
            cmd.throttle = float(throttle)
            cmd.steer = float(-steering)
            cmd.brake = float(brake)
            cmd.hand_brake = False
            cmd.reverse = False
            self.control_pub.publish(cmd)

            self.get_logger().info(
                f'Speed: {speed*3.6:.1f}km/h '
                f'Steer: {math.degrees(steering):.1f}° '
                f'Throttle: {throttle:.2f} '
                f'Light: {"RED" if at_red_light else "GO"} '
                f'Crashes: {self.total_crashes}',
                throttle_duration_sec=0.5)

        except Exception as e:
            self.get_logger().warn(f'Error: {e}')

def main():
    rclpy.init()
    node = SimplePursuitController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
