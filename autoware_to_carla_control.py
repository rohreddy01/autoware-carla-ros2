import rclpy
from rclpy.node import Node
from autoware_control_msgs.msg import Control
from carla_msgs.msg import CarlaEgoVehicleControl
from ackermann_msgs.msg import AckermannDrive
import math

class AutowareToCARLA(Node):
    def __init__(self):
        super().__init__('autoware_to_carla_control')

        # Subscribe to Autoware control command
        self.sub = self.create_subscription(
            Control,
            '/control/trajectory_follower/control_cmd',
            self.control_callback, 10)

        # Publish Ackermann command for carla_ackermann_control
        self.ackermann_pub = self.create_publisher(
            AckermannDrive,
            '/carla/ego_vehicle/ackermann_cmd', 10)

        self.get_logger().info('Autoware to CARLA control bridge started')
        self.get_logger().info('Subscribed to /control/trajectory_follower/control_cmd')
        self.get_logger().info('Publishing to /carla/ego_vehicle/ackermann_cmd')

    def control_callback(self, msg):
        ackermann = AckermannDrive()
        
        # Lateral control (steering)
        ackermann.steering_angle = msg.lateral.steering_tire_angle
        ackermann.steering_angle_velocity = 0.0
        
        # Longitudinal control (speed/acceleration)
        ackermann.speed = msg.longitudinal.velocity
        ackermann.acceleration = msg.longitudinal.acceleration
        ackermann.jerk = 0.0

        self.ackermann_pub.publish(ackermann)
        
        self.get_logger().debug(
            f'Control: steer={math.degrees(msg.lateral.steering_tire_angle):.1f}deg '
            f'speed={msg.longitudinal.velocity:.1f}m/s '
            f'accel={msg.longitudinal.acceleration:.1f}m/s²')

def main():
    rclpy.init()
    node = AutowareToCARLA()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
