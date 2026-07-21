import carla
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
import math
import time

class CarlaPosePublisher(Node):
    def __init__(self):
        super().__init__('carla_pose_publisher')

        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/in_pose_with_covariance', 10)
        self.twist_pub = self.create_publisher(
            TwistWithCovarianceStamped,
            '/in_twist_with_covariance', 10)

        self.client = carla.Client('localhost', 4000)
        self.client.set_timeout(10.0)
        self.world = self.client.get_world()
        self.vehicle = None

        # Get vehicle
        vehicles = list(self.world.get_actors().filter('vehicle.*'))
        if vehicles:
            self.vehicle = vehicles[0]
            self.get_logger().info(f'Found vehicle: {self.vehicle.id}')
        else:
            self.get_logger().error('No vehicle found!')

        self.create_timer(0.05, self.publish_pose)
        self.get_logger().info('Carla pose publisher started')

    def publish_pose(self):
        if self.vehicle is None:
            return
        try:
            t = self.vehicle.get_transform()
            vel = self.vehicle.get_velocity()
            now = self.get_clock().now().to_msg()

            # Convert yaw to quaternion
            yaw = math.radians(-t.rotation.yaw)
            pitch = math.radians(-t.rotation.pitch)
            roll = math.radians(t.rotation.roll)

            cy = math.cos(yaw * 0.5)
            sy = math.sin(yaw * 0.5)
            cp = math.cos(pitch * 0.5)
            sp = math.sin(pitch * 0.5)
            cr = math.cos(roll * 0.5)
            sr = math.sin(roll * 0.5)

            qw = cr * cp * cy + sr * sp * sy
            qx = sr * cp * cy - cr * sp * sy
            qy = cr * sp * cy + sr * cp * sy
            qz = cr * cp * sy - sr * sp * cy

            # Publish PoseWithCovariance
            pose_msg = PoseWithCovarianceStamped()
            pose_msg.header.stamp = now
            pose_msg.header.frame_id = 'map'
            pose_msg.pose.pose.position.x = t.location.x
            pose_msg.pose.pose.position.y = -t.location.y
            pose_msg.pose.pose.position.z = t.location.z
            pose_msg.pose.pose.orientation.x = qx
            pose_msg.pose.pose.orientation.y = qy
            pose_msg.pose.pose.orientation.z = qz
            pose_msg.pose.pose.orientation.w = qw
            # Covariance (diagonal)
            pose_msg.pose.covariance[0]  = 0.1   # x
            pose_msg.pose.covariance[7]  = 0.1   # y
            pose_msg.pose.covariance[14] = 0.1   # z
            pose_msg.pose.covariance[21] = 0.01  # roll
            pose_msg.pose.covariance[28] = 0.01  # pitch
            pose_msg.pose.covariance[35] = 0.01  # yaw
            self.pose_pub.publish(pose_msg)

            # Publish TwistWithCovariance
            twist_msg = TwistWithCovarianceStamped()
            twist_msg.header.stamp = now
            twist_msg.header.frame_id = 'ego_vehicle'
            speed = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
            twist_msg.twist.twist.linear.x = speed
            twist_msg.twist.twist.linear.y = 0.0
            twist_msg.twist.twist.linear.z = 0.0
            twist_msg.twist.covariance[0]  = 0.1  # vx
            twist_msg.twist.covariance[7]  = 0.1  # vy
            twist_msg.twist.covariance[35] = 0.01 # wz
            self.twist_pub.publish(twist_msg)

        except Exception as e:
            self.get_logger().warn(f'Error: {e}')

def main():
    rclpy.init()
    node = CarlaPosePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
