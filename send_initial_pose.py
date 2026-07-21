import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
import carla
import math
import time

class InitialPoseSender(Node):
    def __init__(self):
        super().__init__('initial_pose_sender')
        self.pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        
        self.client = carla.Client('localhost', 4000)
        self.client.set_timeout(5.0)
        self.world = self.client.get_world()
        
        self.create_timer(1.0, self.send_pose)
        self.count = 0
        self.get_logger().info('Sending initial pose every 1 second...')

    def send_pose(self):
        try:
            vehicles = list(self.world.get_actors().filter('vehicle.*'))
            if not vehicles:
                return
            
            v = vehicles[0]
            t = v.get_transform()
            
            yaw = math.radians(-t.rotation.yaw)
            qz = math.sin(yaw / 2)
            qw = math.cos(yaw / 2)
            
            msg = PoseWithCovarianceStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            msg.pose.pose.position.x = t.location.x
            msg.pose.pose.position.y = -t.location.y
            msg.pose.pose.position.z = t.location.z
            msg.pose.pose.orientation.z = qz
            msg.pose.pose.orientation.w = qw
            msg.pose.covariance[0]  = 0.25
            msg.pose.covariance[7]  = 0.25
            msg.pose.covariance[35] = 0.069
            
            self.pub.publish(msg)
            self.count += 1
            self.get_logger().info(
                f'Sent pose #{self.count}: x={t.location.x:.1f} y={-t.location.y:.1f}')
            
        except Exception as e:
            self.get_logger().warn(f'Error: {e}')

def main():
    rclpy.init()
    node = InitialPoseSender()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
