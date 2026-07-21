import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
import math

class GnssToOdom(Node):
    def __init__(self):
        super().__init__('gnss_to_odom')
        self.odom_pub = self.create_publisher(
            Odometry, '/carla/ego_vehicle/odometry', 10)
        self.sub = self.create_subscription(
            NavSatFix, '/carla/ego_vehicle/gnss/fix',
            self.gnss_callback, 10)
        self.ref_lat = None
        self.ref_lon = None
        self.get_logger().info('GNSS to Odometry converter started')

    def gnss_callback(self, msg):
        if self.ref_lat is None:
            self.ref_lat = msg.latitude
            self.ref_lon = msg.longitude
            self.get_logger().info(
                f'Reference point set: {self.ref_lat:.6f}, {self.ref_lon:.6f}')
            return
        R = 6371000.0
        dlat = math.radians(msg.latitude - self.ref_lat)
        dlon = math.radians(msg.longitude - self.ref_lon)
        x = dlon * R * math.cos(math.radians(self.ref_lat))
        y = dlat * R
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'map'
        odom.child_frame_id = 'ego_vehicle'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = msg.altitude
        odom.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(odom)

def main():
    rclpy.init()
    node = GnssToOdom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
