import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA

class TrajectoryMarker(Node):
    def __init__(self):
        super().__init__('trajectory_marker')
        self.marker_pub = self.create_publisher(
            MarkerArray, '/carla/ego_vehicle/trajectory', 10)
        self.sub = self.create_subscription(
            Odometry, '/carla/ego_vehicle/odometry',
            self.odom_callback, 10)
        self.markers = MarkerArray()
        self.count = 0
        self.get_logger().info('Trajectory marker publisher started')

    def odom_callback(self, msg):
        if self.count % 5 != 0:  # publish every 5th point
            self.count += 1
            return
            
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'trajectory'
        marker.id = self.count
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose = msg.pose.pose
        marker.scale.x = 0.3
        marker.scale.y = 0.3
        marker.scale.z = 0.3
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.lifetime.sec = 0  # keep forever
        self.markers.markers.append(marker)
        self.marker_pub.publish(self.markers)
        self.count += 1

def main():
    rclpy.init()
    node = TrajectoryMarker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
