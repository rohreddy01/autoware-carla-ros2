import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
import carla
import math

class TrajectoryGenerator(Node):
    def __init__(self):
        super().__init__('trajectory_generator')
        
        self.traj_pub = self.create_publisher(
            Trajectory, '/planning/trajectory', 10)
        
        self.odom_sub = self.create_subscription(
            Odometry, '/ekf_odom',
            self.odom_callback, 10)

        self.client = carla.Client('localhost', 4000)
        self.client.set_timeout(5.0)
        self.world = self.client.get_world()

        self.create_timer(0.1, self.publish_trajectory)
        self.current_odom = None
        self.get_logger().info('Trajectory generator started')

    def odom_callback(self, msg):
        self.current_odom = msg

    def publish_trajectory(self):
        if self.current_odom is None:
            return

        try:
            vehicles = list(self.world.get_actors().filter('vehicle.*'))
            if not vehicles:
                return

            vehicle = vehicles[0]
            t = vehicle.get_transform()
            
            # Get waypoints ahead of the vehicle from CARLA's map
            carla_map = self.world.get_map()
            current_wp = carla_map.get_waypoint(t.location)
            
            # Generate next 50 waypoints
            waypoints = [current_wp]
            wp = current_wp
            for _ in range(50):
                next_wps = wp.next(2.0)  # 2 meter spacing
                if not next_wps:
                    break
                wp = next_wps[0]
                waypoints.append(wp)

            # Convert to Autoware Trajectory message
            traj = Trajectory()
            traj.header.stamp = self.get_clock().now().to_msg()
            traj.header.frame_id = 'map'

            for wp in waypoints:
                point = TrajectoryPoint()
                point.pose.position.x = wp.transform.location.x
                point.pose.position.y = -wp.transform.location.y  # flip Y
                point.pose.position.z = wp.transform.location.z
                
                # Convert yaw to quaternion
                yaw = math.radians(-wp.transform.rotation.yaw)
                point.pose.orientation.z = math.sin(yaw / 2)
                point.pose.orientation.w = math.cos(yaw / 2)
                
                # Target speed
                point.longitudinal_velocity_mps = 5.0  # 5 m/s = 18 km/h
                point.lateral_velocity_mps = 0.0
                point.heading_rate_rps = 0.0

                traj.points.append(point)

            self.traj_pub.publish(traj)

        except Exception as e:
            self.get_logger().warn(f'Error: {e}')

def main():
    rclpy.init()
    node = TrajectoryGenerator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
