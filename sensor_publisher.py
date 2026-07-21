import carla
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, Imu, PointCloud2, PointField
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
import numpy as np
import math
import time

class CarlaSensorPublisher(Node):
    def __init__(self):
        super().__init__('carla_sensor_publisher')

        self.gnss_pub = self.create_publisher(NavSatFix, '/carla/ego_vehicle/gnss/fix', 10)
        self.imu_pub = self.create_publisher(Imu, '/carla/ego_vehicle/imu', 10)
        self.lidar_pub = self.create_publisher(PointCloud2, '/carla/ego_vehicle/lidar/point_cloud', 10)
        self.odom_pub = self.create_publisher(Odometry, '/carla/ego_vehicle/odometry', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.client = carla.Client('localhost', 4000)
        self.client.set_timeout(10.0)
        self.world = self.client.get_world()

        self.ref_lat = None
        self.ref_lon = None
        self.sensors = []
        self.vehicle = None

        self.setup_sensors()

        # Timer to publish vehicle TF and odometry
        self.create_timer(0.05, self.publish_vehicle_tf)
        self.get_logger().info('All sensors publishing!')

    def setup_sensors(self):
        bp_lib = self.world.get_blueprint_library()
        vehicles = list(self.world.get_actors().filter('vehicle.*'))
        if not vehicles:
            self.get_logger().error('No vehicle found!')
            return

        self.vehicle = vehicles[0]
        self.get_logger().info(f'Attaching to vehicle {self.vehicle.id}')

        for s in self.world.get_actors().filter('sensor.*'):
            s.destroy()
        time.sleep(1)

        # GNSS
        gnss_bp = bp_lib.find('sensor.other.gnss')
        gnss_bp.set_attribute('sensor_tick', '0.05')
        gnss = self.world.spawn_actor(gnss_bp,
            carla.Transform(carla.Location(x=0, z=2)),
            attach_to=self.vehicle)
        gnss.listen(self.gnss_callback)
        self.sensors.append(gnss)
        self.get_logger().info('GNSS attached')

        # IMU
        imu_bp = bp_lib.find('sensor.other.imu')
        imu_bp.set_attribute('sensor_tick', '0.05')
        imu = self.world.spawn_actor(imu_bp,
            carla.Transform(carla.Location(x=0, z=1)),
            attach_to=self.vehicle)
        imu.listen(self.imu_callback)
        self.sensors.append(imu)
        self.get_logger().info('IMU attached')

        # LiDAR
        lidar_bp = bp_lib.find('sensor.lidar.ray_cast')
        lidar_bp.set_attribute('channels', '32')
        lidar_bp.set_attribute('points_per_second', '50000')
        lidar_bp.set_attribute('rotation_frequency', '10')
        lidar_bp.set_attribute('range', '50')
        lidar_bp.set_attribute('sensor_tick', '0.1')
        lidar = self.world.spawn_actor(lidar_bp,
            carla.Transform(carla.Location(x=0, z=2.5)),
            attach_to=self.vehicle)
        lidar.listen(self.lidar_callback)
        self.sensors.append(lidar)
        self.get_logger().info('LiDAR attached')

    def publish_vehicle_tf(self):
        if self.vehicle is None:
            return
        try:
            t = self.vehicle.get_transform()
            now = self.get_clock().now().to_msg()

            # Convert CARLA yaw to quaternion
            yaw = math.radians(-t.rotation.yaw)
            qz = math.sin(yaw / 2)
            qw = math.cos(yaw / 2)

            # map -> ego_vehicle transform
            tf = TransformStamped()
            tf.header.stamp = now
            tf.header.frame_id = 'map'
            tf.child_frame_id = 'ego_vehicle'
            tf.transform.translation.x = t.location.x
            tf.transform.translation.y = -t.location.y
            tf.transform.translation.z = t.location.z
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)

            # ego_vehicle -> lidar transform
            tf2 = TransformStamped()
            tf2.header.stamp = now
            tf2.header.frame_id = 'ego_vehicle'
            tf2.child_frame_id = 'lidar'
            tf2.transform.translation.z = 2.5
            tf2.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(tf2)

            # Publish odometry
            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = 'map'
            odom.child_frame_id = 'ego_vehicle'
            odom.pose.pose.position.x = t.location.x
            odom.pose.pose.position.y = -t.location.y
            odom.pose.pose.position.z = t.location.z
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            vel = self.vehicle.get_velocity()
            odom.twist.twist.linear.x = vel.x
            odom.twist.twist.linear.y = -vel.y
            self.odom_pub.publish(odom)

        except Exception as e:
            self.get_logger().warn(f'TF error: {e}')

    def gnss_callback(self, data):
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'gnss'
        msg.latitude = data.latitude
        msg.longitude = data.longitude
        msg.altitude = data.altitude
        msg.status.status = 0
        msg.position_covariance_type = 0
        self.gnss_pub.publish(msg)

    def imu_callback(self, data):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu'
        msg.linear_acceleration.x = data.accelerometer.x
        msg.linear_acceleration.y = data.accelerometer.y
        msg.linear_acceleration.z = data.accelerometer.z
        msg.angular_velocity.x = data.gyroscope.x
        msg.angular_velocity.y = data.gyroscope.y
        msg.angular_velocity.z = data.gyroscope.z
        self.imu_pub.publish(msg)

    def lidar_callback(self, data):
        points = np.frombuffer(data.raw_data, dtype=np.float32)
        points = points.reshape(-1, 4)
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'lidar'
        msg.height = 1
        msg.width = len(points)
        msg.fields = [
            PointField(name='x', offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,  datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = True
        msg.data = bytes(data.raw_data)
        self.lidar_pub.publish(msg)

def main():
    rclpy.init()
    node = CarlaSensorPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
