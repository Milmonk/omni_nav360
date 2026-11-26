"""
ROS 2 node: log-odds occupancy mapping from the 360-degree visual scan.

Input
    /omni_camera/scan   sensor_msgs/LaserScan (360 deg, from the camera)
    TF map -> base_link
    /nav360/reset       std_msgs/Empty: forget the map (a new run starts)
Output
    /map                nav_msgs/OccupancyGrid (transient local)
"""

from array import array
import math

from nav_msgs.msg import OccupancyGrid
import numpy as np
from omni_nav360.core.occupancy import LogOddsGrid
from omni_nav360.core.planning import GridSpec
from omni_nav360.ros_utils import spin_node, yaw_from_quaternion
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformException, TransformListener


class OccupancyMapperNode(Node):

    def __init__(self):
        super().__init__('occupancy_mapper')
        self.declare_parameter('scan_topic', '/omni_camera/scan')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('size_x', 21.0)
        self.declare_parameter('size_y', 14.0)
        self.declare_parameter('trusted_range', 4.5)
        self.declare_parameter('log_odds_occupied', 0.9)
        self.declare_parameter('log_odds_free', -0.35)
        self.declare_parameter('publish_period', 0.5)

        g = self.get_parameter
        res = float(g('resolution').value)
        sx, sy = float(g('size_x').value), float(g('size_y').value)
        spec = GridSpec(-sx / 2.0, -sy / 2.0, res, int(math.ceil(sx / res)),
                        int(math.ceil(sy / res)))
        self.grid_args = (spec, float(g('log_odds_occupied').value),
                          float(g('log_odds_free').value))
        self.grid = LogOddsGrid(*self.grid_args)
        self.reset_stamp = 0.0
        self.map_frame = g('map_frame').value
        self.trusted_range = float(g('trusted_range').value)

        self.tf_buffer = Buffer()
        # TF arrives through an internal node spun in its own thread, so waiting for a
        # transform in a callback can never block the delivery of new transforms.
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)
        self.create_subscription(LaserScan, g('scan_topic').value, self.on_scan, 10)
        self.create_subscription(Empty, '/nav360/reset', self.on_reset, 5)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.create_timer(float(g('publish_period').value), self.publish_map)
        self.scans = 0
        self.dropped = 0
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f'Occupancy mapper: {spec.width}x{spec.height} cells @ {res:.2f} m, '
            f'trusted range {self.trusted_range:.1f} m')

    def on_reset(self, _msg: Empty):
        """Start an empty map; scans taken before this moment are not used any more."""
        self.grid = LogOddsGrid(*self.grid_args)
        self.scans = 0
        self.reset_stamp = self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, scan: LaserScan):
        if scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9 < self.reset_stamp:
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, scan.header.frame_id,
                                                 Time.from_msg(scan.header.stamp),
                                                 timeout=Duration(seconds=0.1))
        except TransformException as exc:
            self.dropped += 1
            self.get_logger().warn(f'No pose for scan: {exc}', throttle_duration_sec=5.0)
            return
        t = tf.transform.translation
        pose = (t.x, t.y, yaw_from_quaternion(tf.transform.rotation))
        n = len(scan.ranges)
        angles = scan.angle_min + np.arange(n) * scan.angle_increment
        self.grid.integrate_scan(pose, angles, np.asarray(scan.ranges), self.trusted_range)
        self.scans += 1

    def report(self):
        known = float(self.grid.observed.mean()) * 100.0
        self.get_logger().info(f'map: {self.scans} scans fused, {self.dropped} dropped, '
                               f'{known:.1f} % of the area observed')

    def publish_map(self):
        if self.scans == 0:
            return
        spec = self.grid.spec
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.info.resolution = float(spec.resolution)
        msg.info.width = spec.width
        msg.info.height = spec.height
        msg.info.origin.position.x = float(spec.origin_x)
        msg.info.origin.position.y = float(spec.origin_y)
        msg.info.origin.orientation.w = 1.0
        msg.data = array('b', self.grid.to_occupancy_data().tobytes())
        self.map_pub.publish(msg)


def main(args=None):
    spin_node(OccupancyMapperNode, args)


if __name__ == '__main__':
    main()
