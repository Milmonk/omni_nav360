"""
ROS 2 node: holonomic path following + 360-degree safety filter.

Input
    /nav360/plan          nav_msgs/Path (map frame)
    /omni_camera/scan     sensor_msgs/LaserScan (360 deg visual scan, base_link)
    /nav360/status        std_msgs/String
    /nav360/reset         std_msgs/Empty: stop and release the heading (robot gets moved)
    TF map -> base_link
Output
    /cmd_vel              geometry_msgs/Twist (vx, vy in base_link, wz)
    /nav360/controller_markers   visualization_msgs/MarkerArray

The robot keeps its heading (``heading_mode: fixed``) and translates in any
direction - it never needs to turn towards its sensor.  If the visual scan
gets older than ``scan_timeout`` the robot stops (fail-safe).
"""

import math

from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Path
import numpy as np
from omni_nav360.core.holonomic import (ControllerParams, limit_acceleration,
                                        reference_velocity, rotate, safety_filter,
                                        scan_to_points)
from omni_nav360.ros_utils import spin_node, yaw_from_quaternion
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, Empty, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class HolonomicControllerNode(Node):

    def __init__(self):
        super().__init__('holonomic_controller')
        d = ControllerParams()
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('heading_mode', 'fixed')        # fixed | face_motion
        self.declare_parameter('heading_gain', 1.5)
        self.declare_parameter('max_angular_speed', 1.0)
        self.declare_parameter('scan_timeout', 0.6)
        self.declare_parameter('safety_range', 1.5)
        for name in ('max_speed', 'max_accel', 'lookahead', 'goal_tolerance', 'approach_gain',
                     'robot_radius', 'stop_distance', 'influence_distance', 'repulsion_gain',
                     'brake_decel', 'corridor_margin'):
            self.declare_parameter(name, getattr(d, name))

        g = self.get_parameter
        self.p = ControllerParams(**{k: float(g(k).value) for k in (
            'max_speed', 'max_accel', 'lookahead', 'goal_tolerance', 'approach_gain',
            'robot_radius', 'stop_distance', 'influence_distance', 'repulsion_gain',
            'brake_decel', 'corridor_margin')})
        self.dt = 1.0 / float(g('rate').value)
        self.map_frame = g('map_frame').value
        self.robot_frame = g('robot_frame').value
        self.heading_mode = g('heading_mode').value
        self.heading_gain = float(g('heading_gain').value)
        self.max_wz = float(g('max_angular_speed').value)
        self.scan_timeout = float(g('scan_timeout').value)
        self.safety_range = float(g('safety_range').value)

        self.tf_buffer = Buffer()
        # TF arrives through an internal node spun in its own thread, so waiting for a
        # transform in a callback can never block the delivery of new transforms.
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Path, '/nav360/plan', self.on_path, latched)
        self.create_subscription(String, '/nav360/status', self.on_status, latched)
        self.create_subscription(LaserScan, '/omni_camera/scan', self.on_scan, 10)
        self.create_subscription(Empty, '/nav360/reset', self.on_reset, 5)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/nav360/controller_markers', 5)

        self.path = None
        self.status = ''
        self.obstacles = np.zeros((0, 2))
        self.scan_time = None
        self.v_body = np.zeros(2)
        self.heading_ref = None
        self.create_timer(self.dt, self.step)
        self.get_logger().info(
            f'Holonomic controller: v_max {self.p.max_speed:.2f} m/s, heading mode '
            f'"{self.heading_mode}", 360 deg safety filter active')

    # ------------------------------------------------------------ callbacks
    def on_path(self, msg: Path):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.path = np.asarray(pts) if len(pts) >= 2 else None

    def on_status(self, msg: String):
        self.status = msg.data

    def on_reset(self, _msg: Empty):
        self.path = None
        self.heading_ref = None
        self.v_body = np.zeros(2)

    def on_scan(self, msg: LaserScan):
        angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        self.obstacles = scan_to_points(angles, np.asarray(msg.ranges), self.safety_range)
        self.scan_time = self.get_clock().now()

    # ------------------------------------------------------------ main loop
    def step(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.robot_frame, Time())
        except TransformException:
            return
        pos = np.array([tf.transform.translation.x, tf.transform.translation.y])
        yaw = yaw_from_quaternion(tf.transform.rotation)

        scan_ok = (self.scan_time is not None and
                   (self.get_clock().now() - self.scan_time).nanoseconds * 1e-9
                   < self.scan_timeout)
        target = None
        v_ref_body = np.zeros(2)
        active = self.path is not None and self.status == 'NAVIGATING' and scan_ok
        if active and self.heading_ref is None:
            self.heading_ref = yaw          # the heading the robot keeps during this run
        if active:
            v_ref_map, target, remaining = reference_velocity(self.path, pos, self.p)
            if remaining < self.p.goal_tolerance:
                v_ref_map = np.zeros(2)
            elif np.linalg.norm(v_ref_map) < 0.06:
                v_ref_map = v_ref_map / max(np.linalg.norm(v_ref_map), 1e-6) * 0.06
            v_ref_body = rotate(v_ref_map, -yaw)
        elif self.status == 'NAVIGATING' and not scan_ok:
            self.get_logger().warn('Visual scan missing/stale - stopping (fail-safe)',
                                   throttle_duration_sec=3.0)

        v_safe, report = safety_filter(v_ref_body, self.obstacles, self.p) if active else \
            (v_ref_body, None)
        self.v_body = limit_acceleration(v_safe, self.v_body, self.p.max_accel, self.dt)
        if not active and np.linalg.norm(self.v_body) < 0.02:
            self.v_body = np.zeros(2)

        if self.heading_mode == 'face_motion' and np.linalg.norm(self.v_body) > 0.1:
            self.heading_ref = yaw + math.atan2(self.v_body[1], self.v_body[0])
        wz = 0.0
        if self.heading_ref is not None:
            wz = float(np.clip(self.heading_gain * wrap(self.heading_ref - yaw),
                               -self.max_wz, self.max_wz))

        cmd = Twist()
        cmd.linear.x, cmd.linear.y = float(self.v_body[0]), float(self.v_body[1])
        cmd.angular.z = wz
        self.cmd_pub.publish(cmd)
        self.publish_markers(pos, yaw, target, rotate(self.v_body, yaw), report)

    def publish_markers(self, pos, yaw, target, v_map, report):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def base(ns, mid, mtype):
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = stamp
            m.ns, m.id, m.type = ns, mid, mtype
            m.pose.orientation.w = 1.0
            return m

        arrow = base('velocity', 0, Marker.ARROW)
        speed = float(np.linalg.norm(v_map))
        arrow.points = [Point(x=pos[0], y=pos[1], z=0.3),
                        Point(x=pos[0] + 1.5 * v_map[0], y=pos[1] + 1.5 * v_map[1], z=0.3)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.05, 0.1, 0.12
        arrow.color = ColorRGBA(r=0.1, g=0.9, b=1.0, a=1.0 if speed > 0.02 else 0.0)
        arr.markers.append(arrow)

        look = base('lookahead', 0, Marker.SPHERE)
        if target is not None:
            look.pose.position.x, look.pose.position.y = float(target[0]), float(target[1])
        look.pose.position.z = 0.05
        look.scale.x = look.scale.y = look.scale.z = 0.12
        look.color = ColorRGBA(r=1.0, g=0.85, b=0.0, a=1.0 if target is not None else 0.0)
        arr.markers.append(look)

        ring = base('footprint', 0, Marker.LINE_STRIP)
        danger = report is not None and report.min_clearance < self.p.influence_distance
        ring.color = ColorRGBA(r=1.0, g=0.3, b=0.1, a=0.9) if danger else \
            ColorRGBA(r=0.2, g=1.0, b=0.4, a=0.6)
        ring.scale.x = 0.02
        r = self.p.robot_radius + self.p.stop_distance
        for a in np.linspace(0.0, 2.0 * math.pi, 37):
            ring.points.append(Point(x=pos[0] + r * math.cos(a), y=pos[1] + r * math.sin(a),
                                     z=0.02))
        arr.markers.append(ring)

        text = base('info', 0, Marker.TEXT_VIEW_FACING)
        text.pose.position.x, text.pose.position.y, text.pose.position.z = pos[0], pos[1], 1.1
        text.scale.z = 0.18
        text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        text.text = f'{speed:.2f}m/s'
        arr.markers.append(text)
        self.marker_pub.publish(arr)

    def stop(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    spin_node(HolonomicControllerNode, args, on_shutdown=HolonomicControllerNode.stop)


if __name__ == '__main__':
    main()
