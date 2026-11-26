"""
ROS 2 node: mission handling and global path planning (A* on the visual map).

Input
    /map                  nav_msgs/OccupancyGrid built from the 360-degree camera
    /goal_pose            geometry_msgs/PoseStamped (RViz "2D Goal Pose" or the supervisor)
    /nav360/reset         std_msgs/Empty: drop the path and wait for the next goal
    TF map -> base_link
Output
    /nav360/plan          nav_msgs/Path  (published whenever a new path is adopted)
    /nav360/costmap       nav_msgs/OccupancyGrid (inflated planning costmap)
    /nav360/status        std_msgs/String
                          IDLE | WAITING_FOR_MAP | NAVIGATING | NO_PATH | GOAL_REACHED
    /nav360/goal          geometry_msgs/PoseStamped (transient local)

The planner re-plans periodically and immediately when the current path
becomes blocked by newly observed obstacles.  To avoid oscillating between
equivalent routes, a new path is only adopted if it is clearly cheaper than
the rest of the current one (hysteresis).
"""

from array import array
import math
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
from omni_nav360.core.geometry import DEFAULT_GOAL
from omni_nav360.core.planning import (build_costmap, densify, downsample_occupancy, GridSpec,
                                       path_length, plan, polyline_cost)
from omni_nav360.ros_utils import spin_node
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener


class GlobalPlannerNode(Node):

    def __init__(self):
        super().__init__('global_planner')
        self.declare_parameter('goal_x', DEFAULT_GOAL[0])
        self.declare_parameter('goal_y', DEFAULT_GOAL[1])
        self.declare_parameter('autostart', True)       # drive to (goal_x, goal_y) at start-up
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('robot_radius', 0.22)
        self.declare_parameter('safety_margin', 0.12)
        self.declare_parameter('min_margin', 0.04)
        self.declare_parameter('narrow_cost', 40.0)
        self.declare_parameter('cost_scale', 6.0)
        self.declare_parameter('cost_decay', 0.3)
        self.declare_parameter('planning_resolution', 0.1)
        self.declare_parameter('occupied_threshold', 65)
        self.declare_parameter('unknown_cost', 0.4)
        self.declare_parameter('replan_period', 1.0)
        self.declare_parameter('goal_tolerance', 0.05)
        self.declare_parameter('path_spacing', 0.1)
        self.declare_parameter('switch_ratio', 0.85)

        g = self.get_parameter
        self.map_frame = g('map_frame').value
        self.robot_frame = g('robot_frame').value
        self.goal = (float(g('goal_x').value), float(g('goal_y').value))
        self.robot_radius = float(g('robot_radius').value)
        self.safety_margin = float(g('safety_margin').value)
        self.min_margin = float(g('min_margin').value)
        self.narrow_cost = float(g('narrow_cost').value)
        self.cost_scale = float(g('cost_scale').value)
        self.cost_decay = float(g('cost_decay').value)
        self.plan_res = float(g('planning_resolution').value)
        self.occ_thr = int(g('occupied_threshold').value)
        self.unknown_cost = float(g('unknown_cost').value)
        self.replan_period = float(g('replan_period').value)
        self.goal_tolerance = float(g('goal_tolerance').value)
        self.path_spacing = float(g('path_spacing').value)
        self.switch_ratio = float(g('switch_ratio').value)

        self.tf_buffer = Buffer()
        # TF arrives through an internal node spun in its own thread, so waiting for a
        # transform in a callback can never block the delivery of new transforms.
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_subscription(Empty, '/nav360/reset', self.on_reset, 5)
        self.plan_pub = self.create_publisher(Path, '/nav360/plan', latched)
        self.costmap_pub = self.create_publisher(OccupancyGrid, '/nav360/costmap', latched)
        self.status_pub = self.create_publisher(String, '/nav360/status', latched)
        self.goal_pub = self.create_publisher(PoseStamped, '/nav360/goal', latched)

        self.map_msg = None
        self.map_dirty = False
        self.path = None                     # list of (x, y) in map frame
        self.status = ''
        self.last_plan_time = -math.inf
        self.plans = 0
        self.active = bool(g('autostart').value)
        self.set_status('WAITING_FOR_MAP' if self.active else 'IDLE')
        self.publish_goal()
        self.create_timer(0.2, self.step)
        self.get_logger().info(f'Global planner ready, goal = ({self.goal[0]:.2f}, '
                               f'{self.goal[1]:.2f}) in frame "{self.map_frame}"')

    # ------------------------------------------------------------ callbacks
    def on_map(self, msg: OccupancyGrid):
        self.map_msg = msg
        self.map_dirty = True

    def on_goal(self, msg: PoseStamped):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.path = None
        self.map_msg = None                  # plan only on a map received after the goal
        self.active = True
        self.last_plan_time = -math.inf
        self.get_logger().info(f'New goal received: ({self.goal[0]:.2f}, {self.goal[1]:.2f})')
        self.publish_goal()
        self.set_status('WAITING_FOR_MAP')

    def on_reset(self, _msg: Empty):
        """Stop navigating and forget the map and the path (the world is being changed)."""
        self.active = False
        self.path = None
        self.map_msg = None
        self.plans = 0
        self.publish_path([])
        self.set_status('IDLE')

    # --------------------------------------------------------------- helpers
    def set_status(self, status: str):
        if status != self.status:
            self.status = status
            self.get_logger().info(f'Mission status: {status}')
        self.status_pub.publish(String(data=status))

    def publish_goal(self):
        msg = PoseStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = self.goal
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)

    def robot_position(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.robot_frame, Time())
        except TransformException:
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    def build_costmap(self):
        info = self.map_msg.info
        data = np.asarray(self.map_msg.data, dtype=np.int8).reshape(info.height, info.width)
        factor = max(1, int(round(self.plan_res / info.resolution)))
        occupied, unknown = downsample_occupancy(data, factor, self.occ_thr)
        res = info.resolution * factor
        spec = GridSpec(info.origin.position.x, info.origin.position.y, res,
                        occupied.shape[1], occupied.shape[0])
        cost, _ = build_costmap(occupied, res, self.robot_radius, self.safety_margin,
                                self.cost_scale, self.cost_decay, unknown, self.unknown_cost,
                                self.min_margin, self.narrow_cost)
        self.publish_costmap(cost, unknown, spec)
        return cost, spec

    def publish_costmap(self, cost, unknown, spec):
        """Publish the costmap for RViz: 0 free .. 98 near, 99 narrow zone, 100 lethal."""
        narrow = np.isfinite(cost) & (cost >= self.narrow_cost)
        vis = np.where(np.isfinite(cost), (cost - 1.0) / (self.cost_scale + self.unknown_cost)
                       * 90.0, 100.0)
        vis = np.clip(np.rint(vis), 0, 100).astype(np.int8)
        vis[np.isfinite(cost)] = np.minimum(vis[np.isfinite(cost)], 98)
        vis[vis < 15] = 0                            # open space stays transparent
        vis[unknown & np.isfinite(cost)] = 0         # unexplored: shown by the map layer
        vis[narrow] = 99
        msg = OccupancyGrid()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(spec.resolution)
        msg.info.width, msg.info.height = spec.width, spec.height
        msg.info.origin.position.x = float(spec.origin_x)
        msg.info.origin.position.y = float(spec.origin_y)
        msg.info.origin.orientation.w = 1.0
        msg.data = array('b', vis.tobytes())
        self.costmap_pub.publish(msg)

    def remaining_current_path(self, robot):
        if not self.path:
            return None
        pts = np.asarray(self.path)
        i = int(np.argmin(np.linalg.norm(pts - np.asarray(robot), axis=1)))
        return [tuple(robot)] + [tuple(p) for p in pts[i + 1:]]

    def publish_path(self, points):
        msg = Path()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.plan_pub.publish(msg)

    # ------------------------------------------------------------ main loop
    def step(self):
        robot = self.robot_position()
        if not self.active or robot is None or self.map_msg is None:
            return
        if math.dist(robot, self.goal) < self.goal_tolerance:
            self.active = False
            self.path = None
            self.publish_path([])
            self.set_status('GOAL_REACHED')
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        periodic = now - self.last_plan_time >= self.replan_period
        if not (periodic or self.map_dirty):
            return
        self.map_dirty = False
        cost, spec = self.build_costmap()
        current = self.remaining_current_path(robot)
        cur_cost, cur_blocked = (polyline_cost(current, cost, spec) if current
                                 else (math.inf, True))
        if not periodic and not cur_blocked:
            return                                   # map changed but path still fine

        t0 = time.perf_counter()
        new = plan(cost, spec, robot, self.goal)
        dt_ms = 1000.0 * (time.perf_counter() - t0)
        self.last_plan_time = now
        if new is None:
            if cur_blocked:
                self.path = None
                self.publish_path([])
                self.set_status('NO_PATH')
                self.get_logger().warn('No collision-free path to the goal (yet) - waiting '
                                       'for more observations', throttle_duration_sec=3.0)
            return
        new = densify(new, self.path_spacing)
        new_cost, _ = polyline_cost(new, cost, spec)
        if cur_blocked or new_cost < self.switch_ratio * cur_cost:
            reason = 'blocked' if (current and cur_blocked) else (
                'initial' if not current else 'cheaper')
            self.path = new
            self.plans += 1
            self.publish_path(new)
            self.get_logger().info(
                f'Plan #{self.plans} ({reason}): {path_length(new):.2f} m, cost '
                f'{new_cost:.1f}, A* {dt_ms:.0f} ms')
        self.set_status('NAVIGATING')


def main(args=None):
    spin_node(GlobalPlannerNode, args)


if __name__ == '__main__':
    main()
