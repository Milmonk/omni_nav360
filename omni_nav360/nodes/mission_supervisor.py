"""
ROS 2 node: mission supervisor = independent referee + director of the runs.

The navigation stack only uses the camera.  The supervisor stands outside of
it and knows the truth: the real obstacle geometry (from the world generator)
and the real robot pose (from the simulator).

Referee - for every run it measures
    * success (goal reached without any collision) and the stopping error,
    * the real minimum clearance between the robot footprint and any obstacle,
    * travelled distance, time, speed, number of adopted plans,
    * the total heading change (the robot is not supposed to rotate at all),
    * the accuracy of the vision (scan vs. exact ray-cast distances).

Director - one launch can contain several runs (parameter ``runs``).  After a
run it stops the navigation, arranges a new random layout in the running
simulation, puts the robot back to the start with a new heading and starts the
next run.  At the end it prints and stores a summary of the whole session.

Topics
    in   /odom, /omni_camera/scan, /map, /nav360/plan, /nav360/status, /nav360/goal
    out  /nav360/reset (std_msgs/Empty), /goal_pose (geometry_msgs/PoseStamped),
         /nav360/result (JSON), /nav360/trajectory, /nav360/ground_truth,
         /nav360/mission_markers
"""

from datetime import datetime
import json
import math
import os

import cv2
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
from omni_nav360.core.evaluation import RunEvaluator, session_statistics
from omni_nav360.core.geometry import WorldDescription
from omni_nav360.core.planning import GridSpec, path_length
from omni_nav360.core.report import render_mission_report
from omni_nav360.core.world_gen import (generate_world, model_poses, reference_path,
                                        ROBOT_SPAWN_Z)
from omni_nav360.gz_utils import set_model_poses
from omni_nav360.ros_utils import spin_node, yaw_from_quaternion
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, Empty, String
from visualization_msgs.msg import Marker, MarkerArray
import yaml

# Timeline of the change-over between two runs [s of simulated time].
T_REARRANGE = 0.6        # navigation has stopped -> move furniture and robot
T_BEGIN = 2.0            # cameras have seen the new scene -> clear the map, start evaluating
T_GO = 2.5               # send the goal


class MissionSupervisorNode(Node):

    def __init__(self):
        super().__init__('mission_supervisor')
        self.declare_parameter('world_description', '')
        self.declare_parameter('runs', 1)
        self.declare_parameter('start_yaw', 'random')        # 'random' or radians
        self.declare_parameter('robot_radius', 0.22)
        self.declare_parameter('mission_timeout', 180.0)
        self.declare_parameter('results_dir', os.path.expanduser('~/.ros/omni_nav360/results'))
        self.declare_parameter('shutdown_on_finish', False)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('vision_eval_period', 1.0)
        self.declare_parameter('world_name', 'nav360_world')
        self.declare_parameter('robot_model', 'omni_bot')

        g = self.get_parameter
        self.runs = max(1, int(g('runs').value))
        self.start_yaw = str(g('start_yaw').value)
        self.robot_radius = float(g('robot_radius').value)
        self.timeout = float(g('mission_timeout').value)
        self.results_dir = os.path.expanduser(g('results_dir').value)
        self.shutdown_on_finish = bool(g('shutdown_on_finish').value)
        self.map_frame = g('map_frame').value
        self.vision_period = float(g('vision_eval_period').value)
        self.world_name = g('world_name').value
        self.robot_model = g('robot_model').value

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(String, '/nav360/status', self.on_status, latched)
        self.create_subscription(Path, '/nav360/plan', self.on_plan, latched)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/omni_camera/scan', self.on_scan, 10)
        self.create_subscription(PoseStamped, '/nav360/goal', self.on_goal, latched)
        self.reset_pub = self.create_publisher(Empty, '/nav360/reset', 5)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 5)
        self.traj_pub = self.create_publisher(Path, '/nav360/trajectory', 5)
        self.gt_pub = self.create_publisher(MarkerArray, '/nav360/ground_truth', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/nav360/mission_markers', latched)
        self.result_pub = self.create_publisher(String, '/nav360/result', latched)

        self.world = None
        self.results = []
        self.run = 1
        self.phase = 'RUNNING'              # RUNNING | CHANGEOVER | DONE
        self.changeover_start = 0.0
        self.changeover_step = 0
        self.session_tag = datetime.now().strftime('%Y%m%d_%H%M%S')

        path = g('world_description').value
        if path and os.path.isfile(path):
            with open(path) as f:
                description = yaml.safe_load(f)
            self.num_obstacles = description.get('num_obstacles')
            self.begin_run(WorldDescription.from_dict(description),
                           description.get('reference_path_length'))
        else:
            self.get_logger().warn('No world description given - nothing can be evaluated')
            self.evaluator = RunEvaluator([], self.robot_radius)
            self.reset_run_state()
            self.phase = 'DONE'
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'Mission supervisor ready: {self.runs} run(s), ground-truth '
                               f'evaluation, results in {self.results_dir}')

    # ----------------------------------------------------------- run handling
    def reset_run_state(self):
        self.trajectory = Path()
        self.trajectory.header.frame_id = self.map_frame
        self.plans = 0
        self.last_plan = None
        self.map_msg = None
        self.start_time = None
        self.odom_count = 0
        self.last_pose = None
        self.reference_length = None

    def begin_run(self, world: WorldDescription, reference_length=None):
        self.world = world
        self.evaluator = RunEvaluator(world.all_obstacles(), self.robot_radius,
                                      self.vision_period)
        self.reset_run_state()
        if reference_length is None:
            ref = reference_path(world, self.robot_radius)
            reference_length = round(path_length(ref), 3) if ref else None
        self.reference_length = reference_length
        self.goal = tuple(world.goal)
        self.phase = 'RUNNING'
        self.publish_markers()
        self.traj_pub.publish(self.trajectory)

    def finish_run(self, reached: bool, reason: str):
        if self.phase != 'RUNNING':
            return
        duration = self.now() - self.start_time if self.start_time is not None else 0.0
        # A goal clicked in RViz replaces the planned one: no reference path for it.
        goal_changed = math.dist(self.goal, self.world.goal) > 0.01
        summary = self.evaluator.summary(duration,
                                         None if goal_changed else self.reference_length)
        final_error = None
        if self.last_pose is not None:
            final_error = round(math.dist(self.last_pose[:2], self.goal), 3)
        result = {
            'run': self.run,
            'seed': self.world.seed,
            'scene': self.world.scene,
            'success': reached and summary['collisions'] == 0,
            'goal_reached': reached,
            'reason': reason,
            'num_obstacles': len(self.world.placements),
            'final_error_m': final_error,
            **summary,
            'plans': self.plans,
            'start': list(self.world.start),
            'start_yaw_deg': round(math.degrees(self.world.start_yaw), 1),
            'goal': [round(v, 3) for v in self.goal],
            'timestamp': datetime.now().isoformat(timespec='seconds'),
        }
        self.results.append(result)
        self.result_pub.publish(String(data=json.dumps(result)))
        os.makedirs(self.results_dir, exist_ok=True)
        base = os.path.join(self.results_dir, f'run_{self.world.scene}_seed{self.world.seed}_'
                                              f'{self.session_tag}')
        with open(base + '.json', 'w') as f:
            json.dump(result, f, indent=2)
        self.save_report_image(base + '.png', result)
        line = '=' * 66
        self.get_logger().info(
            f'\n{line}\n  RUN {self.run}/{self.runs} (seed {self.world.seed}): '
            f'{"SUCCESS" if result["success"] else "FAILED"}  ({reason})\n{line}\n'
            f'  collisions            : {result["collisions"]}\n'
            f'  min. real clearance   : {result["min_clearance_m"]} m\n'
            f'  time                  : {result["time_s"]} s\n'
            f'  travelled distance    : {result["distance_m"]} m (reference '
            f'{result["reference_path_m"]} m, efficiency {result["path_efficiency"]})\n'
            f'  mean / max speed      : {result["mean_speed_mps"]} / '
            f'{result["max_speed_mps"]} m/s\n'
            f'  stopping error        : {final_error} m\n'
            f'  total heading change  : {result["total_rotation_deg"]} deg '
            f'(start heading {result["start_yaw_deg"]} deg)\n'
            f'  plans adopted         : {self.plans}\n'
            f'  vision range error    : MAE {result.get("vision_range_mae_m")} m, '
            f'95 % < {result.get("vision_range_p95_m")} m, by range '
            f'{result.get("vision_mae_by_range_m")}\n'
            f'  vision detection rate : {result.get("vision_detection_rate")} '
            f'(phantom rate {result.get("vision_phantom_rate")})\n'
            f'  result files          : {base}.json / .png\n{line}')
        if self.run < self.runs:
            self.phase = 'CHANGEOVER'
            self.changeover_start = self.now()
            self.changeover_step = 0
        else:
            self.finish_session()

    def finish_session(self):
        self.phase = 'DONE'
        stats = session_statistics(self.results)
        payload = {'statistics': stats, 'runs': self.results}
        with open(os.path.join(self.results_dir, 'session_summary.json'), 'w') as f:
            json.dump(payload, f, indent=2)
        if self.runs > 1:
            rows = '\n'.join(
                f'  {r["run"]:>3} {r["seed"]:>6}  {"ok  " if r["success"] else "FAIL"} '
                f'{r["collisions"]:>4} {str(r["min_clearance_m"]):>9} {r["time_s"]:>7} '
                f'{r["distance_m"]:>8} {str(r["path_efficiency"]):>6} '
                f'{r["total_rotation_deg"]:>6}' for r in self.results)
            line = '=' * 66
            self.get_logger().info(
                f'\n{line}\n  SESSION FINISHED: {stats["successes"]}/{stats["runs"]} runs '
                f'successful, {stats["collisions"]} collisions\n{line}\n'
                f'  run   seed  res. coll  clear.[m] time[s] dist.[m] effic. rot.[deg]\n'
                f'{rows}\n{line}\n'
                f'  min. clearance over all runs : {stats["min_clearance_m"]} m\n'
                f'  mean time / efficiency       : {stats["mean_time_s"]} s / '
                f'{stats["mean_path_efficiency"]}\n'
                f'  vision: mean range error     : {stats["vision_range_mae_m"]} m, '
                f'detection {stats["vision_detection_rate"]}\n'
                f'  summary file                 : {self.results_dir}/session_summary.json'
                f'\n{line}')
        self.publish_markers()
        if self.shutdown_on_finish:
            self.create_timer(1.0, lambda: rclpy.try_shutdown())

    def changeover(self):
        """Stop -> re-arrange the world -> start the next run (driven by simulated time)."""
        elapsed = self.now() - self.changeover_start
        if self.changeover_step == 0:
            self.reset_pub.publish(Empty())                     # navigation stops
            self.changeover_step = 1
        elif self.changeover_step == 1 and elapsed >= T_REARRANGE:
            old = self.world
            yaw = None if self.start_yaw == 'random' else float(self.start_yaw)
            world = generate_world(old.seed + 1, self.num_obstacles, old.arena, old.start,
                                   old.goal, scene=old.scene, start_yaw=yaw,
                                   robot_radius=self.robot_radius)
            poses = model_poses(world) + [(self.robot_model, world.start[0], world.start[1],
                                           ROBOT_SPAWN_Z, world.start_yaw)]
            if not set_model_poses(self.world_name, poses):
                self.get_logger().error('Could not re-arrange the world - ending the session')
                self.finish_session()
                return
            self.next_world = world
            self.changeover_step = 2
        elif self.changeover_step == 2 and elapsed >= T_BEGIN:
            self.reset_pub.publish(Empty())                     # forget everything seen so far
            self.run += 1
            self.begin_run(self.next_world)
            self.phase = 'CHANGEOVER'                           # goal not sent yet
            self.changeover_step = 3
        elif self.changeover_step == 3 and elapsed >= T_GO:
            goal = PoseStamped()
            goal.header.frame_id = self.map_frame
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x, goal.pose.position.y = self.world.goal
            goal.pose.orientation.w = 1.0
            self.goal_pub.publish(goal)
            self.phase = 'RUNNING'
            self.get_logger().info(f'Run {self.run}/{self.runs} started: seed '
                                   f'{self.world.seed}, new random layout, start heading '
                                   f'{math.degrees(self.world.start_yaw):.0f} deg')

    # ------------------------------------------------------------ callbacks
    def tick(self):
        if self.phase == 'CHANGEOVER':
            self.changeover()
        elif self.phase == 'RUNNING' and self.start_time is not None and \
                self.now() - self.start_time > self.timeout:
            self.finish_run(False, f'timeout after {self.timeout:.0f} s')

    def on_map(self, msg: OccupancyGrid):
        self.map_msg = msg

    def on_goal(self, msg: PoseStamped):
        """Goal the planner is currently driving to (may be changed by the user in RViz)."""
        if self.world is not None:
            self.goal = (msg.pose.position.x, msg.pose.position.y)

    def on_plan(self, msg: Path):
        if self.phase != 'RUNNING' or not msg.poses:
            return
        self.last_plan = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        self.plans += 1
        if self.start_time is None:
            self.start_time = self.now()

    def on_status(self, msg: String):
        if msg.data == 'GOAL_REACHED' and self.start_time is not None:
            self.finish_run(True, 'goal reached')

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.last_pose = (p.x, p.y, yaw)
        if self.phase != 'RUNNING' or self.start_time is None:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        penetration = self.evaluator.add_pose(stamp, p.x, p.y, yaw)
        if penetration is not None:
            self.get_logger().error(f'COLLISION at ({p.x:.2f}, {p.y:.2f}), penetration '
                                    f'{penetration:.3f} m')
        self.odom_count += 1
        if self.odom_count % 5 == 0:
            ps = PoseStamped()
            ps.header = msg.header
            ps.header.frame_id = self.map_frame
            ps.pose = msg.pose.pose
            self.trajectory.poses.append(ps)
            self.trajectory.header.stamp = msg.header.stamp
            self.traj_pub.publish(self.trajectory)

    def on_scan(self, scan: LaserScan):
        if self.phase != 'RUNNING' or self.start_time is None:
            return
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
        self.evaluator.add_scan(stamp, angles, np.asarray(scan.ranges), scan.range_max)

    # --------------------------------------------------------------- helpers
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def save_report_image(self, filename: str, result: dict):
        occupancy = None
        if self.map_msg is not None:
            info = self.map_msg.info
            spec = GridSpec(info.origin.position.x, info.origin.position.y, info.resolution,
                            info.width, info.height)
            occupancy = np.asarray(self.map_msg.data, dtype=np.int8).reshape(info.height,
                                                                             info.width)
        else:
            a = self.world.arena
            spec = GridSpec(-a.length / 2 - 1, -a.width / 2 - 1, 0.05,
                            int((a.length + 2) / 0.05), int((a.width + 2) / 0.05))
        img = render_mission_report(occupancy, spec, self.world.all_obstacles(),
                                    np.asarray(self.evaluator.track), self.last_plan,
                                    self.world.start, self.world.goal, result,
                                    phantoms=np.asarray(self.evaluator.phantom_points))
        cv2.imwrite(filename, img)

    def publish_markers(self):
        """Ground truth (for comparison only), start/goal pads and the session score."""
        stamp = self.get_clock().now().to_msg()

        def marker(ns, mid, mtype):
            m = Marker()
            m.header.frame_id = self.map_frame
            m.header.stamp = stamp
            m.ns, m.id, m.type = ns, mid, mtype
            m.pose.orientation.w = 1.0
            return m

        clear = Marker()
        clear.action = Marker.DELETEALL
        truth = MarkerArray(markers=[clear])
        for i, o in enumerate(self.world.all_obstacles()):
            m = marker('ground_truth', i, Marker.CYLINDER if o.shape == 'cylinder'
                       else Marker.CUBE)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = o.x, o.y, o.height / 2.0
            m.pose.orientation.z = math.sin(o.yaw / 2.0)
            m.pose.orientation.w = math.cos(o.yaw / 2.0)
            if o.shape == 'cylinder':
                m.scale.x = m.scale.y = 2.0 * o.radius
            else:
                m.scale.x, m.scale.y = o.size_x, o.size_y
            m.scale.z = o.height
            m.color = ColorRGBA(r=o.color[0], g=o.color[1], b=o.color[2], a=0.35)
            truth.markers.append(m)
        self.gt_pub.publish(truth)

        arr = MarkerArray()
        for k, (name, xy, rgb) in enumerate((('START', self.world.start, (0.1, 0.8, 0.2)),
                                             ('GOAL', self.world.goal, (0.95, 0.2, 0.1)))):
            pad = marker('start_goal', k, Marker.CYLINDER)
            pad.pose.position.x, pad.pose.position.y, pad.pose.position.z = xy[0], xy[1], 0.01
            pad.scale.x = pad.scale.y = 0.5
            pad.scale.z = 0.02
            pad.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=0.9)
            arr.markers.append(pad)
            label = marker('start_goal_label', k, Marker.TEXT_VIEW_FACING)
            label.pose.position.x, label.pose.position.y, label.pose.position.z = \
                xy[0], xy[1], 0.6
            label.scale.z = 0.3
            label.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
            label.text = name
            arr.markers.append(label)
        ok = sum(r['success'] for r in self.results)
        collisions = sum(r['collisions'] for r in self.results)
        score = marker('score', 0, Marker.TEXT_VIEW_FACING)
        score.pose.position.x = 0.0
        score.pose.position.y = self.world.arena.width / 2 + 0.9
        score.pose.position.z = 0.5
        score.scale.z = 0.38
        score.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        # (RViz renders spaces very wide, hence the compact "key:value" form)
        state = 'finished' if self.phase == 'DONE' else f'run:{self.run}/{self.runs}'
        score.text = (f'{state} seed:{self.world.seed} successful:{ok}/{len(self.results)} '
                      f'collisions:{collisions}')
        arr.markers.append(score)
        self.marker_pub.publish(arr)


def main(args=None):
    spin_node(MissionSupervisorNode, args)


if __name__ == '__main__':
    main()
