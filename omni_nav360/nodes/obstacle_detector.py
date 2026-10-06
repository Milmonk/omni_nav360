"""
ROS 2 node: 360-degree visual obstacle detection ("visual sonar").

Input
    /omni_camera/image_raw            equirectangular panorama
Output
    /omni_camera/scan                 sensor_msgs/LaserScan, 360 deg, frame base_link
    /omni_camera/obstacles            visualization_msgs/MarkerArray (detected obstacle contours)
    /omni_camera/debug/overlay        panorama with segmentation + obstacle feet
    /omni_camera/debug/birdseye       virtual top-down view with detections
"""

import math
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
import numpy as np
from omni_nav360.core.floor_vision import (BirdsEyeView, cluster_scan, VisualSonar,
                                           VisualSonarParams)
from omni_nav360.core.panorama import EquirectSpec
from omni_nav360.ros_utils import spin_node
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import ColorRGBA, Empty
from visualization_msgs.msg import Marker, MarkerArray


def distance_color_bgr(d: float, near: float = 0.5, far: float = 4.0):
    """Red (near) -> yellow -> green (far)."""
    t = float(np.clip((d - near) / (far - near), 0.0, 1.0))
    return (0, int(255 * min(1.0, 2 * t)), int(255 * min(1.0, 2 * (1 - t))))


class ObstacleDetectorNode(Node):

    def __init__(self):
        super().__init__('obstacle_detector')
        p = VisualSonarParams()
        self.declare_parameter('panorama_topic', '/omni_camera/image_raw')
        self.declare_parameter('scan_frame', 'base_link')
        self.declare_parameter('panorama_width', 1440)
        self.declare_parameter('elevation_max_deg', 15.0)
        self.declare_parameter('elevation_min_deg', -75.0)
        self.declare_parameter('camera_height', p.camera_height)
        self.declare_parameter('body_radius', p.body_radius)
        self.declare_parameter('body_height', p.body_height)
        self.declare_parameter('max_range', p.max_range)
        self.declare_parameter('num_beams', p.num_beams)
        self.declare_parameter('min_run', p.min_run)
        self.declare_parameter('chroma_threshold', p.chroma_threshold)
        self.declare_parameter('lightness_threshold', p.lightness_threshold)
        self.declare_parameter('floor_learning_rate', p.learning_rate)
        self.declare_parameter('publish_debug_images', True)
        self.declare_parameter('debug_every_n', 2)
        self.declare_parameter('birdseye_half_extent', 4.0)
        self.declare_parameter('birdseye_size', 480)

        g = self.get_parameter
        self.spec = EquirectSpec(int(g('panorama_width').value),
                                 math.radians(g('elevation_max_deg').value),
                                 math.radians(g('elevation_min_deg').value))
        self.params = VisualSonarParams(
            camera_height=float(g('camera_height').value),
            body_radius=float(g('body_radius').value),
            body_height=float(g('body_height').value),
            max_range=float(g('max_range').value),
            num_beams=int(g('num_beams').value),
            min_run=int(g('min_run').value),
            chroma_threshold=float(g('chroma_threshold').value),
            lightness_threshold=float(g('lightness_threshold').value),
            learning_rate=float(g('floor_learning_rate').value))
        self.sonar = VisualSonar(self.spec, self.params)
        self.bev = BirdsEyeView(self.spec, self.params.camera_height,
                                int(g('birdseye_size').value),
                                float(g('birdseye_half_extent').value))
        self.scan_frame = g('scan_frame').value
        self.publish_debug = bool(g('publish_debug_images').value)
        self.debug_every_n = max(1, int(g('debug_every_n').value))

        self.bridge = CvBridge()
        self.create_subscription(Image, g('panorama_topic').value, self.on_panorama,
                                 qos_profile_sensor_data)
        # a new run starts at a new place: learn the floor colour again
        self.create_subscription(Empty, '/nav360/reset', self.on_reset, 5)
        self.scan_pub = self.create_publisher(LaserScan, '/omni_camera/scan', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/omni_camera/obstacles', 5)
        self.overlay_pub = self.create_publisher(Image, '/omni_camera/debug/overlay', 2)
        self.bev_pub = self.create_publisher(Image, '/omni_camera/debug/birdseye', 2)

        self.frame_count = 0
        self.stats_frames = 0
        self.stats_time = 0.0
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f'Visual sonar ready: camera height {self.params.camera_height:.2f} m, '
            f'blind radius {self.sonar.blind_range:.2f} m, max range '
            f'{self.params.max_range:.1f} m, {self.params.num_beams} beams')

    # ----------------------------------------------------------------------
    def on_reset(self, _msg: Empty):
        self.sonar.floor.mean = None

    def on_panorama(self, msg: Image):
        t0 = time.perf_counter()
        pano = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if pano.shape[0] != self.spec.height or pano.shape[1] != self.spec.width:
            self.get_logger().error(
                f'Panorama size {pano.shape[1]}x{pano.shape[0]} does not match the '
                f'configured {self.spec.width}x{self.spec.height}', throttle_duration_sec=5.0)
            return
        ranges, obstacle, col_ranges, hit_rows = self.sonar.process(pano)
        self.publish_scan(msg.header.stamp, ranges)
        clusters = cluster_scan(ranges)
        self.publish_markers(msg.header.stamp, ranges, clusters)
        self.frame_count += 1
        if self.publish_debug and self.frame_count % self.debug_every_n == 0:
            self.publish_overlay(msg.header, pano, obstacle, col_ranges, hit_rows, ranges)
            self.publish_birdseye(msg.header, pano, ranges)
        self.stats_frames += 1
        self.stats_time += time.perf_counter() - t0

    def publish_scan(self, stamp, ranges):
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = self.scan_frame
        inc = self.sonar.beam_increment
        scan.angle_min = float(-math.pi + 0.5 * inc)
        scan.angle_increment = float(inc)
        scan.angle_max = float(scan.angle_min + (len(ranges) - 1) * inc)
        scan.range_min = float(self.sonar.blind_range)
        scan.range_max = float(self.params.max_range)
        scan.ranges = [float(r) for r in ranges]
        self.scan_pub.publish(scan)

    def publish_markers(self, stamp, ranges, clusters):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        angles = self.sonar.beam_angles
        for k, idx in enumerate(clusters):
            r = ranges[idx]
            nearest = float(r.min())
            b, gch, rch = distance_color_bgr(nearest)
            color = ColorRGBA(r=rch / 255.0, g=gch / 255.0, b=b / 255.0, a=1.0)
            line = Marker()
            line.header.stamp = stamp
            line.header.frame_id = self.scan_frame
            line.ns = 'obstacle_contour'
            line.id = k
            line.type = Marker.LINE_STRIP
            line.scale.x = 0.05
            line.color = color
            line.pose.orientation.w = 1.0
            for i in idx:
                line.points.append(Point(x=float(ranges[i] * math.cos(angles[i])),
                                         y=float(ranges[i] * math.sin(angles[i])), z=0.03))
            arr.markers.append(line)
            j = idx[int(np.argmin(r))]
            text = Marker()
            text.header = line.header
            text.ns = 'obstacle_distance'
            text.id = k
            text.type = Marker.TEXT_VIEW_FACING
            text.pose.position.x = float(nearest * math.cos(angles[j]))
            text.pose.position.y = float(nearest * math.sin(angles[j]))
            text.pose.position.z = 0.45
            text.pose.orientation.w = 1.0
            text.scale.z = 0.2
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
            text.text = f'{nearest:.2f}m'
            arr.markers.append(text)
        self.marker_pub.publish(arr)

    # ------------------------------------------------------------- debug views
    def publish_overlay(self, header, pano, obstacle, col_ranges, hit_rows, ranges):
        vis = pano.copy()
        band = slice(0, self.sonar.v_bottom)
        tint = vis[band].copy()
        tint[obstacle[band]] = (0.6 * tint[obstacle[band]] + [0, 0, 100]).astype(np.uint8)
        vis[band] = tint
        # robot body (masked) darkened
        vis[self.sonar.v_bottom:] = (vis[self.sonar.v_bottom:] * 0.35).astype(np.uint8)
        # horizon + max-range line
        h_row = int(round(self.spec.row(0.0)))
        cv2.line(vis, (0, h_row), (vis.shape[1], h_row), (255, 255, 255), 1, cv2.LINE_AA)
        # obstacle feet coloured by distance
        cols = np.where(hit_rows >= 0)[0]
        for u in cols[::2]:
            cv2.circle(vis, (int(u), int(hit_rows[u])), 2, distance_color_bgr(col_ranges[u]), -1)
        # azimuth labels
        for label, psi in (('B', math.pi), ('L', math.pi / 2), ('F', 0.0), ('R', -math.pi / 2)):
            u = int(self.spec.column(psi))
            cv2.line(vis, (u, 0), (u, 12), (255, 255, 255), 2)
            cv2.putText(vis, label, (u + 4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (255, 255, 255), 1, cv2.LINE_AA)
        finite = np.isfinite(ranges)
        if finite.any():
            i = int(np.nanargmin(np.where(finite, ranges, np.nan)))
            txt = (f'360 visual sonar | nearest {ranges[i]:.2f} m @ '
                   f'{math.degrees(self.sonar.beam_angles[i]):+.0f} deg | '
                   f'{int(finite.sum())}/{len(ranges)} beams hit')
        else:
            txt = '360 visual sonar | no obstacle in range'
        cv2.rectangle(vis, (0, vis.shape[0] - 22), (vis.shape[1], vis.shape[0]), (20, 20, 20), -1)
        cv2.putText(vis, txt, (8, vis.shape[0] - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (230, 230, 230), 1, cv2.LINE_AA)
        out = self.bridge.cv2_to_imgmsg(vis, 'bgr8')
        out.header = header
        self.overlay_pub.publish(out)

    def publish_birdseye(self, header, pano, ranges):
        img = self.bev.render(pano)
        c0, r0 = self.bev.to_pixel(0.0, 0.0)
        centre = (int(c0), int(r0))
        px_per_m = 1.0 / self.bev.resolution
        for ring in (1.0, 2.0, 3.0, 4.0):
            cv2.circle(img, centre, int(ring * px_per_m), (200, 200, 200), 1, cv2.LINE_AA)
            cv2.putText(img, f'{ring:.0f} m', (centre[0] + 3, int(r0 - ring * px_per_m) + 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (220, 220, 220), 1, cv2.LINE_AA)
        cv2.circle(img, centre, int(self.params.body_radius * px_per_m), (255, 160, 40), -1)
        cv2.arrowedLine(img, centre, (centre[0], int(r0 - 0.4 * px_per_m)), (255, 255, 255), 2,
                        tipLength=0.3)
        angles = self.sonar.beam_angles
        ok = np.isfinite(ranges)
        xs, ys = ranges[ok] * np.cos(angles[ok]), ranges[ok] * np.sin(angles[ok])
        cs, rs = self.bev.to_pixel(xs, ys)
        for c, r, d in zip(cs, rs, ranges[ok]):
            cv2.circle(img, (int(c), int(r)), 3, distance_color_bgr(d), -1)
        cv2.putText(img, "bird's-eye view (inverse perspective map)", (8, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = header
        out.header.frame_id = self.scan_frame
        self.bev_pub.publish(out)

    def report(self):
        if self.stats_frames:
            self.get_logger().info(
                f'visual sonar: {self.stats_frames / 10.0:.1f} Hz (wall), '
                f'{1000.0 * self.stats_time / self.stats_frames:.1f} ms/frame, floor Lab = '
                f'{np.array2string(self.sonar.floor.mean, precision=1)}')
        self.stats_frames = 0
        self.stats_time = 0.0


def main(args=None):
    spin_node(ObstacleDetectorNode, args)


if __name__ == '__main__':
    main()
