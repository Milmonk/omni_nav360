"""
ROS 2 node: 360-degree camera driver (multi-camera rig -> equirectangular panorama).

Subscribes to the synchronised images of all rig cameras, reads their
calibration from ``CameraInfo`` and their mounting from TF, and publishes a
single equirectangular panorama - the same output format a consumer
360-degree camera (Ricoh Theta, Insta360, ...) delivers.  Everything
downstream therefore works unchanged with a real 360-degree camera.

Published topics
    ~/image_raw  (default /omni_camera/image_raw)   sensor_msgs/Image (bgr8)
"""

import time

from cv_bridge import CvBridge
import message_filters
import numpy as np
from omni_nav360.core.panorama import (EquirectSpec, PanoramaStitcher, PinholeCamera,
                                       rotation_from_quaternion)
from omni_nav360.ros_utils import spin_node
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


class PanoramaStitcherNode(Node):

    def __init__(self):
        super().__init__('panorama_stitcher')
        self.declare_parameter('camera_names', ['front', 'left', 'back', 'right'])
        self.declare_parameter('camera_namespace', '/omni_camera')
        self.declare_parameter('rig_frame', 'omni_camera_link')
        self.declare_parameter('panorama_width', 1440)
        self.declare_parameter('elevation_max_deg', 15.0)
        self.declare_parameter('elevation_min_deg', -75.0)
        self.declare_parameter('sync_slop', 0.02)

        self.names = list(self.get_parameter('camera_names').value)
        ns = self.get_parameter('camera_namespace').value.rstrip('/')
        self.rig_frame = self.get_parameter('rig_frame').value
        self.spec = EquirectSpec(
            int(self.get_parameter('panorama_width').value),
            np.radians(self.get_parameter('elevation_max_deg').value),
            np.radians(self.get_parameter('elevation_min_deg').value))

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        # TF arrives through an internal node spun in its own thread, so waiting for a
        # transform in a callback can never block the delivery of new transforms.
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)
        self.infos = {}
        self.stitcher = None

        for name in self.names:
            self.create_subscription(CameraInfo, f'{ns}/{name}/camera_info',
                                     lambda msg, n=name: self.infos.__setitem__(n, msg),
                                     qos_profile_sensor_data)
        subs = [message_filters.Subscriber(self, Image, f'{ns}/{name}/image_raw',
                                           qos_profile=qos_profile_sensor_data)
                for name in self.names]
        self.sync = message_filters.ApproximateTimeSynchronizer(
            subs, queue_size=6, slop=float(self.get_parameter('sync_slop').value))
        self.sync.registerCallback(self.on_images)

        self.pub = self.create_publisher(Image, f'{ns}/image_raw', 5)
        self.frames = 0
        self.proc_time = 0.0
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f'Waiting for {len(self.names)} cameras under {ns}/ -> panorama '
            f'{self.spec.width}x{self.spec.height}')

    # ----------------------------------------------------------------------
    def try_build(self, frame_ids) -> bool:
        if len(self.infos) < len(self.names):
            return False
        cams = []
        for name, frame in zip(self.names, frame_ids):
            try:
                tf = self.tf_buffer.lookup_transform(self.rig_frame, frame, Time())
            except TransformException as exc:
                self.get_logger().info(f'Waiting for TF {self.rig_frame} -> {frame}: {exc}',
                                       throttle_duration_sec=5.0)
                return False
            q = tf.transform.rotation
            r_rig_cam = rotation_from_quaternion(q.x, q.y, q.z, q.w)
            info = self.infos[name]
            cams.append(PinholeCamera(name, np.array(info.k).reshape(3, 3), info.width,
                                      info.height, r_rig_cam.T))
        self.stitcher = PanoramaStitcher(self.spec, cams)
        self.get_logger().info(
            f'360 deg camera calibrated from CameraInfo + TF: coverage '
            f'{100.0 * self.stitcher.coverage_ratio():.2f} % of the panorama')
        return True

    def on_images(self, *msgs):
        if self.stitcher is None and not self.try_build([m.header.frame_id for m in msgs]):
            return
        t0 = time.perf_counter()
        images = [self.bridge.imgmsg_to_cv2(m, 'bgr8') for m in msgs]
        pano = self.stitcher.stitch(images)
        out = self.bridge.cv2_to_imgmsg(pano, 'bgr8')
        out.header.stamp = msgs[0].header.stamp
        out.header.frame_id = self.rig_frame
        self.pub.publish(out)
        self.frames += 1
        self.proc_time += time.perf_counter() - t0

    def report(self):
        if self.frames:
            self.get_logger().info(
                f'panorama: {self.frames / 10.0:.1f} fps (wall), '
                f'{1000.0 * self.proc_time / self.frames:.1f} ms/frame')
        self.frames = 0
        self.proc_time = 0.0


def main(args=None):
    spin_node(PanoramaStitcherNode, args)


if __name__ == '__main__':
    main()
