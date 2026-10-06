"""Small helpers shared by the ROS 2 nodes of the package."""

import math

import rclpy
from rclpy.executors import ExternalShutdownException


def yaw_from_quaternion(q) -> float:
    """Return the yaw angle of a geometry_msgs/Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def spin_node(node_class, args=None, on_shutdown=None):
    """
    Create a node, spin it and shut down cleanly on Ctrl+C / launch shutdown.

    Errors raised while the context is already shutting down (e.g. a message
    being taken exactly when the middleware goes away) are not reported as
    crashes; any error during normal operation still is.
    """
    rclpy.init(args=args)
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if on_shutdown is not None and rclpy.ok():
            on_shutdown(node)
        node.destroy_node()
        rclpy.try_shutdown()
