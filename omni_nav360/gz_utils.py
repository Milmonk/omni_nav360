"""Talk to the running Gazebo simulation: move models between runs."""

import math
import subprocess
from typing import Iterable, Tuple

Pose = Tuple[str, float, float, float, float]          # (model name, x, y, z, yaw)


def set_model_poses(world_name: str, poses: Iterable[Pose], timeout_ms: int = 3000) -> bool:
    """
    Teleport several models at once (Gazebo service ``/world/<name>/set_pose_vector``).

    Uses the Gazebo Transport Python bindings and falls back to the ``gz``
    command line tool when they are not installed.  Returns ``True`` on success.
    """
    poses = list(poses)
    service = f'/world/{world_name}/set_pose_vector'
    try:
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node
    except ImportError:
        return _set_model_poses_cli(service, poses, timeout_ms)
    request = Pose_V()
    for name, x, y, z, yaw in poses:
        pose = request.pose.add()
        pose.name = name
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    ok, reply = Node().request(service, request, Pose_V, Boolean, timeout_ms)
    return bool(ok and reply.data)


def _set_model_poses_cli(service: str, poses, timeout_ms: int) -> bool:
    items = ' '.join(
        f'pose {{ name: "{name}" position {{ x: {x} y: {y} z: {z} }} '
        f'orientation {{ z: {math.sin(yaw / 2.0)} w: {math.cos(yaw / 2.0)} }} }}'
        for name, x, y, z, yaw in poses)
    result = subprocess.run(
        ['gz', 'service', '-s', service, '--reqtype', 'gz.msgs.Pose_V', '--reptype',
         'gz.msgs.Boolean', '--timeout', str(timeout_ms), '--req', items],
        capture_output=True, text=True, check=False)
    return result.returncode == 0 and 'true' in result.stdout.lower()
