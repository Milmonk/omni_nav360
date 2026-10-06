"""Rendering of a mission summary image (map, ground truth, trajectory, metrics)."""

import math
from typing import Dict, Optional, Sequence, Tuple

import cv2
import numpy as np

from omni_nav360.core.geometry import Obstacle
from omni_nav360.core.planning import GridSpec


def _outline(o: Obstacle, n: int = 40) -> np.ndarray:
    if o.shape == 'cylinder':
        t = np.linspace(0, 2 * math.pi, n, endpoint=False)
        return np.stack([o.x + o.radius * np.cos(t), o.y + o.radius * np.sin(t)], 1)
    hx, hy = o.size_x / 2, o.size_y / 2
    local = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]])
    c, s = math.cos(o.yaw), math.sin(o.yaw)
    return local @ np.array([[c, s], [-s, c]]) + np.array([o.x, o.y])


def render_mission_report(occupancy: Optional[np.ndarray], spec: GridSpec,
                          obstacles: Sequence[Obstacle], trajectory: np.ndarray,
                          plan: Optional[np.ndarray], start: Tuple[float, float],
                          goal: Tuple[float, float], metrics: Dict, scale: int = 3,
                          phantoms: Optional[np.ndarray] = None) -> np.ndarray:
    """BGR image of the mission.  ``occupancy`` uses OccupancyGrid values (-1, 0..100)."""
    h, w = spec.height, spec.width
    if occupancy is not None:
        occ = occupancy.astype(np.float32)
        img = np.where(occ < 0, 200.0, 255.0 - 2.3 * occ)
        img = np.clip(img, 0, 255).astype(np.uint8)
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    else:
        img = np.full((h, w, 3), 200, np.uint8)
    img = cv2.resize(img, (w * scale, h * scale), interpolation=cv2.INTER_NEAREST)

    def px(pts):
        pts = np.atleast_2d(np.asarray(pts, dtype=float))
        c = (pts[:, 0] - spec.origin_x) / spec.resolution * scale
        r = (pts[:, 1] - spec.origin_y) / spec.resolution * scale
        return np.stack([c, r], 1).round().astype(np.int32)

    for o in obstacles:
        col = tuple(int(255 * c) for c in o.color[::-1])
        cv2.polylines(img, [px(_outline(o)).reshape(-1, 1, 2)], True, col, 2, cv2.LINE_AA)
    if phantoms is not None and len(phantoms):
        for c in px(phantoms):
            cv2.circle(img, tuple(int(v) for v in c), 3, (200, 0, 200), -1, cv2.LINE_AA)
    if plan is not None and len(plan) > 1:
        cv2.polylines(img, [px(plan).reshape(-1, 1, 2)], False, (60, 200, 60), 2, cv2.LINE_AA)
    if trajectory is not None and len(trajectory) > 1:
        cv2.polylines(img, [px(trajectory).reshape(-1, 1, 2)], False, (230, 120, 0), 3,
                      cv2.LINE_AA)
    for xy, col in ((start, (40, 180, 40)), (goal, (30, 30, 230))):
        c = tuple(px(xy)[0])
        cv2.circle(img, c, int(0.22 / spec.resolution * scale), col, 3, cv2.LINE_AA)
    img = cv2.flip(img, 0)                         # world +y points up

    ok = metrics.get('success')
    lines = [
        ('MISSION SUCCESS' if ok else 'MISSION FAILED', (40, 160, 40) if ok else (30, 30, 220)),
        (f"seed {metrics.get('seed')} | {metrics.get('num_obstacles')} random obstacles",
         (30, 30, 30)),
        (f"collisions: {metrics.get('collisions')} | min. clearance: "
         f"{metrics.get('min_clearance_m')} m", (30, 30, 30)),
        (f"time: {metrics.get('time_s')} s | distance: {metrics.get('distance_m')} m | "
         f"efficiency: {metrics.get('path_efficiency')}", (30, 30, 30)),
        (f"heading change: {metrics.get('total_rotation_deg')} deg | plans: "
         f"{metrics.get('plans')}", (30, 30, 30)),
    ]
    panel = np.full((26 * len(lines) + 40, img.shape[1], 3), 245, np.uint8)
    for i, (text, col) in enumerate(lines):
        cv2.putText(panel, text, (12, 26 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX,
                    0.65 if i == 0 else 0.55, col, 2 if i == 0 else 1, cv2.LINE_AA)
    legend = [((230, 120, 0), 'driven path'), ((60, 200, 60), 'last plan'),
              ((90, 90, 90), 'real obstacles'), ((0, 0, 0), 'map from the camera'),
              ((200, 0, 200), 'false detections')]
    x = 12
    y = panel.shape[0] - 12
    for col, text in legend:
        cv2.line(panel, (x, y - 5), (x + 24, y - 5), col, 3)
        cv2.putText(panel, text, (x + 30, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1,
                    cv2.LINE_AA)
        x += 44 + cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)[0][0]
    return np.vstack([img, panel])
