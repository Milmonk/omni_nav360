"""
Grid-based global planning: costmap inflation, A* search and path smoothing.

The planner works on a 2D grid.  Around every obstacle there are three zones
(distances are measured from the robot centre to the nearest occupied cell):

* *lethal* - closer than ``robot_radius + min_margin``: never entered,
* *narrow* - up to ``robot_radius + safety_margin``: allowed, but at a very
  high cost, so it is used only when no wider route exists (tight passages),
* *free* - beyond that the cost decays exponentially with the distance, so A*
  prefers paths with a comfortable clearance instead of grazing obstacles.
"""

from dataclasses import dataclass
import heapq
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np
from scipy.ndimage import distance_transform_edt

SQRT2 = math.sqrt(2.0)
_NEIGHBOURS = (
    (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
    (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2),
)

Cell = Tuple[int, int]          # (row, col)  ==  (iy, ix)


@dataclass
class GridSpec:
    """Geometry of a row-major grid; row = y index, col = x index."""

    origin_x: float
    origin_y: float
    resolution: float
    width: int                  # number of columns (x)
    height: int                 # number of rows (y)

    def world_to_cell(self, x: float, y: float) -> Cell:
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        return row, col

    def cell_to_world(self, row: int, col: int) -> Tuple[float, float]:
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def contains(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.height and 0 <= cell[1] < self.width


def build_costmap(occupied: np.ndarray, resolution: float, robot_radius: float,
                  safety_margin: float, cost_scale: float = 8.0,
                  cost_decay: float = 0.25, unknown: Optional[np.ndarray] = None,
                  unknown_cost: float = 0.0, min_margin: Optional[float] = None,
                  narrow_cost: float = 40.0) -> Tuple[np.ndarray, np.ndarray]:
    """
    Compute a traversal-cost grid from a boolean occupancy grid.

    Returns ``(cost, clearance)`` where ``cost`` is >= 1 for traversable cells
    and ``inf`` for lethal ones, and ``clearance`` is the metric distance of
    every cell centre to the nearest occupied cell.  With ``min_margin`` below
    ``safety_margin`` the cells between the two margins form the *narrow*
    zone with the constant cost ``narrow_cost``.
    """
    if occupied.any():
        clearance = distance_transform_edt(~occupied).astype(np.float32) * resolution
    else:
        clearance = np.full(occupied.shape, np.inf, dtype=np.float32)
    preferred_radius = robot_radius + safety_margin
    lethal_radius = robot_radius + (safety_margin if min_margin is None
                                    else min(min_margin, safety_margin))
    excess = np.maximum(clearance - preferred_radius, 0.0)
    cost = 1.0 + cost_scale * np.exp(-excess / max(cost_decay, 1e-6))
    if unknown is not None and unknown_cost > 0.0:
        cost = cost + unknown_cost * unknown
    cost = cost.astype(np.float32)
    cost[clearance < preferred_radius] = max(narrow_cost, 1.0 + cost_scale)
    cost[clearance < lethal_radius] = np.inf
    return cost, clearance


def nearest_traversable(cost: np.ndarray, cell: Cell, max_radius: int) -> Optional[Cell]:
    """Closest cell (in grid steps) around ``cell`` with finite cost."""
    rows, cols = cost.shape
    r0, c0 = cell
    if 0 <= r0 < rows and 0 <= c0 < cols and np.isfinite(cost[r0, c0]):
        return cell
    for radius in range(1, max_radius + 1):
        r_lo, r_hi = max(r0 - radius, 0), min(r0 + radius, rows - 1)
        c_lo, c_hi = max(c0 - radius, 0), min(c0 + radius, cols - 1)
        window = cost[r_lo:r_hi + 1, c_lo:c_hi + 1]
        finite = np.argwhere(np.isfinite(window))
        if finite.size:
            finite = finite + (r_lo, c_lo)
            d2 = (finite[:, 0] - r0) ** 2 + (finite[:, 1] - c0) ** 2
            best = finite[int(np.argmin(d2))]
            return int(best[0]), int(best[1])
    return None


def astar(cost: np.ndarray, start: Cell, goal: Cell) -> Optional[List[Cell]]:
    """
    8-connected A* on a cost grid (cost >= 1, ``inf`` = impassable).

    Edge cost is the step length times the mean cost of the two cells.  The
    octile distance is an admissible heuristic because every cell costs >= 1.
    Diagonal moves are not allowed to cut corners of lethal cells.
    """
    rows, cols = cost.shape
    if not (0 <= start[0] < rows and 0 <= start[1] < cols):
        return None
    if not (0 <= goal[0] < rows and 0 <= goal[1] < cols):
        return None
    flat = cost.ravel().tolist()
    s_idx = start[0] * cols + start[1]
    g_idx = goal[0] * cols + goal[1]
    inf = math.inf
    if flat[s_idx] == inf or flat[g_idx] == inf:
        return None

    goal_r, goal_c = goal
    n_cells = rows * cols
    g_score = [inf] * n_cells
    parent = [-1] * n_cells
    closed = bytearray(n_cells)
    g_score[s_idx] = 0.0

    def heuristic(r: int, c: int) -> float:
        dr, dc = abs(r - goal_r), abs(c - goal_c)
        return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)

    open_heap = [(heuristic(*start), 0.0, s_idx)]
    while open_heap:
        _, g_cur, cur = heapq.heappop(open_heap)
        if closed[cur]:
            continue
        if cur == g_idx:
            path = []
            while cur != -1:
                path.append(divmod(cur, cols))
                cur = parent[cur]
            path.reverse()
            return path
        closed[cur] = 1
        r, c = divmod(cur, cols)
        c_cur = flat[cur]
        for dr, dc, step in _NEIGHBOURS:
            nr, nc = r + dr, c + dc
            if nr < 0 or nr >= rows or nc < 0 or nc >= cols:
                continue
            nxt = nr * cols + nc
            if closed[nxt]:
                continue
            c_next = flat[nxt]
            if c_next == inf:
                continue
            if dr and dc and (flat[r * cols + nc] == inf or flat[nr * cols + c] == inf):
                continue
            tentative = g_cur + step * 0.5 * (c_cur + c_next)
            if tentative < g_score[nxt]:
                g_score[nxt] = tentative
                parent[nxt] = cur
                heapq.heappush(open_heap, (tentative + heuristic(nr, nc), tentative, nxt))
    return None


def line_cells(a: Cell, b: Cell) -> np.ndarray:
    """Grid cells visited by a straight segment between two cells (dense sampling)."""
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) * 2 + 1
    rows = np.rint(np.linspace(a[0], b[0], n)).astype(int)
    cols = np.rint(np.linspace(a[1], b[1], n)).astype(int)
    return np.stack([rows, cols], axis=1)


def smooth_path(cells: Sequence[Cell], cost: np.ndarray) -> List[Cell]:
    """
    Greedy line-of-sight shortcutting that never lowers the clearance.

    A shortcut from vertex ``i`` to ``j`` is accepted only if every cell on the
    straight segment is traversable and not more expensive than the most
    expensive cell of the original sub-path between ``i`` and ``j``.  The
    result is a short polyline that keeps the safety properties of A*.
    """
    if len(cells) <= 2:
        return list(cells)
    cells = [tuple(c) for c in cells]
    path_cost = np.array([cost[r, c] for r, c in cells])
    out = [cells[0]]
    i = 0
    n = len(cells)
    while i < n - 1:
        best = i + 1
        running_max = path_cost[i + 1]
        for j in range(i + 2, n):
            running_max = max(running_max, path_cost[j])
            seg = line_cells(cells[i], cells[j])
            seg_cost = cost[seg[:, 0], seg[:, 1]]
            if np.all(np.isfinite(seg_cost)) and seg_cost.max() <= running_max + 1e-6:
                best = j
            elif j - best > 12:
                break
        out.append(cells[best])
        i = best
    return out


def densify(points: Sequence[Tuple[float, float]], spacing: float) -> List[Tuple[float, float]]:
    """Resample a polyline so consecutive points are at most ``spacing`` apart."""
    if len(points) < 2:
        return list(points)
    out = [tuple(points[0])]
    for (x0, y0), (x1, y1) in zip(points[:-1], points[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        steps = max(1, int(math.ceil(seg / spacing)))
        for k in range(1, steps + 1):
            t = k / steps
            out.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
    return out


def path_length(points: Sequence[Tuple[float, float]]) -> float:
    return float(sum(math.hypot(b[0] - a[0], b[1] - a[1])
                     for a, b in zip(points[:-1], points[1:])))


def plan(cost: np.ndarray, spec: GridSpec, start_xy: Tuple[float, float],
         goal_xy: Tuple[float, float], escape_radius: float = 0.6
         ) -> Optional[List[Tuple[float, float]]]:
    """Full pipeline: world coords -> A* -> smoothing -> world polyline."""
    radius_cells = int(math.ceil(escape_radius / spec.resolution))
    start = nearest_traversable(cost, spec.world_to_cell(*start_xy), radius_cells)
    goal = nearest_traversable(cost, spec.world_to_cell(*goal_xy), radius_cells)
    if start is None or goal is None:
        return None
    cells = astar(cost, start, goal)
    if cells is None:
        return None
    cells = smooth_path(cells, cost)
    # The polyline always starts at the robot and has at least two points, also
    # when start and goal share one cell (final approach inside the last cell).
    pts = [tuple(start_xy)] + [spec.cell_to_world(r, c) for r, c in cells[1:]]
    if spec.world_to_cell(*goal_xy) == goal:
        if len(pts) > 1:
            pts[-1] = tuple(goal_xy)
        else:
            pts.append(tuple(goal_xy))
    elif len(pts) == 1:
        pts.append(spec.cell_to_world(*goal))
    return pts


def polyline_cost(points: Sequence[Tuple[float, float]], cost: np.ndarray, spec: GridSpec
                  ) -> Tuple[float, bool]:
    """
    Integrated traversal cost of a world polyline and whether it crosses lethal cells.

    Parts of the polyline outside the grid are counted with unit cost.
    """
    if len(points) < 2:
        return 0.0, False
    step = 0.5 * spec.resolution
    dense = np.asarray(densify(points, step))
    cols = np.floor((dense[:, 0] - spec.origin_x) / spec.resolution).astype(int)
    rows = np.floor((dense[:, 1] - spec.origin_y) / spec.resolution).astype(int)
    inside = (cols >= 0) & (cols < spec.width) & (rows >= 0) & (rows < spec.height)
    values = np.ones(len(dense))
    values[inside] = cost[rows[inside], cols[inside]]
    blocked = not bool(np.all(np.isfinite(values)))
    return float(np.sum(values[:-1]) * step), blocked


def downsample_occupancy(data: np.ndarray, factor: int, occupied_threshold: int
                         ) -> Tuple[np.ndarray, np.ndarray]:
    """
    Max-pool an OccupancyGrid array (-1 unknown, 0..100) by an integer factor.

    A coarse cell is occupied if any fine cell is occupied and unknown only if
    all fine cells are unknown - a conservative reduction for planning.
    """
    occupied = data >= occupied_threshold
    unknown = data < 0
    if factor <= 1:
        return occupied, unknown
    h, w = (data.shape[0] // factor) * factor, (data.shape[1] // factor) * factor
    occ = occupied[:h, :w].reshape(h // factor, factor, w // factor, factor)
    unk = unknown[:h, :w].reshape(h // factor, factor, w // factor, factor)
    return occ.any(axis=(1, 3)), unk.all(axis=(1, 3))
