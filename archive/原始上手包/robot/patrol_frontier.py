"""Choose a reachable observation pose for exploring an occupancy grid."""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np


NEIGHBORS = ((1, 0), (-1, 0), (0, 1), (0, -1))


@dataclass(frozen=True)
class FrontierGoal:
    row: int
    column: int
    yaw_from_grid_x: float


def footprint_free(free, size, resolution):
    radius = math.ceil(size / resolution)
    height, width = free.shape
    padded = np.pad(free, radius, constant_values=False)
    clear = free.copy()
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if math.hypot(dx, dy) * resolution <= size:
                clear &= padded[radius + dy:radius + dy + height,
                                radius + dx:radius + dx + width]
    return clear


def distances(walkable, seeds, max_steps=None):
    height, width = walkable.shape
    depth = np.full(walkable.shape, -1, dtype=np.int32)
    source = np.full((*walkable.shape, 2), -1, dtype=np.int32)
    queue = deque(seeds)
    for row, col in queue:
        depth[row, col] = 0
        source[row, col] = row, col
    while queue:
        row, col = queue.popleft()
        distance = depth[row, col] + 1
        if max_steps is not None and distance > max_steps:
            continue
        for dr, dc in NEIGHBORS:
            r, c = row + dr, col + dc
            if 0 <= r < height and 0 <= c < width and walkable[r, c] and depth[r, c] < 0:
                depth[r, c] = distance
                source[r, c] = source[row, col]
                queue.append((r, c))
    return depth, source


def choose_frontier(grid, resolution, robot_cell, allowed, rejected=(), clearance=.22, lookahead=.75,
                    minimum_translation=.25):
    """Return a safe known-free pose facing unknown space inside the demonstration area."""
    grid = np.asarray(grid)
    allowed = np.asarray(allowed, dtype=bool)
    if grid.ndim != 2 or grid.shape != allowed.shape or not 0 < resolution <= .20:
        raise ValueError('Occupancy grid, bounds, or resolution is invalid')
    if not 0 < clearance < lookahead or minimum_translation <= 0:
        raise ValueError('The observation distance must exceed the chassis clearance')
    row, col = robot_cell
    if not 0 <= row < grid.shape[0] or not 0 <= col < grid.shape[1]:
        raise ValueError('The robot is outside the mapped area')
    free = (grid >= 0) & (grid <= 20) & allowed
    unknown = (grid < 0) & allowed
    clear = footprint_free(free, clearance, resolution)
    if not clear[row, col]:
        raise ValueError('The robot does not have a known clear starting footprint')
    neighbor_unknown = np.pad(unknown, 1, constant_values=False)
    height, width = grid.shape
    facing_unknown = {
        (dr, dc): neighbor_unknown[1 + dr:1 + dr + height, 1 + dc:1 + dc + width]
        for dr, dc in NEIGHBORS
    }
    frontier = free & np.logical_or.reduce(tuple(facing_unknown.values()))
    seeds = [tuple(pair) for pair in np.argwhere(frontier)]
    if not seeds:
        return None
    from_robot, _ = distances(clear, [robot_cell])
    from_frontier, source = distances(free, seeds, max_steps=int(lookahead / resolution))
    candidates = np.argwhere((from_robot > 0) & (from_frontier >= 0))
    if len(candidates) == 0:
        return None
    rr, cc = candidates.T
    steps = math.ceil(minimum_translation / resolution - 1e-9)
    valid = np.square(rr-row) + np.square(cc-col) >= steps ** 2
    rejection_cells = math.ceil(.35 / resolution - 1e-9)
    for old_row, old_col in rejected:
        valid &= np.square(rr - old_row) + np.square(cc - old_col) > rejection_cells ** 2
    candidates = candidates[valid]
    if len(candidates) == 0:
        return None
    rr, cc = candidates.T
    scores = from_robot[rr, cc] + 2 * from_frontier[rr, cc]
    row, col = candidates[np.argmin(scores)]
    fr, fc = source[row, col]
    dr, dc = next((dr, dc) for (dr, dc), mask in facing_unknown.items() if mask[fr, fc])
    yaw = math.atan2(fr + dr - row, fc + dc - col)
    return FrontierGoal(int(row), int(col), yaw)
