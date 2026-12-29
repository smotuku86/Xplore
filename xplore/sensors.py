"""Simulated lidar: ray casting on the true floor plan.

This is the only way a drone learns about the world. The scan holds what a real
lidar would report, angles and distances, and no map cells or wall positions.
"""

from dataclasses import dataclass

import numpy as np

# Two cell borders closer together than this along a ray (in cells) count as
# one corner. Without it, rays through a corner would clip cells beside it.
CORNER = 1e-4


@dataclass(frozen=True)
class LidarConfig:
    range: float = 5.0       # metres
    fov: float = 360.0       # degrees, centred on the drone's heading
    ray_spacing: float = 1.0  # degrees between neighbouring rays
    rate: float = 10.0       # scans per second

    def __post_init__(self):
        if self.range <= 0 or self.rate <= 0:
            raise ValueError("lidar range and rate must be positive")
        if not 0 < self.fov <= 360:
            raise ValueError("lidar fov must be above 0 and at most 360 degrees")
        if not 0 < self.ray_spacing <= self.fov:
            raise ValueError("lidar ray_spacing must be above 0 and at most the fov")

    def angles(self):
        """Ray angles in radians, relative to the heading. Positive is left."""
        gaps = int(np.ceil(self.fov / self.ray_spacing - 1e-9))
        half = np.radians(self.fov) / 2
        # A full circle leaves out the last ray, which would repeat the first.
        full = self.fov == 360
        return np.linspace(-half, half, gaps if full else gaps + 1, endpoint=not full)


@dataclass(frozen=True)
class Scan:
    angles: np.ndarray  # radians, relative to the heading
    ranges: np.ndarray  # metres to the near face of a wall; inf if nothing was hit
    max_range: float


def take_scan(world, pose, config):
    angles = config.angles()
    ranges = cast_rays(world, pose.x, pose.y, pose.heading + angles, config.range)
    return Scan(angles, ranges, config.range)


def cast_rays(world, x, y, directions, max_range):
    """Distance along each direction to the first wall, or inf if out of range.

    Each ray jumps from one cell border to the next, so no wall can be skipped
    (Amanatides and Woo, 1987). Lengths inside this function are in cells.
    """
    res = world.resolution
    px, py = x / res, y / res
    dx, dy = np.cos(directions), np.sin(directions)
    col = np.full(len(dx), int(np.floor(px)))
    row = np.full(len(dy), int(np.floor(py)))
    with np.errstate(divide="ignore", invalid="ignore"):
        # Distance along the ray between borders, and to the first border.
        gap_x, gap_y = 1 / np.abs(dx), 1 / np.abs(dy)
        next_x = np.where(dx == 0, np.inf, (np.where(dx > 0, col + 1 - px, px - col)) * gap_x)
        next_y = np.where(dy == 0, np.inf, (np.where(dy > 0, row + 1 - py, py - row)) * gap_y)

    ranges = np.full(len(dx), np.inf)
    active = np.arange(len(dx))
    while active.size:
        nearest = np.minimum(next_x[active], next_y[active])
        cross_x = next_x[active] <= nearest + CORNER
        cross_y = next_y[active] <= nearest + CORNER
        travelled = np.where(cross_x & cross_y,
                             np.maximum(next_x[active], next_y[active]), nearest)
        on_x, on_y = active[cross_x], active[cross_y]
        col[on_x] += np.sign(dx[on_x]).astype(int)
        row[on_y] += np.sign(dy[on_y]).astype(int)
        next_x[on_x] += gap_x[on_x]
        next_y[on_y] += gap_y[on_y]

        inside = ((row[active] >= 0) & (row[active] < world.occupied.shape[0])
                  & (col[active] >= 0) & (col[active] < world.occupied.shape[1])
                  & (travelled * res <= max_range))
        active, travelled = active[inside], travelled[inside]
        hit = world.occupied[row[active], col[active]]
        ranges[active[hit]] = travelled[hit] * res
        active = active[~hit]
    return ranges
