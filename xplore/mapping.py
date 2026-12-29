"""A drone's own map, built only from its scans.

The map starts empty and grows as cells are added, so the drone never knows how
big the building is. Cells are addressed by (row, col) counted from the origin
of the coordinate frame, and those numbers stay the same when the map grows.
"""

import numpy as np

# The values ROS 2 uses in its OccupancyGrid message.
UNKNOWN, FREE, OCCUPIED = -1, 0, 100

BLOCK = 20  # grow by this many cells at a time, so growing is rare


class GridMap:
    def __init__(self, resolution):
        self.resolution = resolution
        self.cells = np.empty((0, 0), dtype=np.int8)
        self.origin = 0, 0  # the (row, col) of cells[0, 0]

    def to_cell(self, x, y):
        """The (row, col) containing a position. Also works on arrays."""
        return (np.floor(np.asarray(y) / self.resolution).astype(int),
                np.floor(np.asarray(x) / self.resolution).astype(int))

    def set_cells(self, rows, cols, value):
        """Mark cells as FREE or OCCUPIED, growing the map if needed."""
        rows, cols = np.atleast_1d(rows), np.atleast_1d(cols)
        if rows.size == 0:
            return
        self._grow(rows, cols)
        self.cells[rows - self.origin[0], cols - self.origin[1]] = value

    def get_cells(self, rows, cols):
        """The value of each cell. Anything outside the map is UNKNOWN."""
        rows = np.atleast_1d(rows) - self.origin[0]
        cols = np.atleast_1d(cols) - self.origin[1]
        inside = ((rows >= 0) & (rows < self.cells.shape[0])
                  & (cols >= 0) & (cols < self.cells.shape[1]))
        values = np.full(rows.shape, UNKNOWN, dtype=np.int8)
        values[inside] = self.cells[rows[inside], cols[inside]]
        return values

    def _grow(self, rows, cols):
        low = np.array([rows.min(), cols.min()])
        high = np.array([rows.max(), cols.max()]) + 1
        if self.cells.size:
            old_low = np.array(self.origin)
            old_high = old_low + self.cells.shape
            if (low >= old_low).all() and (high <= old_high).all():
                return
            low, high = np.minimum(low, old_low), np.maximum(high, old_high)
        low, high = low // BLOCK * BLOCK, -(-high // BLOCK) * BLOCK
        grown = np.full(high - low, UNKNOWN, dtype=np.int8)
        r, c = np.array(self.origin) - low
        grown[r : r + self.cells.shape[0], c : c + self.cells.shape[1]] = self.cells
        self.cells, self.origin = grown, (int(low[0]), int(low[1]))


def add_scan(grid, pose, scan):
    """Update a GridMap with one lidar scan.

    Parameters:
      grid: the GridMap to update, which is changed in place
      pose: the drone's Pose when the scan was taken, in the world frame
      scan: a Scan, with angles relative to the drone's heading

    For each ray:
      1. Its direction in the world frame is pose.heading + the ray's angle.
      2. The cells it passed through before stopping are FREE. If it hit
         nothing (range is inf), that is everything up to scan.max_range.
      3. If it did hit, the cell where it ended is OCCUPIED.

    A range is measured to the near face of the wall, so the end of the ray lies
    exactly on the border between two cells. Going a further 1e-6 m lands inside
    the wall cell.
    """
    for angle, distance in zip(scan.angles, scan.ranges):
        # The direction of the ray in the world frame
        world_angle = pose.heading + angle

        # Points along the ray, half a cell apart, stopping before the wall
        steps = np.arange(0, min(distance, scan.max_range), grid.resolution / 2)
        points_x = pose.x + steps * np.cos(world_angle)
        points_y = pose.y + steps * np.sin(world_angle)
        rows, cols = grid.to_cell(points_x, points_y)
        grid.set_cells(rows, cols, FREE)

        # If the ray hit something, mark the cell just past its end
        if np.isfinite(distance):
            end_x = pose.x + (distance + 1e-6) * np.cos(world_angle)
            end_y = pose.y + (distance + 1e-6) * np.sin(world_angle)
            end_row, end_col = grid.to_cell(end_x, end_y)
            grid.set_cells(end_row, end_col, OCCUPIED)
