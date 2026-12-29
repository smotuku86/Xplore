"""Tests for `add_scan`, which turns lidar scans into map cells."""

import numpy as np
import pytest

from xplore.drone import Pose
from xplore.mapping import FREE, OCCUPIED, UNKNOWN, GridMap, add_scan
from xplore.sensors import LidarConfig, Scan, take_scan
from xplore.world import WorldConfig, generate_world


def one_ray(distance, heading=0.0, angle=0.0, max_range=3.0):
    """Map a single ray from the middle of cell (0, 0), with 1 m cells."""
    grid = GridMap(1.0)
    add_scan(grid, Pose(0.5, 0.5, heading), Scan(np.array([angle]), np.array([distance]), max_range))
    return grid


def values(grid, cells):
    return [int(grid.get_cells(row, col)[0]) for row, col in cells]


def test_a_hit_is_free_then_wall_then_unknown():
    grid = one_ray(2.5)
    assert values(grid, [(0, 0), (0, 1), (0, 2), (0, 3), (0, 4)]) == [
        FREE, FREE, FREE, OCCUPIED, UNKNOWN]


@pytest.mark.parametrize("heading, wall", [(0, (0, 3)), (90, (3, 0)), (180, (0, -3)), (-90, (-3, 0))])
def test_walls_in_each_direction(heading, wall):
    grid = one_ray(2.5, heading=np.radians(heading))
    assert values(grid, [wall]) == [OCCUPIED]
    assert (grid.cells == OCCUPIED).sum() == 1
    assert (grid.cells == FREE).sum() == 3


def test_ray_angle_is_added_to_the_heading():
    grid = one_ray(2.5, heading=np.radians(60), angle=np.radians(30))
    assert values(grid, [(3, 0)]) == [OCCUPIED]


def test_a_miss_marks_no_wall():
    grid = one_ray(np.inf)
    assert values(grid, [(0, 0), (0, 1), (0, 2), (0, 5)]) == [FREE, FREE, FREE, UNKNOWN]
    assert not (grid.cells == OCCUPIED).any()


@pytest.mark.parametrize("fov", [360, 180, 90])
def test_the_map_never_contradicts_the_world(fov):
    rng = np.random.default_rng(0)
    for seed in range(5):
        world = generate_world(WorldConfig(), np.random.default_rng(seed))
        spots = np.argwhere(world.drone_space(0.25))
        grid = GridMap(world.resolution)
        for i, (row, col) in enumerate(spots[rng.integers(len(spots), size=12)]):
            # Half the headings line rays up exactly with cell corners.
            heading = rng.uniform(-np.pi, np.pi) if i % 2 else rng.integers(-3, 5) * np.pi / 4
            pose = Pose(*world.to_position(row, col), heading)
            add_scan(grid, pose, take_scan(world, pose, LidarConfig(fov=fov)))
        for value, truth in ((FREE, world.free), (OCCUPIED, world.occupied)):
            cells = np.argwhere(grid.cells == value) + grid.origin
            assert len(cells) > 0
            assert truth[cells[:, 0], cells[:, 1]].all()


def test_no_gaps_close_to_the_drone():
    grid = GridMap(0.2)
    config = LidarConfig(range=5)
    angles = config.angles()
    add_scan(grid, Pose(0.1, 0.1, 0), Scan(angles, np.full(len(angles), np.inf), config.range))
    rows, cols = np.mgrid[-20:21, -20:21]
    near = np.hypot(rows, cols) * 0.2 < 4
    assert (grid.get_cells(rows[near], cols[near]) == FREE).all()


def test_nothing_is_mapped_behind_a_narrow_view():
    grid = GridMap(0.2)
    config = LidarConfig(fov=90)
    angles = config.angles()
    add_scan(grid, Pose(0.1, 0.1, 0), Scan(angles, np.full(len(angles), np.inf), config.range))
    known = np.argwhere(grid.cells != UNKNOWN) + grid.origin
    assert len(known) > 0
    assert (known[:, 1] >= 0).all()
