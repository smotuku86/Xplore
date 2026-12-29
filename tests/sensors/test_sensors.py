import numpy as np
import pytest

from xplore.drone import Pose
from xplore.sensors import LidarConfig, cast_rays, take_scan
from xplore.world import World, WorldConfig, generate_world


def boxed_room(size=20, resolution=0.5):
    """A square room with a wall one cell thick around it."""
    grid = np.ones((size, size), dtype=bool)
    grid[1:-1, 1:-1] = False
    return World(grid, resolution)


def test_distances_in_a_square_room():
    # The walls' inner faces are at 0.5 and 9.5 metres.
    directions = np.radians([0, 90, 180, 270])
    ranges = cast_rays(boxed_room(), 3.0, 4.0, directions, 20)
    np.testing.assert_allclose(ranges, [6.5, 5.5, 2.5, 3.5])


def test_a_diagonal_ray_through_cell_corners():
    ranges = cast_rays(boxed_room(), 0.75, 0.75, np.array([np.pi / 4]), 20)
    np.testing.assert_allclose(ranges, [8.75 * np.sqrt(2)])


def test_nothing_in_range_is_inf():
    ranges = cast_rays(boxed_room(), 5.0, 5.0, np.array([0.0]), 4.4)
    assert np.isinf(ranges).all()


def test_agrees_with_walking_along_each_ray():
    world = generate_world(WorldConfig(), np.random.default_rng(4))
    rng = np.random.default_rng(0)
    cells = np.argwhere(world.free)
    step = 0.002
    distances = np.arange(0, 6, step)
    for row, col in cells[rng.integers(len(cells), size=25)]:
        x, y = world.to_position(row, col) + rng.uniform(-0.09, 0.09, 2)
        directions = rng.uniform(-np.pi, np.pi, 40)
        ranges = cast_rays(world, x, y, directions, 6)
        for direction, distance in zip(directions, ranges):
            rows = np.floor((y + distances * np.sin(direction)) / 0.2).astype(int)
            cols = np.floor((x + distances * np.cos(direction)) / 0.2).astype(int)
            rows, cols = np.clip(rows, 0, 149), np.clip(cols, 0, 199)
            walls = np.flatnonzero(world.occupied[rows, cols])
            walked = distances[walls[0]] if len(walls) else np.inf
            if walked == distance:  # both inf
                continue
            # Walking can step over the tip of a wall corner, never the reverse.
            assert distance <= walked + 1e-9
            if walked - distance > step:
                near = distance + 1e-6
                tip = world.to_cell(x + near * np.cos(direction), y + near * np.sin(direction))
                assert world.occupied[tip]


@pytest.mark.parametrize("fov, rays", [(360, 360), (180, 181), (90, 91)])
def test_field_of_view(fov, rays):
    angles = LidarConfig(fov=fov).angles()
    assert len(angles) == rays
    np.testing.assert_allclose(np.diff(angles), np.radians(1))
    assert np.abs(angles).max() <= np.radians(fov / 2) + 1e-9
    assert np.isclose(angles, 0).any()  # one ray points straight ahead


def test_the_scan_turns_with_the_drone():
    world, config = boxed_room(), LidarConfig(fov=90, range=20)
    ahead = config.angles().size // 2
    assert take_scan(world, Pose(3, 4, 0), config).ranges[ahead] == pytest.approx(6.5)
    assert take_scan(world, Pose(3, 4, np.pi / 2), config).ranges[ahead] == pytest.approx(5.5)


@pytest.mark.parametrize("bad", [{"fov": 0}, {"fov": 361}, {"range": 0}, {"rate": 0},
                                 {"ray_spacing": 0}, {"fov": 10, "ray_spacing": 20}])
def test_bad_settings_are_rejected(bad):
    with pytest.raises(ValueError):
        LidarConfig(**bad)
