from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
import yaml

from xplore.world import (World, WorldConfig, _cut_corridors, _shared_walls, flood_fill,
                          generate_world)

CONFIG = yaml.safe_load(
    (Path(__file__).resolve().parents[2] / "configs/stage1.yaml").read_text())
WORLD = WorldConfig(**CONFIG["world"])
RADIUS = CONFIG["drone"]["radius"]


def make(seed):
    return generate_world(WORLD, np.random.default_rng(seed))


@pytest.mark.parametrize("seed", range(100))
def test_everything_is_reachable(seed):
    world = make(seed)
    starts = [world.to_cell(*s) for s in world.corner_starts(RADIUS)]
    assert len(set(starts)) == 4
    # No sealed-off free space.
    np.testing.assert_array_equal(flood_fill(world.free, starts[0]), world.free)
    # Stronger: the drone's body fits through every door.
    space = world.drone_space(RADIUS)
    np.testing.assert_array_equal(flood_fill(space, starts[0]), space)


def corridor_count(config, seed):
    regions = np.zeros((config.cells(config.height), config.cells(config.width)), dtype=int)
    corridors, _ = _cut_corridors(regions, config, np.random.default_rng(seed))
    assert set(np.unique(regions)) - {0} == corridors  # each one was really drawn
    return len(corridors)


@pytest.mark.parametrize("count", range(6))
def test_fixed_corridor_count(count):
    config = replace(WORLD, corridors=count)
    for seed in range(20):
        assert corridor_count(config, seed) == count
        world = generate_world(config, np.random.default_rng(seed))
        space = world.drone_space(RADIUS)
        start = world.to_cell(*world.corner_starts(RADIUS)[0])
        np.testing.assert_array_equal(flood_fill(space, start), space)


def test_corridor_range_uses_every_value():
    config = replace(WORLD, corridors=[1, 4])
    assert {corridor_count(config, seed) for seed in range(100)} == {1, 2, 3, 4}


@pytest.mark.parametrize("seed", range(50))
def test_rooms_have_a_door_to_every_corridor_they_touch(seed):
    steps = []
    world = generate_world(WORLD, np.random.default_rng(seed), lambda *step: steps.append(step))
    corridors = sum(stage == "Hallways" for stage, _, _ in steps)  # numbered first
    before_doors = [grid for stage, _, grid in steps if stage == "Rooms"][-1]
    checked = 0
    for (a, b), wall in _shared_walls(before_doors).items():
        if a <= corridors < b:
            assert any(world.free[cell] for cell in wall), f"room {b} has no door to corridor {a}"
            checked += 1
    assert checked > 0


def test_too_many_corridors_is_an_error():
    with pytest.raises(ValueError, match="corridors fit"):
        generate_world(replace(WORLD, corridors=50), np.random.default_rng(0))


@pytest.mark.parametrize("bad", [-1, 2.5, "3", True, [4, 1], [1, 2, 3], [1, 2.5], None])
def test_bad_corridor_setting_is_rejected(bad):
    with pytest.raises(ValueError):
        WorldConfig(corridors=bad)


def test_same_seed_same_world():
    np.testing.assert_array_equal(make(7).occupied, make(7).occupied)
    assert (make(7).occupied != make(8).occupied).any()


def test_watching_does_not_change_the_world():
    steps = []
    watched = generate_world(WORLD, np.random.default_rng(7), lambda *step: steps.append(step))
    np.testing.assert_array_equal(watched.occupied, make(7).occupied)
    stages = [stage for stage, _, _ in steps]
    assert list(dict.fromkeys(stages)) == ["Solid wall", "Hallways", "Rooms", "Doors"]
    # Every step carves something, and the last grid is the finished floor.
    free = [int((grid != 0).sum()) for _, _, grid in steps]
    assert free == sorted(set(free))
    np.testing.assert_array_equal(steps[-1][2] == 0, watched.occupied)


def test_building_is_enclosed():
    grid = make(0).occupied
    assert grid[0].all() and grid[-1].all() and grid[:, 0].all() and grid[:, -1].all()


def test_drone_space_agrees_with_collision_check():
    world = make(3)
    space = world.drone_space(RADIUS)
    for row, col in np.ndindex(space.shape):
        assert space[row, col] != world.collides(*world.to_position(row, col), RADIUS)


def test_collision_with_one_wall_cell():
    grid = np.zeros((10, 10), dtype=bool)
    grid[5, 5] = True  # occupies x and y from 5 to 6
    world = World(grid, 1.0)
    assert world.collides(4.6, 5.5, 0.5)
    assert not world.collides(4.4, 5.5, 0.5)
    # Diagonally, the corner is 0.57 away, so the disc misses it.
    assert not world.collides(4.6, 4.6, 0.5)
    assert world.collides(0.4, 3.0, 0.5)  # leaves the building


def test_flood_fill_stops_at_walls():
    passable = np.ones((5, 5), dtype=bool)
    passable[:, 2] = False
    assert flood_fill(passable, (0, 0)).sum() == 10


def test_impossible_config_is_rejected():
    with pytest.raises(ValueError):
        WorldConfig(min_room=2.0)
