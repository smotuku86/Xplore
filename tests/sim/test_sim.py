"""Tests for the simulation loop.

`move` is replaced by a simple stand-in, so these test the loop on its own.
"""

from dataclasses import replace

import numpy as np
import pytest

import xplore.sim
from xplore.drone import Command, DroneConfig, Pose, Twist
from xplore.sensors import LidarConfig
from xplore.sim import SimConfig, Simulation
from xplore.world import WorldConfig, generate_world


@pytest.fixture(autouse=True)
def simple_motion(monkeypatch):
    def slide(pose, twist, command, config, dt):
        twist = Twist(command.velocity_x, command.velocity_y, command.angular_z)
        return Pose(pose.x + twist.velocity_x * dt, pose.y + twist.velocity_y * dt,
                    pose.heading + twist.angular_z * dt), twist
    monkeypatch.setattr(xplore.sim, "move", slide)


def make(**drone):
    world = generate_world(WorldConfig(), np.random.default_rng(0))
    return Simulation(world, DroneConfig(**drone), SimConfig())


def test_walls_stop_the_drone_but_not_its_turning():
    sim = make()
    start = sim.pose
    for _ in range(20):
        sim.step(Command(velocity_x=-1, angular_z=1))
        assert not sim.world.collides(sim.pose.x, sim.pose.y, sim.config.radius)
    assert sim.blocked
    assert start.x - sim.pose.x < 0.2
    assert sim.pose.heading == pytest.approx(1)
    assert sim.twist == Twist(0, 0, 1)


def test_leaning_on_a_wall_is_one_collision():
    sim = make()
    for forward in [-1] * 20 + [1] * 10 + [-1] * 20:
        sim.step(Command(velocity_x=forward))
    assert sim.collisions == 2


def test_scans_happen_at_the_lidar_rate(monkeypatch):
    calls = []
    monkeypatch.setattr(xplore.sim, "add_scan", lambda *args: calls.append(args))
    sim = make(lidar=LidarConfig(rate=5))
    for _ in range(40):
        sim.step(Command())
    assert sim.time == pytest.approx(2)
    assert len(calls) == 1 + 10  # one before the first step


def test_start_corner():
    starts = {(sim.pose.x, sim.pose.y) for sim in (make(start_corner=i) for i in range(4))}
    assert len(starts) == 4


def test_settings_that_could_skip_walls_or_scans_are_rejected():
    with pytest.raises(ValueError, match="jump through a wall"):
        make(max_speed=10)
    with pytest.raises(ValueError, match="whole number"):
        make(lidar=LidarConfig(rate=7))


def test_the_viewer_changes_nothing():
    import matplotlib
    matplotlib.use("Agg")
    from xplore.viewer import Viewer

    watched, alone = make(), make()
    viewer = Viewer(watched)
    for _ in range(30):
        for sim in (watched, alone):
            sim.step(Command(velocity_x=1, velocity_y=1, angular_z=1))
        viewer.draw()
    viewer.fig.canvas.draw()
    assert watched.pose == alone.pose
    np.testing.assert_array_equal(watched.map.cells, alone.map.cells)
