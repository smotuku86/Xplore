"""Tests for `move`, the drone's motion model."""

import numpy as np
import pytest

from xplore.drone import Command, DroneConfig, Pose, Twist, move

CONFIG = DroneConfig(max_speed=2.0, max_turn_rate=90.0)


def go(pose, command, config, dt, twist=Twist()):
    """The new pose only."""
    return move(pose, twist, command, config, dt)[0]


def check(pose, x, y, heading):
    assert (pose.x, pose.y, pose.heading) == pytest.approx((x, y, heading), abs=1e-9)


def test_no_command_means_no_movement():
    check(go(Pose(1, 2, 0.5), Command(), CONFIG, 0.1), 1, 2, 0.5)


@pytest.mark.parametrize("heading, x, y", [(0, 0.1, 0), (90, 0, 0.1), (180, -0.1, 0), (-90, 0, -0.1)])
def test_forward_follows_the_heading(heading, x, y):
    pose = Pose(0, 0, np.radians(heading))
    end = go(pose, Command(velocity_x=1), CONFIG, 0.1)
    assert (end.x, end.y) == pytest.approx((x, y), abs=1e-9)


def test_left_is_to_the_left_of_the_heading():
    check(go(Pose(0, 0, 0), Command(velocity_y=1), CONFIG, 0.1), 0, 0.1, 0)
    check(go(Pose(0, 0, np.pi / 2), Command(velocity_y=1), CONFIG, 0.1), -0.1, 0, np.pi / 2)


def test_top_speed_is_the_same_in_every_direction():
    for forward, left in [(9, 0), (0, -9), (2, 2), (-6, 8)]:
        end = go(Pose(0, 0, 0), Command(forward, left), CONFIG, 0.1)
        assert np.hypot(end.x, end.y) == pytest.approx(0.2)
        assert np.arctan2(end.y, end.x) == pytest.approx(np.arctan2(left, forward))


def test_slow_commands_are_not_sped_up():
    check(go(Pose(0, 0, 0), Command(0.3, 0.4), CONFIG, 1.0), 0.3, 0.4, 0)


@pytest.mark.parametrize("sign", [1, -1])
def test_turning_and_its_limit(sign):
    check(go(Pose(0, 0, 0), Command(angular_z=sign * 0.5), CONFIG, 0.1), 0, 0, sign * 0.05)
    check(go(Pose(0, 0, 0), Command(angular_z=sign * 50), CONFIG, 0.1), 0, 0, sign * np.radians(9))


def test_heading_wraps_past_half_a_turn():
    end = go(Pose(0, 0, np.radians(175)), Command(angular_z=9), CONFIG, 0.1)
    assert end.heading == pytest.approx(np.radians(-176))
    end = go(Pose(0, 0, np.radians(-175)), Command(angular_z=-9), CONFIG, 0.1)
    assert end.heading == pytest.approx(np.radians(176))


def test_a_zero_command_stops_a_moving_drone():
    pose, twist = move(Pose(1, 2, 0.5), Twist(1, 1, 1), Command(), CONFIG, 0.1)
    check(pose, 1, 2, 0.5)
    assert twist == Twist(0, 0, 0)


def test_twist_is_in_the_body_frame():
    # Facing up the world's y axis, forward is still velocity_x.
    _, twist = move(Pose(0, 0, np.pi / 2), Twist(), Command(1, 0.5, 0.2), CONFIG, 0.1)
    assert twist == Twist(1, 0.5, 0.2)


def test_twist_is_the_velocity_after_limits():
    _, twist = move(Pose(0, 0, 1), Twist(), Command(6, 8, 50), CONFIG, 0.1)
    assert (twist.velocity_x, twist.velocity_y) == pytest.approx((1.2, 1.6))
    assert twist.angular_z == pytest.approx(np.radians(90))


def test_holding_forward_goes_straight_at_a_steady_speed():
    pose, twist = Pose(0, 0, np.pi / 2), Twist()
    for _ in range(10):
        pose, twist = move(pose, twist, Command(velocity_x=1), CONFIG, 0.1)
    check(pose, 0, 1, np.pi / 2)
