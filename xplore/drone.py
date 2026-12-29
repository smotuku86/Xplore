"""Drone state and motion.

Angles are in radians, measured anticlockwise from the +x axis.
"""

from dataclasses import dataclass, field

import numpy as np

from xplore.sensors import LidarConfig


@dataclass(frozen=True)
class DroneConfig:
    radius: float = 0.25
    max_speed: float = 1.0        # metres per second, in any direction
    max_turn_rate: float = 120.0  # degrees per second
    start_corner: int = 0         # 0 to 3, in the order of World.corner_starts
    lidar: LidarConfig = field(default_factory=LidarConfig)

    def __post_init__(self):
        if self.radius <= 0 or self.max_speed <= 0 or self.max_turn_rate <= 0:
            raise ValueError("drone radius, max_speed and max_turn_rate must be positive")
        if self.start_corner not in range(4):
            raise ValueError("start_corner must be 0, 1, 2 or 3")

    @classmethod
    def from_dict(cls, settings):
        """Build from the `drone` section of a config file."""
        settings = dict(settings)
        return cls(lidar=LidarConfig(**settings.pop("lidar", {})), **settings)

    @property
    def max_turn_rate_rad(self):
        """The turn limit in radians per second, to match angular_z."""
        return np.radians(self.max_turn_rate)


@dataclass(frozen=True)
class Pose:
    x: float        # metres, world frame
    y: float
    heading: float  # radians, from -pi to pi


@dataclass(frozen=True)
class Twist:
    """The drone's current velocity in the body frame: x is forward, y is left.

    Holds the same three numbers a ROS 2 Twist message uses for a planar robot:
    linear.x, linear.y and angular.z.
    """
    velocity_x: float = 0.0  # metres per second
    velocity_y: float = 0.0  # metres per second
    angular_z: float = 0.0  # radians per second, positive is anticlockwise


@dataclass(frozen=True)
class Command:
    """The velocity the drone is asked to have, in the body frame like Twist.

    It is a target, not a change: a command of 0, 0, 0 means stop.
    """
    velocity_x: float = 0.0  # metres per second
    velocity_y: float = 0.0  # metres per second
    angular_z: float = 0.0  # radians per second, positive is anticlockwise


def move(pose, twist, command, config, dt):
    """Where the drone ends up after following a command for dt seconds.

    Parameters:
      pose: the drone's current Pose, in the world frame
      twist: the drone's current Twist, in the body frame. Not used yet, because
             the drone reaches the commanded velocity instantly. An acceleration
             limit would need it.
      command: the requested velocity as a Command, in the body frame
      config: the DroneConfig object
      dt: the time step in seconds
    Returns the new Pose and the new Twist, in the same frames.

    Walls are not considered here; the simulator checks for collisions.

    The steps are:
      1. Limit the speed to config.max_speed. The limit is on the length of the
         (velocity_x, velocity_y) vector, so its direction must not change.
      2. Limit the turn rate to config.max_turn_rate_rad, in both directions.
      3. Rotate the velocity from the body frame into the world frame, using
         the heading at the start of the step.
      4. Multiply by dt and add to the pose (Euler integration).
      5. Wrap the new heading into the range -pi to pi.
    Check with: python -m pytest tests/drone -q
    """
    # Limit the speed to config.max_speed
    twist = Twist(command.velocity_x, command.velocity_y, command.angular_z)
    if twist.velocity_x ** 2 + twist.velocity_y ** 2 > config.max_speed ** 2:
        speed = np.sqrt(twist.velocity_x ** 2 + twist.velocity_y ** 2)
        scale = config.max_speed / speed
        twist = Twist(twist.velocity_x * scale, twist.velocity_y * scale, twist.angular_z)
    # Limit the turn rate to config.max_turn_rate_rad
    if abs(twist.angular_z) > config.max_turn_rate_rad:
        twist = Twist(twist.velocity_x, twist.velocity_y, np.sign(twist.angular_z) * config.max_turn_rate_rad)

    # Rotate the velocity from the body frame into the world frame
    world_velocity_x = twist.velocity_x * np.cos(pose.heading) - twist.velocity_y * np.sin(pose.heading)
    world_velocity_y = twist.velocity_x * np.sin(pose.heading) + twist.velocity_y * np.cos(pose.heading)

    # Add the velocity to the pose
    new_x = pose.x + world_velocity_x * dt
    new_y = pose.y + world_velocity_y * dt
    new_heading = pose.heading + twist.angular_z * dt
    # Wrap the new heading into the range -pi to pi
    new_heading = np.arctan2(np.sin(new_heading), np.cos(new_heading))

    pose = Pose(new_x, new_y, new_heading)
    return pose, twist
