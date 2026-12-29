"""The fixed time step loop that joins the world, the drone and its map."""

from dataclasses import dataclass, replace

from xplore.drone import Pose, Twist, move
from xplore.mapping import GridMap, add_scan
from xplore.sensors import take_scan


@dataclass(frozen=True)
class SimConfig:
    time_step: float = 0.05  # seconds

    def __post_init__(self):
        if self.time_step <= 0:
            raise ValueError("time_step must be positive")


class Simulation:
    def __init__(self, world, drone_config, sim_config):
        self.world, self.config, self.dt = world, drone_config, sim_config.time_step
        if drone_config.max_speed * self.dt > drone_config.radius:
            raise ValueError("the drone moves further than its radius in one time step and "
                             "could jump through a wall; lower time_step or max_speed")
        steps = 1 / (drone_config.lidar.rate * self.dt)
        self.steps_per_scan = round(steps)
        if self.steps_per_scan < 1 or abs(steps - self.steps_per_scan) > 1e-6:
            raise ValueError("the time between lidar scans must be a whole number of time steps")

        x, y = world.corner_starts(drone_config.radius)[drone_config.start_corner]
        self.pose = Pose(x, y, 0.0)
        self.twist = Twist()
        self.map = GridMap(world.resolution)
        self.steps = 0
        self.blocked = False  # is a wall stopping the drone right now?
        self.collisions = 0   # how many separate times that has happened
        self._sense()

    @property
    def time(self):
        return self.steps * self.dt

    def step(self, command):
        """Advance by one time step."""
        target, twist = move(self.pose, self.twist, command, self.config, self.dt)
        hit = self.world.collides(target.x, target.y, self.config.radius)
        if hit:  # the drone stays where it is, but can still turn
            target = replace(target, x=self.pose.x, y=self.pose.y)
            twist = replace(twist, velocity_x=0.0, velocity_y=0.0)
        self.collisions += hit and not self.blocked
        self.blocked = hit
        self.pose, self.twist = target, twist
        self.steps += 1
        if self.steps % self.steps_per_scan == 0:
            self._sense()

    def _sense(self):
        self.scan_pose = self.pose
        self.scan = take_scan(self.world, self.pose, self.config.lidar)
        add_scan(self.map, self.pose, self.scan)
