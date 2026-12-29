"""Fly the drone by hand and watch its map fill in.

W A S D move forward, left, back and right, as seen by the drone.
J and L turn left and right. F is a full stop. Q quits.

Usage: python scripts/drive.py [--seed 0] [--fov 90] [--range 5] [--speed 1]
"""

import argparse
import sys
import time
from dataclasses import replace
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from xplore.drone import Command, DroneConfig
from xplore.sim import SimConfig, Simulation
from xplore.viewer import Viewer
from xplore.world import WorldConfig, generate_world

HELP = "W A S D move     J L turn left and right     F full stop     Q quit"
FRAME = 0.04          # seconds between frames
RELEASE_DELAY = 0.08  # seconds


class Keyboard:
    """Which keys are held down.

    While a key is held, Linux repeats it as quick release and press pairs. A
    release therefore only counts if no press follows within RELEASE_DELAY.

    F also forgets every other key, so the drone stays stopped until a movement
    key is pressed again.
    """

    def __init__(self):
        self.released = {}  # key: when it was released, or None while it is down

    def press(self, key):
        if key == "f":
            self.released.clear()
        self.released[key] = None

    def release(self, key, now):
        if key in self.released:
            self.released[key] = now

    def held(self, now):
        return {key for key, at in self.released.items()
                if at is None or now - at < RELEASE_DELAY}


def command_from_keys(held, config):
    """Full speed along each held direction. Opposite keys cancel out.

    F overrides everything else and commands zero velocity.
    """
    if "f" in held:
        return Command()

    def axis(positive, negative):
        return (positive in held) - (negative in held)

    return Command(velocity_x=axis("w", "s") * config.max_speed,
                   velocity_y=axis("a", "d") * config.max_speed,
                   angular_z=axis("j", "l") * config.max_turn_rate_rad)


def load(args):
    settings = yaml.safe_load(args.config.read_text())
    seed = settings["seed"] if args.seed is None else args.seed
    drone = DroneConfig.from_dict(settings["drone"])
    lidar = replace(drone.lidar, **{name: value for name, value in
                                    (("fov", args.fov), ("range", args.range)) if value is not None})
    drone = replace(drone, lidar=lidar, max_speed=args.speed or drone.max_speed)
    world = generate_world(WorldConfig(**settings["world"]), np.random.default_rng(seed))
    return Simulation(world, drone, SimConfig(**settings["sim"])), seed


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=ROOT / "configs/stage1.yaml")
    parser.add_argument("--seed", type=int, help="default: the seed in the config file")
    parser.add_argument("--fov", type=float, help="lidar field of view in degrees")
    parser.add_argument("--range", type=float, help="lidar range in metres")
    parser.add_argument("--speed", type=float, help="top speed in metres per second")
    sim, seed = load(parser.parse_args())

    # Turn off matplotlib's own shortcuts, which use some of the same keys.
    for name in plt.rcParams:
        if name.startswith("keymap."):
            plt.rcParams[name] = []
    viewer = Viewer(sim, f"Seed {seed}")
    viewer.fig.text(0.5, 0.02, HELP, ha="center", fontsize=11)
    keyboard = Keyboard()
    last, owed = time.monotonic(), 0.0

    def on_press(event):
        key = (event.key or "").lower()
        if key == "q":
            plt.close(viewer.fig)
        elif key:
            keyboard.press(key)

    def on_frame():
        # Run as many fixed steps as real time allows. The step size never
        # changes, so a slow screen cannot affect the physics.
        nonlocal last, owed
        now = time.monotonic()
        owed = min(owed + now - last, 0.25)  # after a stall, do not try to catch up
        last = now
        command = command_from_keys(keyboard.held(now), sim.config)
        while owed >= sim.dt:
            sim.step(command)
            owed -= sim.dt
        viewer.draw()

    canvas = viewer.fig.canvas
    canvas.mpl_connect("key_press_event", on_press)
    canvas.mpl_connect("key_release_event",
                       lambda event: keyboard.release((event.key or "").lower(), time.monotonic()))
    timer = canvas.new_timer(interval=int(FRAME * 1000))
    timer.add_callback(on_frame)
    timer.start()
    print(HELP)
    plt.show()


if __name__ == "__main__":
    main()
