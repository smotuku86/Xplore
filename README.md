# Xplore

A 2D simulator for drones exploring the floor of a large building. The aim is to measure how much teamwork helps them explore.

**Current state:** the simulator can generate random floor plans, and you can fly one drone through them by hand while it maps what its lidar sees. It cannot explore on its own yet.

![Six generated floor plans](docs/world/examples.png)

*Six generated floors. Black lines are walls, gaps are doorways, and blue dots mark the corner positions where drones will start.*

## Setup

Developed with Python 3.10 on Ubuntu 22.04. From the repository root:

```
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Draw some floor plans

```
python scripts/show_world.py --seeds 6
```

This saves an image to `runs/worlds.png`. The settings are in [configs/stage1.yaml](configs/stage1.yaml).

To watch one being built step by step, run `python tests/world/watch_generation.py`.

## Fly a drone

```
python scripts/drive.py --seed 0 --fov 90
```

W A S D moves the drone, J and L turn it, and F stops it. See [Driving](docs/driving/README.md) for the details and settings.

## Run the tests

```
python -m pytest -q
```

## What's in the repository

| Path | Contents |
|---|---|
| [xplore/world.py](xplore/world.py) | Floor plan generation, collision checks and reachability |
| [xplore/sensors.py](xplore/sensors.py) | Simulated lidar |
| [xplore/drone.py](xplore/drone.py) | Drone settings, pose and motion |
| [xplore/mapping.py](xplore/mapping.py) | The drone's own map |
| [xplore/sim.py](xplore/sim.py) | The time step loop |
| [xplore/viewer.py](xplore/viewer.py) | Live view |
| [configs/](configs/) | Settings, in YAML |
| [scripts/](scripts/) | Command-line tools |
| [tests/](tests/) | Automated tests, with a folder for each component |
| [docs/](docs/) | A folder of documentation for each component |

## Documentation

- [World](docs/world/README.md): how floor plans are made, configured and tested
- [Driving](docs/driving/README.md): how the drone moves, senses and maps, and how to fly it
