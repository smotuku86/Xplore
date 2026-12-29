# Driving

This part puts one drone in the building and lets you fly it by hand. It senses the floor with a simulated lidar and draws its own map from what it sees.

```
python scripts/drive.py --seed 0 --fov 90
```

The true floor is on the left, with the lidar's view in orange. The drone's own map is on the right, where grey means unknown.

| Key | Action |
|---|---|
| W, S | Forward, back |
| A, D | Slide left, slide right |
| J, L | Turn left, turn right |
| F | Full stop: commands zero velocity until you press a movement key again |
| Q | Quit |

Directions are as seen by the drone, whose nose is the red line. After it turns to face up the screen, W moves it up the screen.

## What happens in each time step

```
keys → Command → move → collision check → new Pose, Twist → take_scan → add_scan → map
                (drone.py)   (world.py)                     (sensors.py) (mapping.py)
```

Time advances in fixed steps of `time_step` seconds, and a scan is taken every few steps to match the lidar's `rate`. If a move would touch a wall, the drone stays where it is but can still turn.

## `move`: from a command to a new pose

A *pose* is a position and a heading in the **world frame**, whose axes are fixed to the building. A *command* is the velocity we want, in the **body frame**, whose axes are fixed to the drone: `velocity_x` is forward, `velocity_y` is left and `angular_z` is the turn rate. ROS 2 drives planar robots with the same three numbers, in a `Twist` message.

The drone's *twist* is the velocity it actually has, after limits and collisions. It is also in the body frame, as in a ROS 2 `Odometry` message, so commands and twists can be compared directly.

A command is a target, not a change in velocity. A command of 0, 0, 0 therefore means stop.

`move` therefore has to rotate the velocity by the heading before adding it to the position. It also enforces the limits a real drone has. The speed limit applies to the length of the velocity vector. Limiting forward and left separately would let the drone go 41% faster diagonally.

## `add_scan`: from distances to a map

A scan is a list of angles and distances. Each ray says two things: everything along it is free, and there is a wall where it stopped. A ray that hits nothing within range has the distance `inf`, so it shows free space but no wall.

The result is an *occupancy grid*, in which every cell is unknown, free or occupied. The lidar has no noise, so one look at a cell settles it. With a noisy sensor, each cell would hold a probability instead.

## What the drone knows

The drone knows its own pose exactly, and nothing about the building, including its size. Its map starts empty and grows as it sees more. The viewer shows the map inside the building's outline only to make the two sides easy to compare.

## Settings

These are in the `drone` section of [configs/stage1.yaml](../../configs/stage1.yaml), except `time_step`, which is in `sim`.

| Setting | Default | Meaning | Override |
|---|---|---|---|
| `radius` | 0.25 | Drone radius in metres | |
| `max_speed` | 1.0 | Metres per second | `--speed` |
| `max_turn_rate` | 120 | Degrees per second | |
| `start_corner` | 0 | Which corner to start in, 0 to 3 | |
| `lidar.range` | 5.0 | Metres | `--range` |
| `lidar.fov` | 360 | Field of view in degrees, centred on the heading | `--fov` |
| `lidar.ray_spacing` | 1.0 | Degrees between rays | |
| `lidar.rate` | 10 | Scans per second | |
| `time_step` | 0.05 | Seconds | |

Two combinations give an error: a drone fast enough to jump through a wall in one time step, and a scan rate that does not fit a whole number of time steps.

## Tests

| Folder | What is checked |
|---|---|
| [tests/drone](../../tests/drone/) | `move`: directions, speed and turn limits, heading wrap |
| [tests/mapping](../../tests/mapping/) | `add_scan` against hand-worked rays, and that a map never contradicts the true floor; map growth |
| [tests/sensors](../../tests/sensors/) | Lidar distances against known rooms and against a slower method; field of view |
| [tests/sim](../../tests/sim/) | Collisions, scan timing, keyboard handling, and that the viewer changes nothing |
