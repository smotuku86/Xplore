# World

The world is the true floor plan of the building: where the walls are, and where a drone can physically go. The code is in [xplore/world.py](../../xplore/world.py).

![Six generated floor plans](examples.png)

*Seeds 0 to 5 with the default settings. Blue dots are the corner start positions.*

- [How the floor is represented](#how-the-floor-is-represented)
- [How a floor plan is made](#how-a-floor-plan-is-made)
- [Watch one being made](#watch-one-being-made)
- [Using a world](#using-a-world)
- [Settings](#settings)
- [Tests](#tests)
- [Limitations](#limitations)

## How the floor is represented

The floor is a grid of square cells, each either wall or free. By default a cell is 0.2 m wide, so a 40 × 30 m building has 200 columns and 150 rows.

Positions are `(x, y)` in metres, but grids are indexed `[row, col]`. Row follows `y` and column follows `x`, so the order swaps. `to_cell` and `to_position` convert between them.

## How a floor plan is made

`generate_world(config, rng)` starts with solid wall and carves out the building.

```
 1. Solid wall      2. Hallways        3. Rooms           4. Doors
 ┌───────────┐      ┌─────┬─┬───┐      ┌──┬──┬─┬───┐      ┌──┬──┬─┬───┐
 │███████████│      │     │ │   │      │  │  │ │   │      │  │    │   │
 │███████████│      │     │ │   │      │  │  │ │   │      │  │  │     │
 │███████████│  →   │     │ │   │  →   ├──┴──┤ ├───┤  →   ├─ ┴──┤ ├───┤
 │███████████│      │     │ │   │      │     │ │   │      │     │     │
 │███████████│      │     │ │   │      │     │ │   │      │       │   │
 └───────────┘      └─────┴─┴───┘      └─────┴─┴───┘      └─────┴─┴───┘
```

1. **Start with solid wall.** Each area carved out gets its own number, so later steps can tell rooms apart.
2. **Cut the hallways.** The number of hallways is fixed or drawn from a range. Each one is cut across the longer side of the largest remaining piece, which spreads them out.
3. **Split the rest into rooms.** Each remaining piece is cut in two by a wall, again and again, until no side is longer than `max_room`. This is called *binary space partitioning*. Rooms never overlap, because every cut only divides existing space.
4. **Add doors.** See below.

### Why every room can be reached

Random doors alone could leave a room sealed off. Instead, each area is treated as a node in a graph, and each shared wall long enough for a door as a possible connection.

The generator goes through those walls in random order, but takes hallway junctions first, then rooms beside hallways, then walls between two rooms:

| The two areas are... | Result |
|---|---|
| Both hallways | The whole shared wall is opened |
| A room and a hallway | A door is always added |
| Two rooms not yet connected by any route | A door is always added |
| Two rooms already connected | A door is added with probability `extra_door_prob` |

A room that touches two hallways gets a door to each. Joining only areas that are not yet connected is Kruskal's algorithm for building a *spanning tree*, and it guarantees that everything is joined up. The hallway doors and the extra doors create loops, so there is often more than one route. If any area were still cut off at the end, generation would stop with an error.

### Repeatability

All randomness comes from the generator passed in as `rng`. The same seed and settings always give the same building, so different exploration strategies can be compared on identical floors.

## Watch one being made

```
python tests/world/watch_generation.py
```

This opens a window and pauses after every hallway, room and door. The map is on the left and the raw numbers in the array are on the right. Red boxes mark what just changed. In the array, 0 is wall, hallways are numbered first, then rooms, and all doors share the last number.

| Key | Action |
|---|---|
| Space or → | Next step |
| ← | Previous step |
| N | Skip to the next stage |
| A | Play or pause automatically |
| Q | Quit |

Use `--seed 3` for a different building. By default it uses a small building, [configs/world_demo.yaml](../../configs/world_demo.yaml), so that all the numbers fit. To watch a full-size one, add `--config configs/stage1.yaml`. The right side then shows only the part around the latest change, marked by a dashed box on the map.

## Using a world

Run this from the repository root:

```python
import numpy as np
from xplore.world import WorldConfig, generate_world

world = generate_world(WorldConfig(corridors=3), np.random.default_rng(seed=0))

starts = world.corner_starts(radius=0.25)   # four (x, y) positions
x, y = starts[0]
world.collides(x, y, radius=0.25)           # False: a safe place to be
```

| Member | Purpose |
|---|---|
| `occupied`, `free` | True/false grids of wall and free cells |
| `to_cell`, `to_position` | Convert between metres and cells |
| `collides` | Whether a disc at a position touches a wall or leaves the building |
| `drone_space` | Cells where the centre of a drone can be |
| `corner_starts` | The closest legal position to each corner |

`drone_space` thickens every wall by the drone's radius. The drone can then be treated as a single point, which is much simpler to plan for. This is called *configuration space*.

Only the sensors, collision checks and metrics should use the true world. Drones must work from what they have sensed, or the results would mean nothing.

To follow the build in code, pass a function as `on_step`. `generate_world` calls it after each change with the stage name, a message and a copy of the numbered grid. This is what `watch_generation.py` uses.

## Settings

These are in the `world` section of [configs/stage1.yaml](../../configs/stage1.yaml). Lengths are in metres.

| Setting | Default | Meaning |
|---|---|---|
| `width`, `height` | 40, 30 | Building size |
| `resolution` | 0.2 | Width of one grid cell |
| `min_room` | 3.4 | Shortest allowed room side |
| `max_room` | 9.0 | Rooms longer than this are always split |
| `corridors` | [1, 4] | Number of hallways: a fixed number such as `3`, or a range |
| `corridor_width` | 2.0 | Hallway width |
| `door_width` | 1.0 | Door width |
| `extra_door_prob` | 0.25 | Chance of a door between two rooms that are already connected |

Combinations that can't work give an error, such as rooms too small to guarantee space for a door, or more hallways than the building can fit.

To see the effect of a change, redraw the plans:

```
python scripts/show_world.py --seeds 6
```

The image is saved to `runs/worlds.png`. Use `--config` to read a different settings file and `--out` to save somewhere else.

## Tests

The tests are in [tests/world/test_world.py](../../tests/world/test_world.py). Run them with:

```
python -m pytest tests/world -q
```

| What is checked | How |
|---|---|
| Everything is reachable | On 100 seeds, a flood fill from one corner must reach every free cell. A second fill, using `drone_space`, confirms that the drone's body fits everywhere it needs to go. |
| Results repeat | The same seed gives an identical grid, and a different seed gives a different one. |
| Watching changes nothing | A floor made with the step-by-step hook is identical to one made without it. |
| The building is enclosed | The outer edge is solid wall. |
| Collisions are correct | Hand-worked cases around a single wall cell, plus agreement between `collides` and `drone_space` on every cell of one floor. |
| Rooms open onto hallways | On 50 seeds, every wall shared by a room and a hallway has a door. |
| Hallway counts are right | Fixed counts from 0 to 5 on 20 seeds each, and a range that must produce every value in it. |
| Bad settings are rejected | Invalid hallway settings, too many hallways, and rooms that are too small all raise errors. |

A *flood fill* starts at one cell and keeps spreading to free neighbours until it finds nothing new. Any free cell it misses is sealed off.

The tests read their settings from `configs/stage1.yaml`, so editing that file also changes what is tested.

## Limitations

- Rooms are empty rectangles, with no furniture or other obstacles.
- Doorways are always open.
- Hallways do not always meet. Two parallel ones may be connected only through the rooms between them.
- There are no entrances in the outer wall. Drones start just inside the corners.
