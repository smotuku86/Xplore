"""The true floor plan: generation, collision checks and reachability.

Only sensors, collision checks and metrics may use this module's data. Drones
work from their own maps.

Conventions: positions are (x, y) in metres with the origin at the grid corner.
Grids are indexed [row, col], where row follows y and col follows x.
"""

from collections import deque
from dataclasses import dataclass

import numpy as np

WALL = 0  # region label for walls; rooms and corridors are numbered from 1


@dataclass(frozen=True)
class WorldConfig:
    width: float = 40.0
    height: float = 30.0
    resolution: float = 0.2
    min_room: float = 3.4
    max_room: float = 9.0
    corridor_width: float = 2.0
    corridors: object = (1, 4)  # a fixed number, or a (low, high) range
    door_width: float = 1.0
    extra_door_prob: float = 0.25

    def cells(self, length):
        return int(round(length / self.resolution))

    @property
    def corridor_range(self):
        """Fewest and most corridors, both inclusive."""
        if isinstance(self.corridors, int):
            return self.corridors, self.corridors
        return tuple(self.corridors)

    def __post_init__(self):
        limits = [self.corridors] * 2 if isinstance(self.corridors, int) else self.corridors
        if (not isinstance(limits, (list, tuple)) or len(limits) != 2
                or any(type(n) is not int for n in limits)
                or not 0 <= limits[0] <= limits[1]):
            raise ValueError("corridors must be a whole number or a [low, high] range")
        door, room = self.cells(self.door_width), self.cells(self.min_room)
        if door < 1:
            raise ValueError("door_width is smaller than one cell")
        # A room side may face two rooms with a wall between them. This size
        # ensures at least one of the two shared walls can hold a door.
        if room < 2 * (door + 2) + 1:
            raise ValueError("min_room is too small for door_width")
        if self.cells(self.corridor_width) < door + 2:
            raise ValueError("corridor_width is too small for door_width")
        if self.cells(self.max_room) < 2 * room + 1:
            raise ValueError("max_room must fit two min_room rooms and a wall")
        if min(self.cells(self.width), self.cells(self.height)) < room + 2:
            raise ValueError("the building is too small for one room")


class World:
    def __init__(self, occupied, resolution):
        self.occupied = occupied
        self.resolution = resolution

    @property
    def free(self):
        return ~self.occupied

    def to_cell(self, x, y):
        return int(np.floor(y / self.resolution)), int(np.floor(x / self.resolution))

    def to_position(self, row, col):
        """Centre of a cell."""
        return (col + 0.5) * self.resolution, (row + 0.5) * self.resolution

    def collides(self, x, y, radius):
        """Does a disc overlap a wall or leave the building?"""
        rows, cols = self.occupied.shape
        res = self.resolution
        if not (radius <= x <= cols * res - radius and radius <= y <= rows * res - radius):
            return True
        r0, c0 = self.to_cell(x - radius, y - radius)
        r1, c1 = self.to_cell(x + radius, y + radius)
        for row in range(r0, min(r1, rows - 1) + 1):
            for col in range(c0, min(c1, cols - 1) + 1):
                if self.occupied[row, col]:
                    # Distance from the disc centre to the nearest point of the cell.
                    dx = x - np.clip(x, col * res, (col + 1) * res)
                    dy = y - np.clip(y, row * res, (row + 1) * res)
                    if dx * dx + dy * dy < radius * radius:
                        return True
        return False

    def drone_space(self, radius):
        """Cells whose centre a drone of this radius can occupy.

        This is the configuration space: growing the walls by the radius lets
        us treat the drone as a single point.
        """
        return ~inflate(self.occupied, radius, self.resolution)

    def corner_starts(self, radius):
        """The legal cell nearest each building corner, as (x, y) positions."""
        cells = np.argwhere(self.drone_space(radius))
        rows, cols = self.occupied.shape
        corners = [(0, 0), (0, cols - 1), (rows - 1, 0), (rows - 1, cols - 1)]
        starts = []
        for corner in corners:
            dist_sq = ((cells - corner) ** 2).sum(axis=1)
            starts.append(self.to_position(*cells[dist_sq.argmin()]))
        return starts


def inflate(occupied, radius, resolution):
    """Grow occupied cells by radius. Cells beyond the grid count as occupied."""
    reach = int(np.ceil(radius / resolution + 0.5))
    padded = np.pad(occupied, reach, constant_values=True)
    result = occupied.copy()
    rows, cols = occupied.shape
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            # From this cell's centre to the nearest edge of the offset cell.
            gap = np.hypot(max(abs(dr) - 0.5, 0), max(abs(dc) - 0.5, 0)) * resolution
            if gap < radius:
                result |= padded[reach + dr : reach + dr + rows, reach + dc : reach + dc + cols]
    return result


def flood_fill(passable, start):
    """Cells reachable from start, moving in 4 directions."""
    seen = np.zeros_like(passable)
    if not passable[start]:
        return seen
    seen[start] = True
    queue = deque([start])
    while queue:
        row, col = queue.popleft()
        for r, c in ((row + 1, col), (row - 1, col), (row, col + 1), (row, col - 1)):
            if (0 <= r < passable.shape[0] and 0 <= c < passable.shape[1]
                    and passable[r, c] and not seen[r, c]):
                seen[r, c] = True
                queue.append((r, c))
    return seen


def generate_world(config, rng, on_step=None):
    """Build a random floor plan. All randomness comes from rng.

    on_step(stage, message, grid), if given, is called after each change with a
    copy of the numbered grid. It is only for watching and cannot affect the result.
    """
    def report(stage, message):
        if on_step:
            on_step(stage, message, regions.copy())

    shape = config.cells(config.height), config.cells(config.width)
    regions = np.full(shape, WALL)
    report("Solid wall", "every cell is 0")
    corridors, pieces = _cut_corridors(regions, config, rng, report)
    for piece in pieces:
        _split_rooms(regions, piece, config, rng, report)
    _add_doors(regions, corridors, config, rng, report)
    return World(regions == WALL, config.resolution)


def _no_report(stage, message):
    pass


def _cut_corridors(regions, config, rng, report=_no_report):
    """Cut the requested number of corridors through the empty floor.

    Each one goes through the largest piece left, which spreads them out.
    Returns the corridor labels and the leftover pieces, as (r0, c0, r1, c1).
    """
    low, high = config.corridor_range
    count = int(rng.integers(low, high + 1))
    room, width = config.cells(config.min_room), config.cells(config.corridor_width)
    pieces = [(1, 1, regions.shape[0] - 1, regions.shape[1] - 1)]
    corridors = set()
    for label in range(1, count + 1):
        # A corridor needs a wall on each side and space for a room beyond each.
        fits = [p for p in pieces if max(p[2] - p[0], p[3] - p[1]) >= 2 * room + width + 2]
        if not fits:
            raise ValueError(f"only {label - 1} of {count} corridors fit in this floor plan; "
                             "use fewer corridors or a larger building")
        piece = max(fits, key=lambda p: (p[2] - p[0]) * (p[3] - p[1]))
        first, (r0, c0, r1, c1), second = _cut(piece, width + 2, room, rng)
        if piece[3] - piece[1] >= piece[2] - piece[0]:
            regions[r0:r1, c0 + 1 : c1 - 1] = label
        else:
            regions[r0 + 1 : r1 - 1, c0:c1] = label
        report("Hallways", f"hallway {label} of {count} is carved as {label}")
        corridors.add(label)
        pieces.remove(piece)
        pieces += [first, second]
    return corridors, pieces


def _split_rooms(regions, piece, config, rng, report=_no_report):
    """Divide a piece with single walls until every part is room-sized.

    This is binary space partitioning.
    """
    r0, c0, r1, c1 = piece
    if max(r1 - r0, c1 - c0) <= config.cells(config.max_room):
        label = int(regions.max()) + 1
        regions[r0:r1, c0:c1] = label
        report("Rooms", f"a room is carved as {label}")
        return
    first, _, second = _cut(piece, 1, config.cells(config.min_room), rng)
    _split_rooms(regions, first, config, rng, report)
    _split_rooms(regions, second, config, rng, report)


def _cut(piece, thickness, room, rng):
    """Cut a strip across the longer side, leaving at least room on both sides.

    Returns the part before the strip, the strip, and the part after it.
    """
    r0, c0, r1, c1 = piece
    height, width = r1 - r0, c1 - c0
    a = int(rng.integers(room, max(height, width) - thickness - room + 1))
    b = a + thickness
    if width >= height:
        return (r0, c0, r1, c0 + a), (r0, c0 + a, r1, c0 + b), (r0, c0 + b, r1, c1)
    return (r0, c0, r0 + a, c1), (r0 + a, c0, r0 + b, c1), (r0 + b, c0, r1, c1)


def _shared_walls(regions):
    """Map each pair of neighbouring regions to the wall cells between them."""
    walls = {}
    for row, col in np.argwhere(regions[1:-1, 1:-1] == WALL) + 1:
        for a, b in ((regions[row, col - 1], regions[row, col + 1]),
                     (regions[row - 1, col], regions[row + 1, col])):
            if a != WALL and b != WALL and a != b:
                pair = (int(min(a, b)), int(max(a, b)))
                walls.setdefault(pair, []).append((int(row), int(col)))
    return walls


def _add_doors(regions, corridors, config, rng, report=_no_report):
    """Cut doors so that every region is reachable.

    Every room gets a door to each corridor it touches. The rest works like this:
    Regions are graph nodes and possible doors are edges. Taking edges in random
    order and keeping those that join two separate groups gives a spanning tree
    (Kruskal's algorithm), which guarantees connectivity. A few extra doors then
    add loops, so there is sometimes more than one route.
    """
    door = config.cells(config.door_width)
    # One spare cell at each end keeps doors out of corners.
    walls = {p: w for p, w in _shared_walls(regions).items() if len(w) >= door + 2}
    group = list(range(int(regions.max()) + 1))

    def find(i):
        while group[i] != i:
            i = group[i]
        return i

    pairs = sorted(walls)
    pairs = [pairs[i] for i in rng.permutation(len(pairs))]
    # Corridor junctions go first, then rooms on corridors, then room to room.
    pairs.sort(key=lambda p: -len(corridors.intersection(p)))
    door_label = len(group)  # doors share the next unused number
    for pair in pairs:
        cells = walls[pair]
        root_a, root_b = find(pair[0]), find(pair[1])
        if corridors.issuperset(pair):
            opening, reason = cells, "hallways meet, so the whole wall opens"
        elif (corridors.intersection(pair) or root_a != root_b
              or rng.random() < config.extra_door_prob):
            start = int(rng.integers(1, len(cells) - door))
            opening = cells[start : start + door]
            if corridors.intersection(pair):
                reason = "a room always gets a door to its hallway"
            elif root_a != root_b:
                reason = "they were not connected yet"
            else:
                reason = "an extra door, making a loop"
        else:
            continue
        group[root_a] = root_b
        for cell in opening:
            regions[cell] = door_label
        report("Doors", f"{pair[0]} and {pair[1]} joined: {reason}")

    if len({find(i) for i in range(1, len(group))}) != 1:
        raise RuntimeError("generated floor plan is not connected")
