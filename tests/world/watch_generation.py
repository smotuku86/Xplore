"""Watch a floor plan being built, one step at a time.

The left side shows the map and the right side shows the numbers in the array.
This is a tool to run by hand; pytest does not collect it.

Usage: python tests/world/watch_generation.py [--seed 0] [--config configs/stage1.yaml]
"""

import argparse
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import yaml
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from xplore.world import WorldConfig, generate_world

VIEW_ROWS, VIEW_COLS = 36, 48  # the most cells whose numbers stay readable
HELP = "Space / → next     ← back     N next stage     A play or pause     Q quit"


def record_steps(config, seed):
    """Build the world, keeping (stage, message, grid) for every step."""
    steps = []
    generate_world(config, np.random.default_rng(seed), lambda *step: steps.append(step))
    return steps


def make_palette(steps):
    """One colour per number: dark walls, blue hallways, pastel rooms, orange doors."""
    colours = plt.cm.Pastel1(np.arange(int(steps[-1][2].max()) + 1) % 9)[:, :3]
    colours[0] = (0.15, 0.15, 0.18)
    for stage, _, grid in steps:
        if stage == "Hallways":
            colours[grid.max()] = (0.45, 0.68, 0.90)
        elif stage == "Doors":
            colours[grid.max()] = (1.00, 0.60, 0.10)
    return colours


class Watcher:
    def __init__(self, steps, title):
        self.steps, self.title = steps, title
        self.index, self.playing = 0, False
        self.palette = make_palette(steps)
        self.shape = steps[0][2].shape
        self.view = min(VIEW_ROWS, self.shape[0]), min(VIEW_COLS, self.shape[1])

        self.fig, (self.map_ax, self.array_ax) = plt.subplots(1, 2, figsize=(18, 8))
        self.fig.subplots_adjust(left=0.03, right=0.99, bottom=0.09, top=0.86, wspace=0.07)
        self.heading = self.fig.suptitle("", fontsize=15)
        self.fig.text(0.5, 0.02, HELP, ha="center", fontsize=11)
        blank = np.zeros((*self.shape, 3))
        self.map_image = self.map_ax.imshow(blank, origin="lower")
        self.array_image = self.array_ax.imshow(np.zeros((*self.view, 3)), origin="lower")
        for ax in (self.map_ax, self.array_ax):
            ax.set_xlabel("column")
            ax.set_ylabel("row")
        self.map_ax.set_title("Map")
        self.numbers = [[self.array_ax.text(col, row, "", ha="center", va="center", fontsize=6)
                         for col in range(self.view[1])] for row in range(self.view[0])]
        self.boxes = []

        self.fig.canvas.mpl_connect("key_press_event", self.on_key)
        self.timer = self.fig.canvas.new_timer(interval=700)
        self.timer.add_callback(self.on_timer)
        self.draw()

    def draw(self):
        stage, message, grid = self.steps[self.index]
        previous = self.steps[max(self.index - 1, 0)][2]
        changed = np.argwhere(grid != previous)

        # Centre the array view on the change, without leaving the grid.
        middle = (changed.min(axis=0) + changed.max(axis=0)) // 2 if len(changed) else (0, 0)
        row0, col0 = (int(np.clip(middle[i] - self.view[i] // 2, 0, self.shape[i] - self.view[i]))
                      for i in range(2))
        rows, cols = self.view
        part = grid[row0 : row0 + rows, col0 : col0 + cols]

        self.map_image.set_data(self.palette[grid])
        self.array_image.set_data(self.palette[part])
        self.array_image.set_extent((col0 - 0.5, col0 + cols - 0.5, row0 - 0.5, row0 + rows - 0.5))
        for r in range(rows):
            for c in range(cols):
                text = self.numbers[r][c]
                text.set_position((col0 + c, row0 + r))
                text.set_text(str(part[r, c]))
                text.set_color("0.55" if part[r, c] == 0 else "black")

        for box in self.boxes:
            box.remove()
        self.boxes = []
        if len(changed):
            (r0, c0), (r1, c1) = changed.min(axis=0), changed.max(axis=0)
            for ax in (self.map_ax, self.array_ax):
                self.add_box(ax, r0, c0, r1 - r0 + 1, c1 - c0 + 1, "red", "-")
        if self.view != self.shape:
            self.add_box(self.map_ax, row0, col0, rows, cols, "deeppink", "--")

        self.array_ax.set_title(f"Array: rows {row0} to {row0 + rows - 1}, "
                                f"columns {col0} to {col0 + cols - 1}")
        self.heading.set_text(f"{self.title}, step {self.index + 1} of {len(self.steps)}\n"
                              f"{stage}: {message}")
        self.fig.canvas.draw_idle()

    def add_box(self, ax, row, col, rows, cols, colour, style):
        box = Rectangle((col - 0.5, row - 0.5), cols, rows, fill=False,
                        edgecolor=colour, linestyle=style, linewidth=2)
        self.boxes.append(ax.add_patch(box))

    def go_to(self, index):
        index = int(np.clip(index, 0, len(self.steps) - 1))
        if index != self.index:
            self.index = index
            self.draw()

    def next_stage(self):
        stage = self.steps[self.index][0]
        later = (i for i in range(self.index, len(self.steps)) if self.steps[i][0] != stage)
        self.go_to(next(later, len(self.steps) - 1))

    def set_playing(self, playing):
        self.playing = playing
        if playing:
            self.timer.start()
        else:
            self.timer.stop()

    def on_timer(self):
        self.go_to(self.index + 1)
        if self.index == len(self.steps) - 1:
            self.set_playing(False)

    def on_key(self, event):
        if event.key == "a":
            self.set_playing(not self.playing)
        elif event.key in (" ", "right", "left", "n"):
            self.set_playing(False)
            if event.key == "n":
                self.next_stage()
            else:
                self.go_to(self.index + (-1 if event.key == "left" else 1))
        elif event.key == "q":
            plt.close(self.fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, help="default: the seed in the config file")
    parser.add_argument("--config", type=Path, default=ROOT / "configs/world_demo.yaml")
    args = parser.parse_args()
    settings = yaml.safe_load(args.config.read_text())
    seed = settings["seed"] if args.seed is None else args.seed

    # Turn off matplotlib's own shortcuts, which use some of the same keys.
    for name in plt.rcParams:
        if name.startswith("keymap."):
            plt.rcParams[name] = []
    watcher = Watcher(record_steps(WorldConfig(**settings["world"]), seed), f"Seed {seed}")
    print(HELP)
    plt.show()
    return watcher


if __name__ == "__main__":
    main()
