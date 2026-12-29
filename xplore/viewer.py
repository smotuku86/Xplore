"""Live view of a simulation. It only watches and never changes anything."""

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap
from matplotlib.patches import Circle, Polygon

from xplore.mapping import FREE, OCCUPIED

UNKNOWN_COLOUR = "0.72"


class Viewer:
    """The true floor on the left, and what the drone knows on the right."""

    def __init__(self, sim, title=""):
        self.sim, self.title = sim, title
        rows, cols = sim.world.occupied.shape
        res = sim.world.resolution
        extent = 0, cols * res, 0, rows * res
        self.fig, axes = plt.subplots(1, 2, figsize=(16, 6.6))
        self.fig.subplots_adjust(left=0.03, right=0.99, bottom=0.1, top=0.88, wspace=0.07)
        self.status = self.fig.text(0.5, 0.95, "", ha="center", fontsize=12)

        axes[0].imshow(sim.world.occupied, cmap="Greys", origin="lower", extent=extent)
        axes[0].set_title("True floor (hidden from the drone)")
        axes[1].set_facecolor(UNKNOWN_COLOUR)
        axes[1].set_title("The drone's map")
        self.map_image = axes[1].imshow(np.zeros((1, 1)), origin="lower", vmin=0, vmax=2,
                                        cmap=ListedColormap([UNKNOWN_COLOUR, "white", "black"]))
        self.beam = axes[0].add_patch(Polygon([(0, 0)], color="tab:orange", alpha=0.3, lw=0))
        self.bodies, self.noses = [], []
        for ax in axes:
            ax.set_xlim(extent[:2])
            ax.set_ylim(extent[2:])
            ax.set_aspect("equal")
            self.bodies.append(ax.add_patch(Circle((0, 0), sim.config.radius, color="tab:blue")))
            self.noses.append(ax.plot([], [], color="tab:red", lw=2)[0])
        self.draw()

    def draw(self):
        sim, pose = self.sim, self.sim.pose
        grid = sim.map
        if grid.cells.size:
            res, (row, col) = grid.resolution, grid.origin
            rows, cols = grid.cells.shape
            self.map_image.set_data(np.select([grid.cells == FREE, grid.cells == OCCUPIED], [1, 2]))
            self.map_image.set_extent((col * res, (col + cols) * res,
                                       row * res, (row + rows) * res))
            # set_extent also moves the view, so put it back.
            ax = self.map_image.axes
            ax.set_xlim(self.noses[0].axes.get_xlim())
            ax.set_ylim(self.noses[0].axes.get_ylim())

        scan, start = sim.scan, sim.scan_pose
        length = np.minimum(scan.ranges, scan.max_range)
        points = np.column_stack((start.x + length * np.cos(start.heading + scan.angles),
                                  start.y + length * np.sin(start.heading + scan.angles)))
        if sim.config.lidar.fov < 360:
            points = np.vstack(([start.x, start.y], points))
        self.beam.set_xy(points)

        reach = 3 * sim.config.radius
        for body, nose in zip(self.bodies, self.noses):
            body.center = pose.x, pose.y
            nose.set_data([pose.x, pose.x + reach * np.cos(pose.heading)],
                          [pose.y, pose.y + reach * np.sin(pose.heading)])
        self.status.set_text(f"{self.title}   time {sim.time:.1f} s   collisions {sim.collisions}"
                             + ("   BLOCKED" if sim.blocked else ""))
        self.fig.canvas.draw_idle()
