"""Draw a grid of floor plans, to check by eye that they look like buildings.

Usage: python3 scripts/show_world.py [--seeds 6] [--out runs/worlds.png]
"""

import argparse
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from xplore.world import WorldConfig, generate_world

parser = argparse.ArgumentParser()
parser.add_argument("--config", default=ROOT / "configs/stage1.yaml")
parser.add_argument("--seeds", type=int, default=6)
parser.add_argument("--out", type=Path, default=ROOT / "runs/worlds.png")
args = parser.parse_args()

config = yaml.safe_load(Path(args.config).read_text())
world_config = WorldConfig(**config["world"])
cols = min(3, args.seeds)
rows = -(-args.seeds // cols)
fig, axes = plt.subplots(rows, cols, figsize=(5 * cols, 4 * rows), squeeze=False)
for ax in axes.flat:
    ax.axis("off")
for seed, ax in zip(range(args.seeds), axes.flat):
    world = generate_world(world_config, np.random.default_rng(seed))
    ax.imshow(world.occupied, cmap="Greys", origin="lower",
              extent=(0, world_config.width, 0, world_config.height))
    ax.plot(*zip(*world.corner_starts(config["drone"]["radius"])), "o", color="tab:blue")
    ax.set_title(f"seed {seed}")
fig.tight_layout()
args.out.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(args.out, dpi=80)
print(f"saved {args.out}")
