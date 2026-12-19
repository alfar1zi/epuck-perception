"""Plot Phase 3 detection-rate and bearing-error grids."""

import csv
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DATA = os.path.join(ROOT, "docs", "data")
FIG = os.path.join(ROOT, "docs", "figures")
rows = list(csv.DictReader(open(os.path.join(DATA, "phase3_grid_summary.csv"))))
positive = [r for r in rows if r["expected_detection"] == "True"]
ranges = sorted({float(r["range_m"]) for r in positive})
bearings = sorted({float(r["bearing_deg"]) for r in positive})

fig, axes = plt.subplots(1, 2, figsize=(11, 4))
grid = np.zeros((len(ranges), len(bearings)))
berr = np.full((len(ranges), len(bearings)), np.nan)
for r in positive:
    i = ranges.index(float(r["range_m"]))
    j = bearings.index(float(r["bearing_deg"]))
    grid[i, j] = float(r["detection_rate"])
    if r["mean_abs_bearing_error_deg"] != "":
        berr[i, j] = float(r["mean_abs_bearing_error_deg"])
im = axes[0].imshow(grid, vmin=0, vmax=1, cmap="viridis", aspect="auto", origin="lower")
axes[0].set_xticks(range(len(bearings)))
axes[0].set_xticklabels([f"{b:.0f}" for b in bearings])
axes[0].set_yticks(range(len(ranges)))
axes[0].set_yticklabels([f"{d:.2f}" for d in ranges])
axes[0].set_xlabel("Target bearing (deg, right positive)")
axes[0].set_ylabel("Target range (m)")
axes[0].set_title("Detection rate (20 frames per cell)")
for i in range(len(ranges)):
    for j in range(len(bearings)):
        axes[0].text(j, i, f"{grid[i,j]:.1f}", ha="center", va="center",
                     color="white" if grid[i, j] < 0.5 else "black", fontsize=8)
fig.colorbar(im, ax=axes[0], fraction=0.046)

im2 = axes[1].imshow(berr, cmap="magma", aspect="auto", origin="lower")
axes[1].set_xticks(range(len(bearings)))
axes[1].set_xticklabels([f"{b:.0f}" for b in bearings])
axes[1].set_yticks(range(len(ranges)))
axes[1].set_yticklabels([f"{d:.2f}" for d in ranges])
axes[1].set_xlabel("Target bearing (deg, right positive)")
axes[1].set_ylabel("Target range (m)")
axes[1].set_title("Mean absolute bearing error (deg)")
fig.colorbar(im2, ax=axes[1], fraction=0.046)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase3_detection_grid.png"), dpi=150)
plt.close(fig)
print("wrote phase3_detection_grid.png")
