"""Plot Phase 1 corner-grid outcomes and representative trajectories."""

import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DATA = os.path.join(ROOT, "docs", "data")
FIG = os.path.join(ROOT, "docs", "figures")

rows = list(csv.DictReader(open(os.path.join(DATA, "phase1_corner_summary.csv"))))
starts = sorted({r["start_id"] for r in rows})

fig, axes = plt.subplots(1, 2, figsize=(11, 4))
x = np.arange(len(starts))
w = 0.38
for idx, controller in enumerate(["stateful", "stateless"]):
    vals = []
    for s in starts:
        rs = [r for r in rows if r["controller"] == controller and r["start_id"] == s]
        vals.append(100 * np.mean([float(r["wall_contact_fraction"]) for r in rs]))
    axes[0].bar(x + (idx - 0.5) * w, vals, w, label=controller)
axes[0].set_xticks(x)
axes[0].set_xticklabels([s.split("_", 1)[1] for s in starts], rotation=20, ha="right", fontsize=8)
axes[0].set_ylabel("Mean wall-contact fraction (%)")
axes[0].set_title("Wall contact across start poses (n=2 each)")
axes[0].legend(fontsize=8)
axes[0].grid(axis="y", alpha=0.3)

for controller, color in [("stateful", "#4c72b0"), ("stateless", "#c44e52")]:
    rs = [r for r in rows if r["controller"] == controller]
    stuck = sum(int(r["stuck"]) for r in rs)
    axes[1].bar(controller, stuck, color=color)
    axes[1].text(controller, stuck + 0.1, f"{stuck}/{len(rs)}", ha="center")
axes[1].set_ylim(0, 11)
axes[1].set_ylabel("Stuck episodes")
axes[1].set_title("Stuck count (threshold: 2 s contact, 25% contact, path < 0.25 m)")
axes[1].grid(axis="y", alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase1_corner_results.png"), dpi=150)
plt.close(fig)

# Representative trajectory for S1 start, stateful vs stateless (repeat 1)
fig, ax = plt.subplots(figsize=(5.2, 5.2))
for controller, color in [("stateful", "#4c72b0"), ("stateless", "#c44e52")]:
    tag = f"{controller}_S1_corner_yaw0_r1"
    obs = list(csv.DictReader(open(os.path.join(DATA, f"phase1_corner_observer_{tag}.csv"))))
    xs = [float(r["x_m"]) for r in obs[::5]]
    ys = [float(r["y_m"]) for r in obs[::5]]
    ax.plot(xs, ys, color=color, label=controller, linewidth=1.2)
ax.set_xlim(-1, 1)
ax.set_ylim(-1, 1)
ax.set_xlabel("x (m)")
ax.set_ylabel("y (m)")
ax.set_title("S1 corner start: 60 s trajectories")
ax.legend(fontsize=8)
ax.grid(alpha=0.3)
ax.set_aspect("equal")
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase1_corner_trajectories.png"), dpi=150)
plt.close(fig)
print("wrote figures")
