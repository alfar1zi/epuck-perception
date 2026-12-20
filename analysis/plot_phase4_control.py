"""Plot Phase 4 step-response curves, summary bars, and moving-target tracking."""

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

configs = [("p_kp1", "P Kp=1"), ("p_kp2", "P Kp=2"), ("p_kp4", "P Kp=4"), ("p_kp8", "P Kp=8"),
           ("pd_kp4_kd01", "PD Kp=4 Kd=0.1"), ("pd_kp4_kd02", "PD Kp=4 Kd=0.2"),
           ("pd_kp4_kd04", "PD Kp=4 Kd=0.4"), ("pid_kp4_kd02_ki1", "PID Kp=4 Kd=0.2 Ki=1"),
           ("pid_kp4_kd02_ki3", "PID Kp=4 Kd=0.2 Ki=3")]

fig, ax = plt.subplots(figsize=(9, 4.5))
for tag, label in configs:
    obs = list(csv.DictReader(open(os.path.join(DATA, f"phase4_observer_{tag}.csv"))))
    t = [float(r["time_s"]) for r in obs]
    e = [math.degrees(float(r["true_bearing_right_positive_rad"])) for r in obs]
    ax.plot(t, e, label=label, linewidth=1.3)
ax.axhline(0, color="black", linewidth=0.8)
ax.set_xlabel("Simulation time (s)")
ax.set_ylabel("True bearing error (deg, right positive)")
ax.set_title("Step response: target initially 17.7 deg to the right")
ax.legend(fontsize=7, ncol=2)
ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase4_step_response.png"), dpi=150)
plt.close(fig)

rows = list(csv.DictReader(open(os.path.join(DATA, "phase4_grid_summary.csv"))))
names = [r["case_id"] for r in rows]
settle = [float(r["settling_time_s"]) for r in rows]
overshoot = [float(r["overshoot_pct"]) for r in rows]
sse = [float(r["steady_state_error_deg"]) for r in rows]

fig, axes = plt.subplots(1, 2, figsize=(11, 4))
x = np.arange(len(names))
axes[0].bar(x, settle, color="#4c72b0")
axes[0].set_xticks(x)
axes[0].set_xticklabels(names, rotation=35, ha="right", fontsize=7)
axes[0].set_ylabel("Settling time to 2% band (s)")
axes[0].set_title("Settling time by controller")
axes[0].grid(axis="y", alpha=0.3)
for i, v in enumerate(settle):
    axes[0].text(i, v + 0.05, "not settled" if abs(v - 4.0) < 1e-9 else f"{v:.2f}", ha="center", fontsize=6)
axes[1].bar(x, sse, color="#55a868")
axes[1].set_xticks(x)
axes[1].set_xticklabels(names, rotation=35, ha="right", fontsize=7)
axes[1].set_ylabel("Mean |bearing| error, last 0.8 s (deg)")
axes[1].set_title("Steady-state bearing error")
axes[1].grid(axis="y", alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase4_control_summary.png"), dpi=150)
plt.close(fig)

obs = list(csv.DictReader(open(os.path.join(DATA, "phase4_moving_observer_p_kp4.csv"))))
ctrl = list(csv.DictReader(open(os.path.join(DATA, "phase4_controller_moving_p_kp4.csv"))))
fig, ax = plt.subplots(figsize=(9, 4))
t = [float(r["time_s"]) for r in obs]
err = [math.degrees(float(r["true_bearing_right_positive_rad"])) for r in obs]
ty = [float(r["target_y"]) for r in obs]
ax.plot(t, err, label="true bearing error (deg)")
ax.set_xlabel("Simulation time (s)")
ax.set_ylabel("Bearing error (deg)")
ax.set_title("Moving target: y = 0.15 sin(2*pi*0.25*t), P Kp=4")
ax.grid(alpha=0.3)
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase4_moving_target.png"), dpi=150)
plt.close(fig)
print("wrote phase4 figures")
