"""Plot Phase 5 dropout ablation and a representative bearing trace."""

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

rows = list(csv.DictReader(open(os.path.join(DATA, "phase5_ablation_summary.csv"))))
rows = [r for r in rows if r["repeat"] == "1"]

fig, axes = plt.subplots(1, 2, figsize=(11, 4))
for ax, freq in zip(axes, ["0.25", "0.5"]):
    sub = [r for r in rows if r["profile_hz"] == freq]
    durs = sorted({round(float(r["dropout_s"]), 3) for r in sub})
    for mode, color, marker in [("hold", "#4c72b0", "o"), ("kf", "#c44e52", "s")]:
        vals = [float(next(r["dropout_bearing_rmse_deg"] for r in sub
                           if r["mode"] == mode and round(float(r["dropout_s"]), 3) == d)) for d in durs]
        ax.plot(durs, vals, marker=marker, color=color, label=mode)
    ax.set_xlabel("Camera dropout duration (s)")
    ax.set_ylabel("Bearing RMSE during dropout (deg)")
    ax.set_title(f"Target motion {freq} Hz, amplitude 0.15 m")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase5_dropout_ablation.png"), dpi=150)
plt.close(fig)

# Representative trace for 0.25 Hz, 0.5 s dropout
fig, ax = plt.subplots(figsize=(9, 4))
for tag, label, color in [("hold_d05_f025_r1", "hold", "#4c72b0"), ("kf_d05_f025_r1", "gyro KF", "#c44e52")]:
    ctrl = list(csv.DictReader(open(os.path.join(DATA, f"phase5_controller_{tag}.csv"))))
    obs = list(csv.DictReader(open(os.path.join(DATA, f"phase5_observer_{tag}.csv"))))
    t = [float(r["time_s"]) for r in obs]
    true = [math.degrees(float(r["true_bearing_right_positive_rad"])) for r in obs]
    est = [math.degrees(float(r["estimate_rad"])) for r in ctrl]
    ax.plot(t, est, label=f"{label} estimate", color=color, linewidth=1.2)
    if label == "hold":
        ax.plot(t, true, label="true bearing", color="black", linewidth=0.8, alpha=0.8)
ax.axvspan(250 * 0.016, 281 * 0.016, color="gray", alpha=0.25, label="dropout 0.5 s")
ax.set_xlim(2.0, 6.0)
ax.set_xlabel("Simulation time (s)")
ax.set_ylabel("Bearing (deg, right positive)")
ax.set_title("Dropout at 4.0 s: hold vs gyro-aided KF (0.25 Hz target)")
ax.legend(fontsize=7)
ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase5_dropout_trace.png"), dpi=150)
plt.close(fig)

static = list(csv.DictReader(open(os.path.join(DATA, "phase5_ablation_static_summary.csv"))))
fig, ax = plt.subplots(figsize=(7, 3.5))
durs = sorted({round(float(r["dropout_s"]), 3) for r in static if r["repeat"] == "1"})
for mode, color in [("hold", "#4c72b0"), ("kf", "#c44e52")]:
    vals = [float(next(r["dropout_bearing_rmse_deg"] for r in static
                       if r["mode"] == mode and round(float(r["dropout_s"]), 3) == d and r["repeat"] == "1")) for d in durs]
    ax.plot(durs, vals, marker="o", color=color, label=mode)
ax.set_ylim(0, 1.0)
ax.set_xlabel("Camera dropout duration (s)")
ax.set_ylabel("Bearing RMSE during dropout (deg)")
ax.set_title("Static target: both strategies equal (~0.303 deg residual)")
ax.legend(fontsize=8)
ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase5_static_control.png"), dpi=150)
plt.close(fig)
print("wrote phase5 figures")

# Phase sweep: 0.5 s dropout at four target phases
ps = list(csv.DictReader(open(os.path.join(DATA, "phase5_phase_sweep_summary.csv"))))
fig, axes = plt.subplots(1, 2, figsize=(11, 4))
for ax, freq in zip(axes, ["0.25", "0.5"]):
    phases = ["ph000", "ph090", "ph180", "ph270"]
    labels = ["0", "pi/2", "pi", "3pi/2"]
    x = np.arange(len(phases))
    w = 0.38
    for idx, (mode, color) in enumerate([("hold", "#4c72b0"), ("kf", "#c44e52")]):
        vals = [float(next(r["dropout_bearing_rmse_deg"] for r in ps
                           if r["profile_hz"] == freq and r["phase_tag"] == ph and r["mode"] == mode))
                for ph in phases]
        ax.bar(x + (idx - 0.5) * w, vals, w, color=color, label=mode)
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_xlabel("Target phase at dropout (rad)")
    ax.set_ylabel("Bearing RMSE during dropout (deg)")
    ax.set_title(f"0.5 s dropout phase sweep, {freq} Hz")
    ax.legend(fontsize=8)
    ax.grid(axis="y", alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase5_phase_sweep.png"), dpi=150)
plt.close(fig)
print("wrote phase5_phase_sweep.png")
