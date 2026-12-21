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

# Representative traces for 0.25 Hz, 0.5 s dropout. Each mode has its own
# true bearing because the robot trajectories differ after the dropout.
fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
for ax, (tag, label, color) in zip(axes, [("hold_d05_f025_r1", "hold", "#4c72b0"),
                                          ("kf_d05_f025_r1", "gyro KF", "#c44e52")]):
    ctrl = list(csv.DictReader(open(os.path.join(DATA, f"phase5_controller_{tag}.csv"))))
    obs = list(csv.DictReader(open(os.path.join(DATA, f"phase5_observer_{tag}.csv"))))
    t = [float(r["time_s"]) for r in obs]
    true = [math.degrees(float(r["true_bearing_right_positive_rad"])) for r in obs]
    est = [math.degrees(float(r["estimate_rad"])) for r in ctrl]
    ax.plot(t, true, label="true bearing", color="black", linewidth=1.0)
    ax.plot(t, est, label=f"{label} estimate", color=color, linewidth=1.2)
    ax.axvspan(250 * 0.016 + 0.016, 281 * 0.016 + 0.016, color="gray", alpha=0.25, label="dropout 0.5 s")
    ax.set_xlim(2.0, 6.0)
    ax.set_xlabel("Simulation time (s)")
    ax.set_title(f"{label}: 0.25 Hz target, 0.5 s dropout")
    ax.legend(fontsize=7)
    ax.grid(alpha=0.3)
axes[0].set_ylabel("Bearing (deg, right positive)")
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

# Frozen multi-phase sweep: 8 phases x 2 profiles x 3 durations x 2 modes.
ps = list(csv.DictReader(open(os.path.join(DATA, "phase5_phase_sweep_summary.csv"))))
phase_order = [f"ph{k * 45:03d}" for k in range(8)]
fig, axes = plt.subplots(2, 3, figsize=(13, 7), sharex=True)
for row_idx, freq in enumerate(["0.25", "0.5"]):
    for col_idx, dur in enumerate(["0.208", "0.496", "1.008"]):
        ax = axes[row_idx][col_idx]
        x = np.arange(len(phase_order))
        w = 0.38
        for idx, (mode, color) in enumerate([("hold", "#4c72b0"), ("kf", "#c44e52")]):
            vals = []
            for ph in phase_order:
                match = [r for r in ps if r["profile_hz"] == freq and r["phase_tag"] == ph
                         and r["mode"] == mode and r["dropout_s"] == dur]
                vals.append(float(match[0]["dropout_bearing_rmse_deg"]) if match else float("nan"))
            ax.bar(x + (idx - 0.5) * w, vals, w, color=color, label=mode)
        ax.set_xticks(x)
        ax.set_xticklabels([f"{k*45}" for k in range(8)], fontsize=7)
        ax.set_title(f"{freq} Hz, {dur} s dropout", fontsize=9)
        ax.grid(axis="y", alpha=0.3)
        if row_idx == 1:
            ax.set_xlabel("Target phase at dropout (deg)", fontsize=8)
        if col_idx == 0:
            ax.set_ylabel("Bearing RMSE during dropout (deg)", fontsize=8)
        ax.legend(fontsize=7)
fig.suptitle("Frozen multi-phase dropout sweep (8 phases, n=8 per cell)")
fig.tight_layout()
fig.savefig(os.path.join(FIG, "phase5_phase_sweep.png"), dpi=150)
plt.close(fig)
print("wrote phase5_phase_sweep.png")
