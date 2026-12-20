"""Analyze Phase 1 pivot and approach calibration data.

Outputs:
  docs/data/phase1_pivot_summary.csv
  docs/data/phase1_approach_summary.csv
  docs/figures/phase1_pivot_response.png
  docs/figures/phase1_threshold_calibration.png
"""

import csv
import glob
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DATA = os.path.join(ROOT, "docs", "data")
FIG = os.path.join(ROOT, "docs", "figures")
os.makedirs(FIG, exist_ok=True)

GYRO_LOOKUP_SCALE = 13.315805 / 100000.0  # raw gyro value to rad/s from E-puck.proto
WHEEL_RADIUS_M = 0.020
AXLE_M = 0.052


def pivot_summary():
    rows = []
    for gyro_path in sorted(glob.glob(os.path.join(DATA, "phase1_pivot_gyro_dt*_s5*.csv"))):
        tag = os.path.basename(gyro_path).replace("phase1_pivot_gyro_", "").replace(".csv", "")
        gt_path = gyro_path.replace("gyro_", "groundtruth_")
        gyro = list(csv.DictReader(open(gyro_path)))
        gt = list(csv.DictReader(open(gt_path)))
        dt = float(gyro[1]["time_s"]) - float(gyro[0]["time_s"])
        start = next(i for i, r in enumerate(gyro) if float(r["cmd_left"]) != 0)
        end = next(i for i, r in enumerate(gyro) if i > start and float(r["cmd_left"]) == 0)
        yaw0 = float(gt[start - 1]["yaw_rad"])
        yaw_stop = float(gt[end]["yaw_rad"])
        yaw_final = float(gt[-1]["yaw_rad"])
        # The command set on row `start` takes effect in the following step;
        # motion is recorded on rows start+1..end inclusive.
        wheel = float(gyro[end]["left_pos_rad"]) - float(gyro[start]["left_pos_rad"])
        gz = [float(r["gyro_z"]) * GYRO_LOOKUP_SCALE for r in gyro[start + 1:end + 1]]
        gyro_integral = sum(gz) * dt
        rows.append({
            "tag": tag,
            "timestep_ms": round(dt * 1000),
            "pivot_steps": end - start,
            "yaw_at_stop_deg": round(math.degrees(yaw_stop - yaw0), 3),
            "yaw_final_deg": round(math.degrees(yaw_final - yaw0), 3),
            "yaw_rate_at_stop_deg_s": round(math.degrees((yaw_stop - yaw0) / ((end - start) * dt)), 2),
            "gyro_z_integral_deg": round(math.degrees(gyro_integral), 3),
            "wheel_angle_rad": round(wheel, 4),
            "encoder_rate_deg_s": round(math.degrees((2 * wheel * WHEEL_RADIUS_M / AXLE_M) / ((end - start) * dt)), 2),
        })
    out = os.path.join(DATA, "phase1_pivot_summary.csv")
    with open(out, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    return rows


def approach_summary():
    rows = []
    for sensor_path in sorted(glob.glob(os.path.join(DATA, "phase1_approach_sensor_*.csv"))):
        tag = os.path.basename(sensor_path).replace("phase1_approach_sensor_", "").replace(".csv", "")
        obs_path = sensor_path.replace("sensor_", "observer_")
        sensor = list(csv.DictReader(open(sensor_path)))
        obs = list(csv.DictReader(open(obs_path)))
        peak = [max(float(r["ps0"]), float(r["ps7"])) for r in sensor]
        first_contact = next((i for i, r in enumerate(obs) if int(r["wall_contacts"]) > 0), None)
        row = {"tag": tag, "timestep_ms": round((float(sensor[1]["time_s"]) - float(sensor[0]["time_s"])) * 1000),
               "samples": len(sensor), "max_ps": round(max(peak), 1),
               "first_contact_step": first_contact}
        for th in (100, 120, 150, 200):
            first = next((i for i, v in enumerate(peak) if v > th), None)
            row[f"first_over_{th}_step"] = first
            if first is not None and first_contact is not None:
                row[f"lead_time_over_{th}_s"] = round((first_contact - first) * (float(sensor[1]["time_s"]) - float(sensor[0]["time_s"])), 3)
        rows.append(row)
    out = os.path.join(DATA, "phase1_approach_summary.csv")
    with open(out, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    return rows


def plot_pivot():
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for dt_ms, color in [(8, "#4c72b0"), (16, "#dd8452"), (32, "#55a868"), (64, "#c44e52")]:
        p = os.path.join(DATA, f"phase1_pivot_gyro_dt{dt_ms}_s5_r1.csv")
        gt = list(csv.DictReader(open(p.replace("gyro_", "groundtruth_"))))
        t = [float(r["time_s"]) for r in gt]
        yaw = [math.degrees(float(r["yaw_rad"]) - float(gt[0]["yaw_rad"])) for r in gt]
        axes[0].plot(t, yaw, color=color, label=f"dt={dt_ms} ms")
    axes[0].set_xlabel("Simulation time (s)")
    axes[0].set_ylabel("Yaw (deg)")
    axes[0].set_title("Pivot yaw response, 45-step command at 5 rad/s")
    axes[0].legend(fontsize=8)
    axes[0].grid(alpha=0.3)

    summary = [r for r in pivot_summary() if int(r["pivot_steps"]) == 45]
    dts = sorted({r["timestep_ms"] for r in summary})
    yaw_stop = [np.mean([r["yaw_final_deg"] for r in summary if r["timestep_ms"] == dt]) for dt in dts]
    pred = [math.degrees(2 * 5.0 * 0.020 / 0.052 * 45 * dt / 1000.0) for dt in dts]
    axes[1].plot(dts, pred, "k--", label="kinematic prediction")
    axes[1].plot(dts, yaw_stop, "o-", label="measured (ground truth)")
    axes[1].set_xlabel("Physics timestep (ms)")
    axes[1].set_ylabel("Yaw after 45 steps (deg)")
    axes[1].set_title("Turn angle vs timestep")
    axes[1].legend(fontsize=8)
    axes[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "phase1_pivot_response.png"), dpi=150)
    plt.close(fig)


def plot_threshold():
    p = os.path.join(DATA, "phase1_approach_sensor_dt16_s5.csv")
    obs = list(csv.DictReader(open(p.replace("sensor_", "observer_"))))
    rows = list(csv.DictReader(open(p)))
    t = [float(r["time_s"]) for r in rows]
    ps0 = [float(r["ps0"]) for r in rows]
    ps7 = [float(r["ps7"]) for r in rows]
    first_contact = next((i for i, r in enumerate(obs) if int(r["wall_contacts"]) > 0), None)
    fig, ax = plt.subplots(figsize=(9, 4))
    ax.plot(t, ps7, label="ps7 (front left)")
    ax.plot(t, ps0, label="ps0 (front right)", alpha=0.8)
    ax.axhline(150, color="red", linestyle="--", label="threshold = 150")
    if first_contact is not None:
        ax.axvline(float(obs[first_contact]["time_s"]), color="black", linestyle=":", label="first wall contact")
    ax.set_xlabel("Simulation time (s)")
    ax.set_ylabel("Proximity sensor value (raw)")
    ax.set_title("Approach at 5.0 rad/s, 16 ms timestep")
    ax.set_ylim(0, min(1700, max(max(ps0), max(ps7)) * 1.05))
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "phase1_threshold_calibration.png"), dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    ps = pivot_summary()
    asum = approach_summary()
    plot_pivot()
    plot_threshold()
    print("pivot rows", len(ps), "approach rows", len(asum))
