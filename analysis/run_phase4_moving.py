"""Run the Phase 4 moving-target world and summarize the tracked error."""

import csv
import json
import math
import os
import subprocess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WORLD = os.path.join(ROOT, "worlds", "phase4_moving.wbt")
DATA = os.path.join(ROOT, "docs", "data")


def main():
    ctrl_path = os.path.join(DATA, "phase4_controller_moving_p_kp4.csv")
    obs_path = os.path.join(DATA, "phase4_moving_observer_p_kp4.csv")
    for old in (ctrl_path, obs_path):
        if os.path.exists(old):
            os.remove(old)
    proc = subprocess.run(
        ["webots", "--batch", "--mode=fast", "--no-rendering",
         "--stdout", "--stderr", "--minimize", "--port=2790", WORLD],
        capture_output=True, text=True, timeout=90)
    print("exit", proc.returncode)
    if proc.returncode != 0 or not os.path.exists(ctrl_path) or not os.path.exists(obs_path):
        summary = {"exit_code": proc.returncode, "status": "failed"}
        print(json.dumps(summary))
        with open(os.path.join(DATA, "phase4_moving_summary.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(summary.keys()))
            w.writeheader()
            w.writerow(summary)
        return
    ctrl = list(csv.DictReader(open(ctrl_path)))
    obs = list(csv.DictReader(open(obs_path)))
    n = min(len(ctrl), len(obs))
    true = [math.degrees(float(obs[i]["true_bearing_right_positive_rad"])) for i in range(n)]
    meas = [math.degrees(float(ctrl[i]["error_rad"])) for i in range(n)]
    meas_err = [meas[i] - true[i] for i in range(n)]
    tracking_rmse = math.sqrt(sum(e * e for e in true) / n)
    meas_rmse = math.sqrt(sum(e * e for e in meas_err) / n)
    detection = sum(int(r["detected"]) for r in ctrl) / len(ctrl)
    summary = {
        "exit_code": proc.returncode,
        "status": "ok",
        "frames": n,
        "detection_rate": round(detection, 4),
        "tracking_bearing_rmse_deg": round(tracking_rmse, 4),
        "tracking_bearing_mean_abs_deg": round(sum(abs(e) for e in true) / n, 4),
        "tracking_bearing_max_abs_deg": round(max(abs(e) for e in true), 4),
        "bearing_measurement_rmse_deg": round(meas_rmse, 4),
        "bearing_measurement_mean_abs_deg": round(sum(abs(e) for e in meas_err) / n, 4),
        "bearing_measurement_max_abs_deg": round(max(abs(e) for e in meas_err), 4),
    }
    print(json.dumps(summary))
    with open(os.path.join(DATA, "phase4_moving_summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary.keys()))
        w.writeheader()
        w.writerow(summary)


if __name__ == "__main__":
    main()
