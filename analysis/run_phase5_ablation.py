"""Phase 5 camera-dropout ablation: hold vs gyro-aided Kalman filter.

Frozen protocol (see docs/research-plan.md):
- Target motion profiles: (0.15 m, 0.25 Hz) and (0.15 m, 0.50 Hz), x = 0.5 m.
- Dropout durations: 0.2 s (13 steps), 0.5 s (31 steps), 1.0 s (63 steps).
- Dropout starts at step 250 (4.0 s) after the loop has settled.
- Modes: hold (last camera bearing held) and kf (1-D Kalman with gyro yaw-rate prediction).
- 2 repeats per cell (deterministic setup; exact equality expected).
Metrics are computed against Supervisor ground truth over the dropout window and
the full run; all runs are counted.
"""

import csv
import json
import math
import os
import subprocess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TEMPLATE = os.path.join(ROOT, "worlds", "phase5_sensor_fusion.wbt")
DATA = os.path.join(ROOT, "docs", "data")
WORLDS = os.path.join(ROOT, "worlds")

MAX_STEPS = 600
DT = 0.016
DROP_START = 250
DURATIONS = [("d02", 13), ("d05", 31), ("d10", 63)]
PROFILES = [("f025", 0.25), ("f050", 0.50)]
MODES = ["hold", "kf"]
REPEATS = 2


def make_world(tag, mode, dur_steps, freq):
    text = open(TEMPLATE).read()
    text = text.replace(
        'controllerArgs ["hold" "250" "31" "pilot" "600" "4.0"]',
        f'controllerArgs ["{mode}" "{DROP_START}" "{dur_steps}" "{tag}" "{MAX_STEPS}" "4.0"]',
    )
    text = text.replace(
        'controllerArgs ["pilot" "600" "0.15" "0.25"]',
        f'controllerArgs ["{tag}" "{MAX_STEPS}" "0.15" "{freq}"]',
    )
    return text


def run(tag, mode, dur_steps, freq, port):
    path = os.path.join(WORLDS, f"_p5_{port}.wbt")
    with open(path, "w") as f:
        f.write(make_world(tag, mode, dur_steps, freq))
    try:
        cmd = ["webots", "--batch", "--mode=fast", "--no-rendering",
               "--stdout", "--stderr", "--minimize", f"--port={port}", path]
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=90)
        return proc.returncode
    finally:
        for p in (path, os.path.join(WORLDS, "." + os.path.basename(path))):
            if os.path.exists(p):
                os.remove(p)


def summarize(tag, dur_steps):
    cpath = os.path.join(DATA, f"phase5_controller_{tag}.csv")
    opath = os.path.join(DATA, f"phase5_observer_{tag}.csv")
    if not os.path.exists(cpath) or not os.path.exists(opath):
        return None
    ctrl = list(csv.DictReader(open(cpath)))
    obs = list(csv.DictReader(open(opath)))
    n = min(len(ctrl), len(obs))
    err = [float(ctrl[i]["estimate_rad"]) - float(obs[i]["true_bearing_right_positive_rad"])
           for i in range(n)]
    drop = list(range(DROP_START, DROP_START + dur_steps))
    drop_err = [err[i] for i in drop]
    rmse_drop = math.sqrt(sum(e * e for e in drop_err) / len(drop_err))
    max_drop = max(abs(e) for e in drop_err)
    rmse_all = math.sqrt(sum(e * e for e in err) / len(err))
    # Reacquisition: first step after the dropout ends where |estimate - true| <= 2 deg
    threshold = math.radians(2.0)
    reacq = ""
    for i in range(DROP_START + dur_steps, n):
        if abs(err[i]) <= threshold:
            reacq = (i - (DROP_START + dur_steps)) * DT
            break
    pre = [err[i] for i in range(150, DROP_START)]
    return {
        "frames": n,
        "dropout_bearing_rmse_deg": round(math.degrees(rmse_drop), 4),
        "dropout_bearing_max_abs_err_deg": round(math.degrees(max_drop), 4),
        "whole_run_bearing_rmse_deg": round(math.degrees(rmse_all), 4),
        "pre_dropout_bearing_rmse_deg": round(math.degrees(math.sqrt(sum(e*e for e in pre)/len(pre))), 4),
        "reacquisition_time_s_2deg": round(reacq, 3) if reacq != "" else "",
        "final_true_bearing_deg": round(math.degrees(float(obs[n-1]["true_bearing_right_positive_rad"])), 3),
        "dropout_measurement_used": sum(int(ctrl[i]["measurement_used"]) for i in drop),
    }


def main():
    rows = []
    port = 2900
    for freq_tag, freq in PROFILES:
        for dur_tag, dur_steps in DURATIONS:
            for mode in MODES:
                for rep in range(1, REPEATS + 1):
                    tag = f"{mode}_{dur_tag}_{freq_tag}_r{rep}"
                    rc = run(tag, mode, dur_steps, freq, port)
                    port += 1
                    s = summarize(tag, dur_steps)
                    row = {
                        "run_id": tag, "mode": mode, "dropout_s": dur_steps * DT,
                        "profile_hz": freq, "repeat": rep, "exit_code": rc,
                        "status": "ok" if s else "failed",
                    }
                    if s:
                        row.update(s)
                    rows.append(row)
                    print(json.dumps(row), flush=True)
    fields = ["run_id", "mode", "dropout_s", "profile_hz", "repeat", "exit_code", "status",
              "frames", "dropout_bearing_rmse_deg", "dropout_bearing_max_abs_err_deg",
              "whole_run_bearing_rmse_deg", "pre_dropout_bearing_rmse_deg",
              "reacquisition_time_s_2deg", "final_true_bearing_deg", "dropout_measurement_used"]
    out = os.path.join(DATA, "phase5_ablation_summary.csv")
    with open(out, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for r in rows:
            writer.writerow({k: r.get(k, "") for k in fields})
    print("WROTE", out, "rows", len(rows))


if __name__ == "__main__":
    main()
