"""Run the exploratory Phase 5 static-target control (12 runs)."""

import csv
import json
import math
import os
import subprocess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TEMPLATE = os.path.join(ROOT, "worlds", "phase5_sensor_fusion.wbt")
DATA = os.path.join(ROOT, "docs", "data")
WORLDS = os.path.join(ROOT, "worlds")
DT = 0.016
DROP_START = 250
MAX_STEPS = 600
DURATIONS = [("d02", 13), ("d05", 31), ("d10", 63)]
MODES = ["hold", "kf"]
REPEATS = 2


def make_world(tag, mode, dur_steps):
    text = open(TEMPLATE).read()
    text = text.replace(
        'controllerArgs ["hold" "250" "31" "pilot" "600" "4.0"]',
        f'controllerArgs ["{mode}" "{DROP_START}" "{dur_steps}" "{tag}" "{MAX_STEPS}" "4.0"]')
    # amplitude 0.0 keeps the target static while retaining the observer interface
    text = text.replace('controllerArgs ["pilot" "600" "0.15" "0.25"]',
                        f'controllerArgs ["{tag}" "{MAX_STEPS}" "0.0" "0.25"]')
    return text


def run(tag, mode, dur_steps, port):
    path = os.path.join(WORLDS, f"_p5s_{port}.wbt")
    with open(path, "w") as f:
        f.write(make_world(tag, mode, dur_steps))
    try:
        proc = subprocess.run(
            ["webots", "--batch", "--mode=fast", "--no-rendering",
             "--stdout", "--stderr", "--minimize", f"--port={port}", path],
            capture_output=True, text=True, timeout=90)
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
    err = [float(ctrl[i]["estimate_rad"]) - float(obs[i]["true_bearing_right_positive_rad"]) for i in range(n)]
    drop = [err[i] for i in range(DROP_START, min(DROP_START + dur_steps, n))]
    return {
        "dropout_bearing_rmse_deg": round(math.degrees(math.sqrt(sum(e * e for e in drop) / len(drop))), 4),
        "dropout_max_deg": round(math.degrees(max(abs(e) for e in drop)), 4),
        "whole_run_rmse_deg": round(math.degrees(math.sqrt(sum(e * e for e in err) / len(err))), 4),
    }


def main():
    rows = []
    port = 3050
    for dur_tag, dur_steps in DURATIONS:
        for mode in MODES:
            for rep in range(1, REPEATS + 1):
                tag = f"{mode}_{dur_tag}_static_r{rep}"
                rc = run(tag, mode, dur_steps, port)
                port += 1
                s = summarize(tag, dur_steps)
                row = {"run_id": tag, "mode": mode, "dropout_s": dur_steps * DT,
                       "repeat": rep, "exit_code": rc, "status": "ok" if s else "failed"}
                if s:
                    row.update(s)
                rows.append(row)
                print(json.dumps(row), flush=True)
    fields = ["run_id", "mode", "dropout_s", "repeat", "exit_code", "status",
              "dropout_bearing_rmse_deg", "dropout_max_deg", "whole_run_rmse_deg"]
    out = os.path.join(DATA, "phase5_ablation_static_summary.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in fields})
    print("WROTE", out, len(rows))


if __name__ == "__main__":
    main()
