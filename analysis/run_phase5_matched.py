"""Phase 5 matched-start control: hold vs gyro prediction from the same bearing.

The primary `kf` mode runs a Kalman filter continuously, so its estimate can lag
the camera before the dropout starts. This control makes the pre-dropout
estimate equal to the last camera measurement for both modes (mode
`kf_matched`), then propagates the gyro during the dropout. It isolates the
gyro prediction from pre-dropout filter lag.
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
MODES = ["hold", "kf_matched"]
REPEATS = 2


def make_world(tag, mode, dur_steps, freq):
    text = open(TEMPLATE).read()
    text = text.replace(
        'controllerArgs ["hold" "250" "31" "pilot" "600" "4.0"]',
        f'controllerArgs ["{mode}" "{DROP_START}" "{dur_steps}" "{tag}" "{MAX_STEPS}" "4.0"]')
    text = text.replace(
        'controllerArgs ["pilot" "600" "0.15" "0.25"]',
        f'controllerArgs ["{tag}" "{MAX_STEPS}" "0.15" "{freq}"]')
    return text


def run(tag, mode, dur_steps, freq, port):
    path = os.path.join(WORLDS, f"_p5m_{port}.wbt")
    with open(path, "w") as f:
        f.write(make_world(tag, mode, dur_steps, freq))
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
    err = [float(ctrl[i]["estimate_rad"]) - float(obs[i]["true_bearing_right_positive_rad"])
           for i in range(n)]
    drop = list(range(DROP_START, DROP_START + dur_steps))
    drop_err = [err[i] for i in drop]
    pre = [err[i] for i in range(150, DROP_START)]
    threshold = math.radians(2.0)
    reacq = ""
    for i in range(DROP_START + dur_steps, n):
        if abs(err[i]) <= threshold:
            reacq = (i - (DROP_START + dur_steps)) * DT
            break
    return {
        "frames": n,
        "dropout_bearing_rmse_deg": round(math.degrees(math.sqrt(sum(e * e for e in drop_err) / len(drop_err))), 4),
        "dropout_bearing_max_abs_err_deg": round(math.degrees(max(abs(e) for e in drop_err)), 4),
        "whole_run_bearing_rmse_deg": round(math.degrees(math.sqrt(sum(e * e for e in err) / len(err))), 4),
        "pre_dropout_bearing_rmse_deg": round(math.degrees(math.sqrt(sum(e * e for e in pre) / len(pre))), 4),
        "reacquisition_time_s_2deg": round(reacq, 3) if reacq != "" else "",
        "final_true_bearing_deg": round(math.degrees(float(obs[n - 1]["true_bearing_right_positive_rad"])), 3),
    }


def main():
    rows = []
    port = 3500
    for freq_tag, freq in PROFILES:
        for dur_tag, dur_steps in DURATIONS:
            for mode in MODES:
                for rep in range(1, REPEATS + 1):
                    tag = f"matched_{mode}_{dur_tag}_{freq_tag}_r{rep}"
                    rc = run(tag, mode, dur_steps, freq, port)
                    port += 1
                    s = summarize(tag, dur_steps)
                    row = {"run_id": tag, "mode": mode, "dropout_s": dur_steps * DT,
                           "profile_hz": freq, "repeat": rep, "exit_code": rc,
                           "status": "ok" if s else "failed"}
                    if s:
                        row.update(s)
                    rows.append(row)
                    print(json.dumps(row), flush=True)
    fields = ["run_id", "mode", "dropout_s", "profile_hz", "repeat", "exit_code", "status",
              "frames", "dropout_bearing_rmse_deg", "dropout_bearing_max_abs_err_deg",
              "whole_run_bearing_rmse_deg", "pre_dropout_bearing_rmse_deg",
              "reacquisition_time_s_2deg", "final_true_bearing_deg"]
    out = os.path.join(DATA, "phase5_matched_summary.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in fields})
    print("WROTE", out, len(rows))


if __name__ == "__main__":
    main()
