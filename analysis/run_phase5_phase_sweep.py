"""Exploratory Phase 5 dropout-phase sweep.

The primary grid drops the camera at step 250 (4.016 s), which is a zero crossing
for both target sinusoids. This sweep repeats the 0.5 s dropout (31 steps) at
four phase offsets (0, pi/2, pi, 3pi/2) for both profiles and both modes.
Target amplitude is 0.15 m, x = 0.5 m; one run per cell.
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
DROP_STEPS = 31
PHASES = [("ph000", 0.0), ("ph090", math.pi / 2), ("ph180", math.pi), ("ph270", 3 * math.pi / 2)]
PROFILES = [("f025", 0.25), ("f050", 0.50)]
MODES = ["hold", "kf"]


def make_world(tag, mode, freq, phase):
    text = open(TEMPLATE).read()
    text = text.replace(
        'controllerArgs ["hold" "250" "31" "pilot" "600" "4.0"]',
        f'controllerArgs ["{mode}" "{DROP_START}" "{DROP_STEPS}" "{tag}" "{MAX_STEPS}" "4.0"]')
    text = text.replace(
        'controllerArgs ["pilot" "600" "0.15" "0.25"]',
        f'controllerArgs ["{tag}" "{MAX_STEPS}" "0.15" "{freq}" "{phase:.8f}"]')
    return text


def summarize(tag):
    cpath = os.path.join(DATA, f"phase5_controller_{tag}.csv")
    opath = os.path.join(DATA, f"phase5_observer_{tag}.csv")
    if not os.path.exists(cpath) or not os.path.exists(opath):
        return None
    ctrl = list(csv.DictReader(open(cpath)))
    obs = list(csv.DictReader(open(opath)))
    n = min(len(ctrl), len(obs))
    err = [float(ctrl[i]["estimate_rad"]) - float(obs[i]["true_bearing_right_positive_rad"]) for i in range(n)]
    drop = [err[i] for i in range(DROP_START, min(DROP_START + DROP_STEPS, n))]
    true = [math.degrees(float(obs[i]["true_bearing_right_positive_rad"])) for i in range(n)]
    return {
        "dropout_bearing_rmse_deg": round(math.degrees(math.sqrt(sum(e * e for e in drop) / len(drop))), 4),
        "dropout_bearing_max_abs_err_deg": round(math.degrees(max(abs(e) for e in drop)), 4),
        "whole_run_bearing_rmse_deg": round(math.degrees(math.sqrt(sum(e * e for e in err) / len(err))), 4),
        "true_bearing_change_dropout_deg": round(true[DROP_START + DROP_STEPS - 1] - true[DROP_START], 4),
    }


def main():
    rows = []
    port = 3100
    for phase_tag, phase in PHASES:
        for freq_tag, freq in PROFILES:
            for mode in MODES:
                tag = f"ph_{mode}_{phase_tag}_{freq_tag}"
                path = os.path.join(WORLDS, f"_p5ph_{port}.wbt")
                with open(path, "w") as f:
                    f.write(make_world(tag, mode, freq, phase))
                try:
                    proc = subprocess.run(
                        ["webots", "--batch", "--mode=fast", "--no-rendering",
                         "--stdout", "--stderr", "--minimize", f"--port={port}", path],
                        capture_output=True, text=True, timeout=90)
                    rc = proc.returncode
                finally:
                    for p in (path, os.path.join(WORLDS, "." + os.path.basename(path))):
                        if os.path.exists(p):
                            os.remove(p)
                port += 1
                s = summarize(tag)
                row = {"run_id": tag, "mode": mode, "phase_tag": phase_tag,
                       "phase_rad": round(phase, 6), "profile_hz": freq,
                       "dropout_s": DROP_STEPS * DT, "exit_code": rc,
                       "status": "ok" if s else "failed"}
                if s:
                    row.update(s)
                rows.append(row)
                print(json.dumps(row), flush=True)
    fields = ["run_id", "mode", "phase_tag", "phase_rad", "profile_hz", "dropout_s",
              "exit_code", "status", "dropout_bearing_rmse_deg", "dropout_bearing_max_abs_err_deg",
              "whole_run_bearing_rmse_deg", "true_bearing_change_dropout_deg"]
    out = os.path.join(DATA, "phase5_phase_sweep_summary.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in fields})
    print("WROTE", out, len(rows))


if __name__ == "__main__":
    main()
