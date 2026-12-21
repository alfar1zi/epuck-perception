"""Frozen multi-phase Phase 5 dropout sweep (protocol phase5-multiphase-v1).

This file is the frozen protocol definition for the 96-run dataset. The grid,
primary endpoint, and failure rule are fixed here; the recorded summary in
docs/data/phase5_phase_sweep_summary.csv was generated with this grid.

Design
- Target phase offsets: k*pi/4 for k = 0..7 (0, 45, ..., 315 deg)
- Profiles: 0.25 Hz and 0.50 Hz, amplitude 0.15 m, target x = 0.50 m
- Camera dropout durations: 0.208 s (13 steps), 0.496 s (31 steps),
  1.008 s (63 steps)
- Modes: hold (last camera bearing) and kf (1-D gyro Kalman filter)
- One deterministic episode per cell: 8 phases x 2 profiles x 3 durations x
  2 modes = 96 runs
- Dropout starts at step 250 (4.016 s); episode length 600 steps (9.6 s);
  basicTimeStep 16 ms; randomSeed 1; optimalThreadCount 1; robot at origin.
- Independent unit: the phase episode. n = 8 phase episodes per mode/profile/
  duration cell. Hold and kf are paired at the same phase/profile/duration
  (48 paired phase cells). Repeats are bit-identical in this deterministic
  simulation, so repeats are not treated as additional independent samples.

Primary endpoint
- Bearing RMSE in degrees during the dropout window, computed against the
  Supervisor ground-truth bearing from the camera position on the same step:
  RMSE = sqrt(mean((estimate_rad - true_bearing_rad)^2)) over the dropout steps.

Failure handling
- A run with a nonzero exit or missing/incomplete CSV is an infrastructure
  failure: retry once with identical arguments, record the final attempt in
  `attempts` and its exit code. A controller failure is reported as a result.
- All 96 planned rows are written to the summary; no failed row is dropped.

Analysis
- Per cell: mean, median, min, max over the 8 phases.
- Paired: kf - hold per phase; count of cells where kf is better.
- The summary CSV is the only input to analysis/plot_phase5_fusion.py.
"""

import concurrent.futures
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
PHASES = [(f"ph{k * 45:03d}", k * math.pi / 4) for k in range(8)]
WORKERS = 4
PROTOCOL = "phase5-multiphase-v1"


def make_world(tag, mode, freq, phase, dur_steps):
    text = open(TEMPLATE).read()
    old_epuck = 'controllerArgs ["hold" "250" "31" "pilot" "600" "4.0"]'
    old_obs = 'controllerArgs ["pilot" "600" "0.15" "0.25"]'
    if old_epuck not in text or old_obs not in text:
        raise SystemExit("phase5_sensor_fusion.wbt controllerArgs changed")
    text = text.replace(
        old_epuck,
        f'controllerArgs ["{mode}" "{DROP_START}" "{dur_steps}" "{tag}" "{MAX_STEPS}" "4.0"]')
    text = text.replace(
        old_obs,
        f'controllerArgs ["{tag}" "{MAX_STEPS}" "0.15" "{freq}" "{phase:.10f}"]')
    return text


def summarize(tag, dur_steps):
    cpath = os.path.join(DATA, f"phase5_controller_{tag}.csv")
    opath = os.path.join(DATA, f"phase5_observer_{tag}.csv")
    if not os.path.exists(cpath) or not os.path.exists(opath):
        return None
    ctrl = list(csv.DictReader(open(cpath)))
    obs = list(csv.DictReader(open(opath)))
    n = min(len(ctrl), len(obs))
    if n < DROP_START + dur_steps:
        return None
    err = [float(ctrl[i]["estimate_rad"]) - float(obs[i]["true_bearing_right_positive_rad"])
           for i in range(n)]
    drop = [err[i] for i in range(DROP_START, DROP_START + dur_steps)]
    true = [math.degrees(float(obs[i]["true_bearing_right_positive_rad"])) for i in range(n)]
    return {
        "frames": n,
        "dropout_bearing_rmse_deg": round(math.degrees(math.sqrt(sum(e * e for e in drop) / len(drop))), 4),
        "dropout_bearing_max_abs_err_deg": round(math.degrees(max(abs(e) for e in drop)), 4),
        "whole_run_bearing_rmse_deg": round(math.degrees(math.sqrt(sum(e * e for e in err) / len(err))), 4),
        "true_bearing_change_dropout_deg": round(true[DROP_START + dur_steps - 1] - true[DROP_START], 4),
        "target_y_at_dropout_m": round(float(obs[DROP_START]["target_y"]), 4),
    }


def run_one(job):
    tag, mode, freq, phase, phase_tag, dur_tag, dur_steps, port = job
    cpath = os.path.join(DATA, f"phase5_controller_{tag}.csv")
    opath = os.path.join(DATA, f"phase5_observer_{tag}.csv")
    for old in (cpath, opath):
        if os.path.exists(old):
            os.remove(old)
    path = os.path.join(WORLDS, f"_p5ph_{port}.wbt")
    with open(path, "w") as f:
        f.write(make_world(tag, mode, freq, phase, dur_steps))
    attempts = 0
    rc = None
    s = None
    while attempts < 2:
        attempts += 1
        for old in (cpath, opath):
            if os.path.exists(old):
                os.remove(old)
        try:
            proc = subprocess.run(
                ["webots", "--batch", "--mode=fast", "--no-rendering",
                 "--stdout", "--stderr", "--minimize", f"--port={port}", path],
                capture_output=True, text=True, timeout=120)
            rc = proc.returncode
        except subprocess.TimeoutExpired:
            rc = 124
        s = summarize(tag, dur_steps)
        if rc == 0 and s is not None:
            break
    for p in (path, os.path.join(WORLDS, "." + os.path.basename(path))):
        if os.path.exists(p):
            os.remove(p)
    row = {
        "run_id": tag, "protocol": PROTOCOL, "mode": mode, "phase_tag": phase_tag,
        "phase_rad": round(phase, 6), "profile_hz": freq,
        "dropout_steps": dur_steps, "dropout_s": round(dur_steps * DT, 3),
        "attempts": attempts, "exit_code": rc, "status": "ok" if s else "failed",
    }
    if s:
        row.update(s)
    return row


def main():
    jobs = []
    port = 3100
    for dur_tag, dur_steps in DURATIONS:
        for freq_tag, freq in PROFILES:
            for phase_tag, phase in PHASES:
                for mode in MODES:
                    tag = f"ph_{mode}_{phase_tag}_{freq_tag}_{dur_tag}"
                    jobs.append((tag, mode, freq, phase, phase_tag, dur_tag, dur_steps, port))
                    port += 1
    rows = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=WORKERS) as ex:
        for row in ex.map(run_one, jobs):
            rows.append(row)
            print(json.dumps(row), flush=True)
    fields = ["run_id", "protocol", "mode", "phase_tag", "phase_rad", "profile_hz", "dropout_steps",
              "dropout_s", "attempts", "exit_code", "status", "frames", "dropout_bearing_rmse_deg",
              "dropout_bearing_max_abs_err_deg", "whole_run_bearing_rmse_deg",
              "true_bearing_change_dropout_deg", "target_y_at_dropout_m"]
    out = os.path.join(DATA, "phase5_phase_sweep_summary.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in fields})
    print("WROTE", out, len(rows))


if __name__ == "__main__":
    main()
