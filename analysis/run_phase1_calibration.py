"""Run the Phase 1 pivot calibration sweep and the straight approach run.

Pivot: 4 timesteps (8, 16, 32, 64 ms) x 3 repeats at 45 steps, plus 3 repeats
of the 25-step pivot at 16 ms. Approach: one run at 16 ms, 5.0 rad/s.

Every run is a fresh Webots process with a generated world copy.
"""

import csv
import json
import os
import subprocess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WORLDS = os.path.join(ROOT, "worlds")
DATA = os.path.join(ROOT, "docs", "data")
TEMPLATE = os.path.join(WORLDS, "calibrate.wbt")


def run_pivot(dt_ms, steps, tag, port):
    for old in (os.path.join(DATA, f"phase1_pivot_gyro_{tag}.csv"),
                os.path.join(DATA, f"phase1_pivot_groundtruth_{tag}.csv")):
        if os.path.exists(old):
            os.remove(old)
    text = open(TEMPLATE).read()
    text = text.replace("basicTimeStep 32", f"basicTimeStep {dt_ms}")
    text = text.replace('controllerArgs ["5.0" "45" "dt32_s5"]',
                        f'controllerArgs ["5.0" "{steps}" "{tag}"]')
    text = text.replace('controllerArgs ["dt32_s5" "45"]',
                        f'controllerArgs ["{tag}" "{steps}"]')
    path = os.path.join(WORLDS, f"_cal_{port}.wbt")
    with open(path, "w") as f:
        f.write(text)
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


def main():
    rows = []
    port = 3300
    for dt_ms in (8, 16, 32, 64):
        for rep in range(1, 4):
            tag = f"dt{dt_ms}_s5_r{rep}"
            rc = run_pivot(dt_ms, 45, tag, port)
            port += 1
            rows.append({"kind": "pivot", "tag": tag, "timestep_ms": dt_ms,
                         "steps": 45, "repeat": rep, "exit_code": rc})
            print(json.dumps(rows[-1]), flush=True)
    for rep in range(1, 4):
        tag = f"dt16_s5_n25_r{rep}"
        rc = run_pivot(16, 25, tag, port)
        port += 1
        rows.append({"kind": "pivot", "tag": tag, "timestep_ms": 16,
                     "steps": 25, "repeat": rep, "exit_code": rc})
        print(json.dumps(rows[-1]), flush=True)

    # Straight approach run (world already has fixed args and one thread).
    for old in (os.path.join(DATA, "phase1_approach_sensor_dt16_s5.csv"),
                os.path.join(DATA, "phase1_approach_observer_dt16_s5.csv")):
        if os.path.exists(old):
            os.remove(old)
    proc = subprocess.run(
        ["webots", "--batch", "--mode=fast", "--no-rendering",
         "--stdout", "--stderr", "--minimize", f"--port={port}",
         os.path.join(WORLDS, "phase1_approach.wbt")],
        capture_output=True, text=True, timeout=90)
    rows.append({"kind": "approach", "tag": "dt16_s5", "timestep_ms": 16,
                 "steps": 1150, "repeat": 1, "exit_code": proc.returncode})
    print(json.dumps(rows[-1]), flush=True)
    out = os.path.join(DATA, "phase1_calibration_runs.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["kind", "tag", "timestep_ms", "steps", "repeat", "exit_code"])
        w.writeheader()
        w.writerows(rows)
    print("WROTE", out, "rows", len(rows))
    print("DONE", len(rows), "runs")


if __name__ == "__main__":
    main()
