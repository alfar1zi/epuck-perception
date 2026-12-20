"""Run the Phase 4 visual-servoing step-response grid.

Target is fixed at (0.5, -0.15) m so the initial true bearing is about
0.309 rad (17.7 deg) to the right. Each controller variant turns the robot to null the
camera bearing error. Metrics are computed from the Supervisor ground truth.
"""

import csv
import json
import math
import os
import subprocess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TEMPLATE = os.path.join(ROOT, "worlds", "phase4_visual_servoing.wbt")
DATA = os.path.join(ROOT, "docs", "data")
WORLDS = os.path.join(ROOT, "worlds")

MAX_STEPS = 250  # 4.0 s at 16 ms
DT = 0.016

# (tag, mode, kp, kd, ki)
CONFIGS = [
    ("p_kp1", "p", 1.0, 0.0, 0.0),
    ("p_kp2", "p", 2.0, 0.0, 0.0),
    ("p_kp4", "p", 4.0, 0.0, 0.0),
    ("p_kp8", "p", 8.0, 0.0, 0.0),
    ("pd_kp4_kd01", "pd", 4.0, 0.1, 0.0),
    ("pd_kp4_kd02", "pd", 4.0, 0.2, 0.0),
    ("pd_kp4_kd04", "pd", 4.0, 0.4, 0.0),
    ("pid_kp4_kd02_ki1", "pid", 4.0, 0.2, 1.0),
    ("pid_kp4_kd02_ki3", "pid", 4.0, 0.2, 3.0),
]


def make_world(tag, mode, kp, kd, ki):
    text = open(TEMPLATE).read()
    text = text.replace(
        'controllerArgs ["p" "4.0" "0.0" "0.0" "pilot" "250"]',
        f'controllerArgs ["{mode}" "{kp}" "{kd}" "{ki}" "{tag}" "{MAX_STEPS}"]',
    )
    text = text.replace(
        'controllerArgs ["pilot" "250"]',
        f'controllerArgs ["{tag}" "{MAX_STEPS}"]',
    )
    return text


def run(tag, mode, kp, kd, ki, port):
    path = os.path.join(WORLDS, f"_p4_{port}.wbt")
    with open(path, "w") as f:
        f.write(make_world(tag, mode, kp, kd, ki))
    try:
        cmd = ["webots", "--batch", "--mode=fast", "--no-rendering",
               "--stdout", "--stderr", "--minimize", f"--port={port}", path]
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=90)
        return proc.returncode
    finally:
        for p in (path, os.path.join(WORLDS, "." + os.path.basename(path))):
            if os.path.exists(p):
                os.remove(p)


def summarize(tag):
    ctrl_path = os.path.join(DATA, f"phase4_controller_{tag}.csv")
    obs_path = os.path.join(DATA, f"phase4_observer_{tag}.csv")
    if not os.path.exists(ctrl_path) or not os.path.exists(obs_path):
        return None
    ctrl = list(csv.DictReader(open(ctrl_path)))
    obs = list(csv.DictReader(open(obs_path)))
    e = [float(r["true_bearing_right_positive_rad"]) for r in obs]
    e0 = e[0] if abs(e[0]) > 1e-9 else 1.0
    # Rise time: first time |e| <= 0.1 |e0|
    rise_step = next((i for i, v in enumerate(e) if abs(v) <= 0.1 * abs(e0)), None)
    # Settling time: last step where |e| > 0.02 |e0|, then +1
    outside = [i for i, v in enumerate(e) if abs(v) > 0.02 * abs(e0)]
    settle_step = (outside[-1] + 1) if outside else 0
    overshoot = max(0.0, -min(e) / abs(e0)) * 100.0 if e0 > 0 else max(0.0, max(e) / abs(e0)) * 100.0
    tail = e[-50:]
    sse = sum(abs(v) for v in tail) / len(tail)
    u = [float(r["u_rad_s"]) for r in ctrl]
    sat = sum(1 for v in u if abs(v) >= 4.99) / len(u)
    det = [int(r["detected"]) for r in ctrl]
    return {
        "initial_true_bearing_rad": round(e[0], 4),
        "rise_time_s": round(rise_step * DT, 3) if rise_step is not None else "",
        "settling_time_s": round(settle_step * DT, 3),
        "overshoot_pct": round(overshoot, 2),
        "steady_state_error_deg": round(math.degrees(sse), 4),
        "saturation_fraction": round(sat, 3),
        "detection_rate": round(sum(det) / len(det), 3),
        "final_true_bearing_deg": round(math.degrees(e[-1]), 3),
    }


def main():
    rows = []
    port = 2700
    for tag, mode, kp, kd, ki in CONFIGS:
        rc = run(tag, mode, kp, kd, ki, port)
        port += 1
        s = summarize(tag)
        row = {"case_id": tag, "mode": mode, "kp": kp, "kd": kd, "ki": ki,
               "exit_code": rc, "status": "ok" if s else "failed"}
        if s:
            row.update(s)
        rows.append(row)
        print(json.dumps(row), flush=True)
    fields = ["case_id", "mode", "kp", "kd", "ki", "exit_code", "status",
              "initial_true_bearing_rad", "rise_time_s", "settling_time_s",
              "overshoot_pct", "steady_state_error_deg", "saturation_fraction",
              "detection_rate", "final_true_bearing_deg"]
    out = os.path.join(DATA, "phase4_grid_summary.csv")
    with open(out, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for r in rows:
            writer.writerow({k: r.get(k, "") for k in fields})
    print("WROTE", out, "rows", len(rows))


if __name__ == "__main__":
    main()
