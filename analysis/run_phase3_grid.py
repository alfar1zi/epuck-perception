"""Run the Phase 3 color-detection grid.

Grid: 6 ranges (0.15-0.90 m) x 5 bearings (30 target-present cases) plus 2
target-absent negative cases. Each case is a separate Webots world and run. One result row
per case is written to docs/data/phase3_grid_summary.csv.
"""

import csv
import json
import math
import os
import subprocess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TEMPLATE = os.path.join(ROOT, "worlds", "phase3_detection.wbt")
DATA = os.path.join(ROOT, "docs", "data")
WORLDS = os.path.join(ROOT, "worlds")

DISTANCES = [0.15, 0.25, 0.35, 0.5, 0.7, 0.9]
BEARINGS_DEG = [-20.0, -10.0, 0.0, 10.0, 20.0]

# Target-absent negative cases: target behind the robot, and far to the left out of FOV.
NEGATIVE_CASES = [
    ("neg_behind", -0.6, 0.0),
    ("neg_side", 0.0, 0.8),
]


def make_world(tag, tx, ty):
    text = open(TEMPLATE).read()
    text = text.replace("translation 0.5 0 0.04", f"translation {tx:.4f} {ty:.4f} 0.04")
    text = text.replace('controllerArgs ["pilot"]', f'controllerArgs ["{tag}"]')
    text = text.replace('controllerArgs ["pilot" "25"]', f'controllerArgs ["{tag}" "25"]')
    return text


def run(tag, tx, ty, port):
    path = os.path.join(WORLDS, f"_p3_{port}.wbt")
    with open(path, "w") as f:
        f.write(make_world(tag, tx, ty))
    try:
        cmd = ["webots", "--batch", "--mode=fast", "--no-rendering",
               "--stdout", "--stderr", "--minimize", f"--port={port}", path]
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=90)
        return proc.returncode
    finally:
        for p in (path, path.replace(".wbt", ".wbproj")):
            p2 = os.path.join(WORLDS, "." + os.path.basename(p))
            if os.path.exists(p):
                os.remove(p)
            if os.path.exists(p2):
                os.remove(p2)


def summarize(tag, tx, ty, expected):
    det_path = os.path.join(DATA, f"phase3_detection_{tag}.csv")
    obs_path = os.path.join(DATA, f"phase3_observer_{tag}.csv")
    if not os.path.exists(det_path) or not os.path.exists(obs_path):
        return None
    det = list(csv.DictReader(open(det_path)))
    obs = list(csv.DictReader(open(obs_path)))
    n = len(det)
    if n == 0:
        return None
    detected = [r for r in det if int(r["detected"]) == 1]
    rate = len(detected) / n
    proc = [float(r["proc_ms"]) for r in det]
    # Ground truth bearing from the first detection row's matching observer row.
    bearing_errors = []
    clipped = 0
    for r in detected:
        step = int(r["step"])
        o = obs[step]
        if int(r["bbox_x"]) <= 0 or int(r["bbox_x"]) + int(r["bbox_w"]) >= 160 or int(r["bbox_y"]) <= 0 or int(r["bbox_y"]) + int(r["bbox_h"]) >= 120:
            clipped += 1
        else:
            bearing_errors.append(abs(float(r["bearing_rad"]) - float(o["true_bearing_right_positive_rad"])))
    return {
        "expected_detection": expected,
        "frames": n,
        "detections": len(detected),
        "detection_rate": round(rate, 4),
        "mean_area_px": round(sum(float(r["area"]) for r in detected) / len(detected), 1) if detected else 0.0,
        "mean_abs_bearing_error_deg": round(math.degrees(sum(bearing_errors) / len(bearing_errors)), 3) if bearing_errors else "",
        "clipped_frames": clipped,
        "mean_proc_ms": round(sum(proc) / len(proc), 3),
        "max_proc_ms": round(max(proc), 3),
    }


def main():
    rows = []
    port = 2500
    for dist in DISTANCES:
        for bdeg in BEARINGS_DEG:
            b = math.radians(bdeg)
            tx = dist * math.cos(b)
            ty = -dist * math.sin(b)  # positive bearing = right = -y
            tag = f"r{dist:.2f}_b{bdeg:+.0f}".replace("+", "p").replace("-", "m").replace(".", "d")
            rc = run(tag, tx, ty, port)
            port += 1
            s = summarize(tag, tx, ty, True)
            row = {"case_id": tag, "range_m": dist, "bearing_deg": bdeg,
                   "target_x_m": round(tx, 4), "target_y_m": round(ty, 4),
                   "exit_code": rc, "status": "ok" if s else "failed"}
            if s:
                row.update(s)
            rows.append(row)
            print(json.dumps(row), flush=True)
    for tag, tx, ty in NEGATIVE_CASES:
        rc = run(tag, tx, ty, port)
        port += 1
        s = summarize(tag, tx, ty, False)
        row = {"case_id": tag, "range_m": "", "bearing_deg": "", "target_x_m": tx,
               "target_y_m": ty, "exit_code": rc, "status": "ok" if s else "failed"}
        if s:
            row.update(s)
        rows.append(row)
        print(json.dumps(row), flush=True)

    fields = ["case_id", "range_m", "bearing_deg", "target_x_m", "target_y_m",
              "exit_code", "status", "expected_detection", "frames", "detections",
              "detection_rate", "mean_area_px", "mean_abs_bearing_error_deg",
              "clipped_frames", "mean_proc_ms", "max_proc_ms"]
    out = os.path.join(DATA, "phase3_grid_summary.csv")
    with open(out, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for r in rows:
            writer.writerow({k: r.get(k, "") for k in fields})
    print("WROTE", out, "rows", len(rows))


if __name__ == "__main__":
    main()
