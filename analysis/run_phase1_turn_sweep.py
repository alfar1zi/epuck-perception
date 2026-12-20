"""Run the EXP-04 turn-duration pilot with corrected initial pose handling."""

import csv
import json
import math
import os
import re
import subprocess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WORLDS = os.path.join(ROOT, "worlds")
DATA = os.path.join(ROOT, "docs", "data")
TEMPLATE = os.path.join(WORLDS, "phase1_corner.wbt")
MAX_STEPS = 3750
STARTS = [("S1_corner_yaw0", -0.85, -0.85, 0.0), ("S3_bottom_wall", 0.0, -0.85, -90.0)]
DURATIONS = [25, 40, 50, 60]


def make_world(tag, duration, x0, y0, yaw0_deg):
    text = open(TEMPLATE).read()
    text = re.sub(r'controllerArgs \["5\.0" "150\.0" "[^"]*" "corner_run"\]',
                  f'controllerArgs ["5.0" "150.0" "{duration}" "{tag}"]', text, count=1)
    text = re.sub(r'controllerArgs \["corner_run" "corner" "3750" "0\.0" "0\.0" "0\.0"\]',
                  f'controllerArgs ["{tag}" "corner" "{MAX_STEPS}" "{x0}" "{y0}" "{math.radians(yaw0_deg)}"]',
                  text, count=1)
    return text


def summarize(tag):
    obs_path = os.path.join(DATA, f"phase1_corner_observer_{tag}.csv")
    ctrl_path = os.path.join(DATA, f"phase1_corner_controller_{tag}.csv")
    if not os.path.exists(obs_path) or not os.path.exists(ctrl_path):
        return None
    obs = list(csv.DictReader(open(obs_path)))
    ctrl = list(csv.DictReader(open(ctrl_path)))
    if not obs or not ctrl:
        return None
    contact = [int(r["wall_contacts"]) > 0 for r in obs]
    frac = sum(contact) / len(contact)
    runs = []
    start = None
    for i, active in enumerate(contact):
        if active and start is None:
            start = i
        elif not active and start is not None:
            runs.append((start, i - 1))
            start = None
    if start is not None:
        runs.append((start, len(obs) - 1))
    longest = max((float(obs[b]["time_s"]) - float(obs[a]["time_s"]) for a, b in runs), default=0.0)
    path = sum(((float(obs[i]["x_m"]) - float(obs[i - 1]["x_m"])) ** 2 +
                (float(obs[i]["y_m"]) - float(obs[i - 1]["y_m"])) ** 2) ** 0.5
               for i in range(1, len(obs)))
    stuck = longest >= 2.0 or frac >= 0.25 or path < 0.25
    return {
        "duration_s": round(float(obs[-1]["time_s"]) - float(obs[0]["time_s"]), 3),
        "wall_contact_steps": sum(contact),
        "wall_contact_fraction": round(frac, 4),
        "longest_contact_s": round(longest, 3),
        "path_length_m": round(path, 3),
        "stuck": int(stuck),
    }


def main():
    rows = []
    port = 1700
    for start_id, x0, y0, yaw0 in STARTS:
        for duration in DURATIONS:
            tag = f"dur{duration}_{start_id}"
            path = os.path.join(WORLDS, f"_ts_{port}.wbt")
            with open(path, "w") as f:
                f.write(make_world(tag, duration, x0, y0, yaw0))
            try:
                proc = subprocess.run(
                    ["webots", "--batch", "--mode=fast", "--no-rendering",
                     "--stdout", "--stderr", "--minimize", f"--port={port}", path],
                    capture_output=True, text=True, timeout=120)
                rc = proc.returncode
            finally:
                for p in (path, os.path.join(WORLDS, "." + os.path.basename(path))):
                    if os.path.exists(p):
                        os.remove(p)
            port += 1
            s = summarize(tag)
            row = {"run_id": tag, "duration_steps": duration, "start_id": start_id,
                   "x0_m": x0, "y0_m": y0, "yaw0_deg": yaw0, "exit_code": rc,
                   "status": "ok" if (rc == 0 and s) else "failed"}
            if s:
                row.update(s)
            rows.append(row)
            print(json.dumps(row), flush=True)
    fields = ["run_id", "duration_steps", "start_id", "x0_m", "y0_m", "yaw0_deg",
              "exit_code", "status", "duration_s", "wall_contact_steps",
              "wall_contact_fraction", "longest_contact_s", "path_length_m", "stuck"]
    out = os.path.join(DATA, "phase1_turn_sweep_summary.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in fields})
    print("WROTE", out, len(rows))


if __name__ == "__main__":
    main()
