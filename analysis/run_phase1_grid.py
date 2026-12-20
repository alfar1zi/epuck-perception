"""Run the Phase 1 corner evaluation grid in Webots.

Generates one isolated world per scenario, runs Webots headless in fast batch
mode, then summarizes per-episode outcomes from the observer and controller
CSVs. Scenario definitions and success rules are fixed in this file.
"""

import csv
import json
import math
import os
import re
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WORLD_TEMPLATE = os.path.join(ROOT, "worlds", "phase1_corner.wbt")
DATA_DIR = os.path.join(ROOT, "docs", "data")

MAX_STEPS = 3750  # 60.0 s at 16 ms
DT_MS = 16

# (id, x, y, yaw_deg)
STARTS = [
    ("S1_corner_yaw0", -0.85, -0.85, 0.0),
    ("S2_corner_yaw45", -0.85, -0.85, 45.0),
    ("S3_bottom_wall", 0.0, -0.85, -90.0),
    ("S4_left_wall", -0.85, 0.0, 180.0),
    ("S5_diagonal", 0.85, 0.85, 225.0),
]
REPEATS = 2

CONTROLLERS = {
    "stateful": ('phase1_corner_eval', '["5.0" "150.0" "50" "{tag}"]'),
    "stateless": ('phase1_corner_stateless', '["5.0" "150.0" "{tag}"]'),
}

SUCCESS_RULES = {
    "stuck_wall_contact_s": 2.0,
    "contact_fraction_max": 0.25,
    "min_path_m": 0.25,
}


def make_world(controller, args, tag, x0, y0, yaw0):
    text = open(WORLD_TEMPLATE).read()
    text = text.replace('controller "phase1_corner_eval"', f'controller "{controller}"')
    text = re.sub(r'controllerArgs \["5\.0" "150\.0" "[^"]*" "corner_run"\]',
                  f"controllerArgs {args}", text, count=1)
    text = text.replace(
        'controllerArgs ["corner_run" "corner" "3750" "0.0" "0.0" "0.0"]',
        f'controllerArgs ["{tag}" "corner" "{MAX_STEPS}" "{x0}" "{y0}" "{math.radians(yaw0)}"]',
    )
    return text


def run_world(world_text, port):
    world_dir = os.path.join(ROOT, "worlds")
    tmp_name = f"_grid_{port}.wbt"
    tmp_path = os.path.join(world_dir, tmp_name)
    with open(tmp_path, "w") as f:
        f.write(world_text)
    try:
        cmd = [
            "webots", "--batch", "--mode=fast", "--no-rendering",
            "--stdout", "--stderr", "--minimize", f"--port={port}", tmp_path,
        ]
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
        return proc.returncode, proc.stdout + proc.stderr
    finally:
        if os.path.exists(tmp_path):
            os.remove(tmp_path)


def episodes(rows, key="wall_contacts"):
    runs = []
    start = None
    for i, r in enumerate(rows):
        active = int(r[key]) > 0
        if active and start is None:
            start = i
        elif not active and start is not None:
            runs.append((start, i - 1))
            start = None
    if start is not None:
        runs.append((start, len(rows) - 1))
    return runs


def summarize(obs_path, ctrl_path):
    obs = list(csv.DictReader(open(obs_path)))
    ctrl = list(csv.DictReader(open(ctrl_path)))
    if not obs or not ctrl:
        return None
    contact = [int(r["wall_contacts"]) > 0 for r in obs]
    contact_frac = sum(contact) / len(contact)
    eps = episodes(obs, "wall_contacts")
    longest_s = 0.0
    for a, b in eps:
        longest_s = max(longest_s, float(obs[b]["time_s"]) - float(obs[a]["time_s"]))
    path = 0.0
    for i in range(1, len(obs)):
        dx = float(obs[i]["x_m"]) - float(obs[i - 1]["x_m"])
        dy = float(obs[i]["y_m"]) - float(obs[i - 1]["y_m"])
        path += (dx * dx + dy * dy) ** 0.5
    turns = sum(
        1 for i in range(1, len(ctrl))
        if int(ctrl[i]["turning"]) == 1 and int(ctrl[i - 1]["turning"]) == 0
    )
    stuck = (
        longest_s >= SUCCESS_RULES["stuck_wall_contact_s"]
        or contact_frac >= SUCCESS_RULES["contact_fraction_max"]
        or path < SUCCESS_RULES["min_path_m"]
    )
    return {
        "n_steps": len(obs),
        "duration_s": round(float(obs[-1]["time_s"]) - float(obs[0]["time_s"]), 3),
        "wall_contact_steps": sum(contact),
        "wall_contact_fraction": round(contact_frac, 4),
        "longest_contact_s": round(longest_s, 3),
        "path_length_m": round(path, 3),
        "turn_events": turns,
        "end_x_m": round(float(obs[-1]["x_m"]), 3),
        "end_y_m": round(float(obs[-1]["y_m"]), 3),
        "stuck": int(stuck),
    }


def main():
    results = []
    port = 1800
    for controller_name, (controller, args_template) in CONTROLLERS.items():
        for start_id, x0, y0, yaw0 in STARTS:
            for rep in range(1, REPEATS + 1):
                tag = f"{controller_name}_{start_id}_r{rep}"
                args = args_template.format(tag=tag)
                for old in (os.path.join(DATA_DIR, f"phase1_corner_observer_{tag}.csv"),
                            os.path.join(DATA_DIR, f"phase1_corner_controller_{tag}.csv")):
                    if os.path.exists(old):
                        os.remove(old)
                world = make_world(controller, args, tag, x0, y0, yaw0)
                rc, log = run_world(world, port)
                port += 1
                obs_path = os.path.join(DATA_DIR, f"phase1_corner_observer_{tag}.csv")
                ctrl_path = os.path.join(DATA_DIR, f"phase1_corner_controller_{tag}.csv")
                status = "ok" if rc == 0 and os.path.exists(obs_path) and os.path.exists(ctrl_path) else "failed"
                row = {
                    "run_id": tag, "controller": controller_name, "start_id": start_id,
                    "x0_m": x0, "y0_m": y0, "yaw0_deg": yaw0, "repeat": rep,
                    "exit_code": rc, "status": status,
                }
                if status == "ok":
                    row.update(summarize(obs_path, ctrl_path))
                else:
                    row["stuck"] = None
                results.append(row)
                print(json.dumps(row))

    out_path = os.path.join(DATA_DIR, "phase1_corner_summary.csv")
    fields = [
        "run_id", "controller", "start_id", "x0_m", "y0_m", "yaw0_deg", "repeat",
        "exit_code", "status", "n_steps", "duration_s", "wall_contact_steps",
        "wall_contact_fraction", "longest_contact_s", "path_length_m",
        "turn_events", "end_x_m", "end_y_m", "stuck",
    ]
    with open(out_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for row in results:
            writer.writerow({k: row.get(k, "") for k in fields})
    print(f"WROTE {out_path} rows={len(results)}")


if __name__ == "__main__":
    main()
