# E-puck Perception Rover

**A measured Webots R2025a study of reactive obstacle avoidance, HSV visual servoing, and gyro-aided bearing estimation under camera dropout.**

[Webots R2025a](https://cyberbotics.com/) · [Python 3.12](https://www.python.org/) · [MIT License](LICENSE) · [Technical Report](REPORT.md) · [Experiment Cards](docs/experiments.md) · [References](docs/references.md)

![Phase 1 reactive obstacle avoidance demo](docs/media/phase1_demo.gif)

*Sequence of rendered frames from the stateful reactive controller in `worlds/phase1_corner.wbt` (start S1, 16 ms timestep, 5.76 s of simulation). The robot drives forward in this short clip; the first turn occurs at 17.94 s, outside the clip. In the full 60 s grid the stateful 50-step turn had 0/10 stuck episodes; the stateless baseline had 4/10 stuck (bottom and left walls).*

## Overview

This project studies whether a simple camera-bearing loop and a gyroscope-aided estimator are sufficient for target tracking on a small differential-drive robot. It implements native Webots controllers for the e-puck, measures each module against an independent Supervisor observer, and reports the failures alongside the working cases.

The built artifact includes the controller code, 9 Webots worlds, runnable experiment grids, raw CSV logs, regenerated figures, and the full development log. It is a simulation study: validation on hardware is out of scope, and that limitation is carried through every claim.

| Item | Value |
|---|---|
| Simulator | Webots R2025a, built-in e-puck |
| Timestep / seed / threads | `basicTimeStep 16`, `randomSeed 1`, `optimalThreadCount 1` |
| Arena / target | 2 m x 2 m RectangleArena, green sphere radius 0.04 m |
| Camera | 160 x 120 px, FOV 0.84 rad |
| Control | P pivot on camera bearing, +-5.0 rad/s |
| Measured runs | 20 corner episodes, 8 turn-sweep runs, 32 detection cases, 9 controller configs, 1 moving-target run, 24 dropout runs, 24 matched-start control runs, 12 static-control runs, 96 frozen multi-phase sweep runs |

## Key results

In the primary Phase 5 ablation, gyro-aided prediction **did not reduce** bearing tracking error during camera dropouts at the tested dropout phase. Holding the last camera bearing gave 0.84 to 9.90 deg RMSE over 0.208 to 1.008 s dropouts; a 1-D Kalman filter with gyro yaw-rate propagation gave 4.79 to 15.49 deg RMSE in the same six condition cells (2 identical repeats per cell, 24 runs, effective n = 1 per cell). A matched-start control (24 runs, both modes starting from the last camera measurement) gave the filter 3.53 to 12.98 deg versus hold 0.84 to 9.90 deg, so the filter was still worse in all six cells without the pre-dropout filter lag. The static-target control (12 runs) gave 0.303 deg for hold and 0.304 deg for the filter. A frozen multi-phase sweep (96 runs: 8 phases x 2 profiles x 3 durations x 2 modes, one deterministic run per cell, n = 8 phases per mode/profile/duration cell) shows the direction of the effect depends on target phase: the filter was better in 20 of 48 paired phase cells, better in 6/6 cells at phases pi/2 and 3pi/2, and worse in 0/6 cells at phases 0 and pi. The phase-0 result is therefore phase-specific, not a general claim about gyro fusion.

| Experiment | Metric | Result | Conditions |
|---|---|---|---|
| Corner avoidance, stateful vs stateless | Stuck episodes | 0/10 vs 4/10 | 5 start poses x 2 repeats, 60 s, 16 ms |
| Pivot at 5 rad/s for 45 steps | Yaw at stop | -162.8 deg at 16 ms, -85.2 deg at 32 ms, -56.4 deg at 64 ms | Timestep sweep, 3 identical repeats |
| Proximity threshold | Warning lead time | 0.224 s (14 steps) before contact | Threshold 150, straight approach, 16 ms |
| Green-target detection | Detection rate | 1.00 over 0.15 to 0.90 m | 6 ranges x 5 bearings, 20 frames each, 0/40 false positives |
| Bearing step response | Settling time | P Kp=4: 1.728 s; P Kp=8: 0.880 s; PID Ki=3: 3.424 s with 15.14% overshoot | Initial bearing 17.7 deg, 4.0 s |
| Moving-target tracking | Bearing RMSE | 5.90 deg, 500/500 frames detected | y = 0.15 sin(2*pi*0.25*t), 8.0 s, P Kp=4 |
| Dropout ablation | Bearing RMSE | Hold 0.84 to 9.90 deg; gyro KF 4.79 to 15.49 deg | 2 profiles x 3 dropouts x 2 modes x 2 repeats, one phase |
| Matched-start dropout control | Bearing RMSE | Hold 0.84 to 9.90 deg; gyro KF 3.53 to 12.98 deg | Both modes start from the last camera measurement, 24 runs |

The full per-run tables are in [docs/data](docs/data) and [docs/experiments.md](docs/experiments.md). The protocol, metric definitions, and thresholds are in [docs/research-plan.md](docs/research-plan.md); it was revised after the audit and the original text is in commit `9c0e2be`.

## Approach

```mermaid
flowchart LR
    A["Camera 160x120 BGRA"] --> B["HSV green threshold and contour centroid"]
    B --> C["Pinhole bearing estimate"]
    D["Gyroscope yaw rate"] --> E["Bearing estimator: hold or 1-D KF"]
    C --> E
    E --> F["P pivot u = Kp * error, limited to 5 rad/s"]
    F --> G["Differential drive: left = u, right = -u"]
    G --> A
    H["Supervisor observer: pose, bearing, contact points"] -.->|evaluation only| I["CSV logs and metrics"]
    A -.->|camera frames| I
```

The controller sees only the camera, gyroscope, and proximity sensors. A separate Supervisor controller records robot pose, camera-position robot-relative bearing, and wall-contact points for evaluation; it is never connected to the controller. Phase 2 measured frame layout and FOV, Phase 3 characterized detector range inside the arena, and Phase 4 selected the bearing controller. The primary Phase 5 grid is defined in `analysis/run_phase5_ablation.py` and drops the camera at one target phase; the frozen multi-phase sweep in `analysis/run_phase5_phase_sweep.py` varies the target phase, profile, and dropout duration.

![Phase 5 dropout ablation](docs/figures/phase5_dropout_ablation.png)

*Bearing RMSE during the dropout window at the scheduled dropout phase. The gyro-aided filter is above the hold baseline in all six primary cells (`docs/data/phase5_ablation_summary.csv`); the matched-start control (`docs/data/phase5_matched_summary.csv`) reproduces this without pre-dropout filter lag, and the frozen multi-phase sweep (`docs/figures/phase5_phase_sweep.png`) shows that the sign of the effect depends on target phase.*

## Quick start

Prerequisites: Linux, Webots R2025a, Python 3.12, and the packages in `requirements.txt` (`numpy`, `matplotlib`, `Pillow`, `opencv-python-headless`).

```bash
git clone https://github.com/alfar1zi/rover-perception-project.git
cd rover-perception-project
webots --batch --mode=fast --no-rendering --stdout --stderr worlds/phase1_approach.wbt
```

The smoke run regenerates `docs/data/phase1_approach_sensor_dt16_s5.csv` and `docs/data/phase1_approach_observer_dt16_s5.csv` and exits with status 0 in about 4 s on the tested machine (4-13 s across the test runs).

Rendered media (optional, requires an X display):

```bash
Xephyr :98 -screen 1280x800x24 -ac &
DISPLAY=:98 webots --batch --mode=fast --stdout --stderr worlds/phase2_camera.wbt
# Phase 1 frames: controller phase1_frame_exporter args are
# (output_dir, comma-separated steps, prefix), then:
python3 analysis/make_phase1_media.py /path/to/frames
```

## Reproduce

```bash
python3 analysis/run_phase1_calibration.py   # 15 pivot runs + approach
python3 analysis/analyze_phase1_calibration.py
python3 analysis/run_phase1_grid.py          # 20 corner episodes
python3 analysis/run_phase1_turn_sweep.py    # 8 turn-duration runs
python3 analysis/plot_phase1_corner.py
python3 analysis/run_phase3_grid.py          # 32 detection cases
python3 analysis/plot_phase3_detection.py
python3 analysis/make_phase3_overlay.py
python3 analysis/run_phase4_grid.py          # 9 controller configurations
python3 analysis/run_phase4_moving.py        # moving-target run
python3 analysis/plot_phase4_control.py
python3 analysis/run_phase5_ablation.py      # 24 dropout runs
python3 analysis/run_phase5_matched.py       # 24 matched-start control runs
python3 analysis/run_phase5_static_control.py
python3 analysis/run_phase5_phase_sweep.py   # frozen 96-run multi-phase sweep
python3 analysis/plot_phase5_fusion.py
```

Outputs are under `docs/data/`, `docs/figures/`, and `docs/media/`. Every published visual maps to its run IDs and raw files in [docs/visual-manifest.json](docs/visual-manifest.json).

## Experiments

| EXP | Phase | Question | Result summary | Data |
|---|---|---|---|---|
| 01 | 1 | Pivot yaw vs timestep | -162.8 / -85.2 / -56.4 deg at 16 / 32 / 64 ms | [summary](docs/data/phase1_pivot_summary.csv) |
| 02 | 1 | Threshold calibration at 5 rad/s | Threshold 150 gives 0.224 s warning | [summary](docs/data/phase1_approach_summary.csv) |
| 03 | 1 | Corner grid, stateful vs stateless | 0/10 vs 4/10 stuck | [summary](docs/data/phase1_corner_summary.csv) |
| 04 | 1 | Turn-duration sweep | 50 steps shortest clearing turn | [summary](docs/data/phase1_turn_sweep_summary.csv) |
| 05 | 2 | Camera format, FOV, timing | 160x120 BGRA, 0.84 rad, 0.471 ms mean | [meta](docs/data/phase2_meta_dt16.json) |
| 06 | 3 | Detection range and bearing grid | 100% at 0.15-0.90 m | [summary](docs/data/phase3_grid_summary.csv) |
| 07 | 4 | P/PD/PID step response | P Kp=8 fastest (0.880 s); PD slower; PID overshoots | [summary](docs/data/phase4_grid_summary.csv) |
| 08 | 4 | Moving-target tracking | 5.90 deg RMSE, 500/500 frames detected | [summary](docs/data/phase4_moving_summary.csv) |
| 09 | 5 | Camera-dropout ablation | Hold beat gyro KF in all 6 primary cells; phase-dependent | [summary](docs/data/phase5_ablation_summary.csv) |
| 10 | 5 | Frozen multi-phase dropout sweep | KF better in 20/48 paired cells; 6/6 at pi/2 and 3pi/2, 0/6 at 0 and pi | [summary](docs/data/phase5_phase_sweep_summary.csv) |
| 11 | 5 | Matched-start dropout control | Both start from the last measurement; KF still worse in all 6 cells | [summary](docs/data/phase5_matched_summary.csv) |

Detailed derivations and failure notes: [docs/phase-notes.md](docs/phase-notes.md). Narrative report: [REPORT.md](REPORT.md).

## Known limitations

- **Timestep-dependent turning.** A fixed-step pivot produced different yaw angles at 16, 32, and 64 ms. Later experiments were fixed at 16 ms and comparisons across timesteps were not made.
- **PD/PID were not useful here.** Positive derivative gain slowed the response; integral action added 6 to 15% overshoot. P alone was adequate.
- **Gyro prediction failed under dropout at the scheduled phase, and the effect is phase-dependent.** The predictor models robot yaw only, not target motion, and inside the closed loop it reduced the turn command while the target kept moving. The matched-start control rules out pre-dropout filter lag as the cause. The frozen multi-phase sweep shows the filter is better at phases pi/2 and 3pi/2 and worse at phases 0 and pi, so the primary phase-0 result is phase-specific.
- **Detector is range-limited.** Inside the 2 m arena the tested range ends at 0.90 m; the earlier 1.20 m point was outside the arena and removed. Close-range cells are clipped by the image border.
- **Simulation only.** One arena, one target color and lighting, one timestep, deterministic repeats (effective n = 1 per cell). The grids are descriptive for the fixed conditions, not population estimates. ROS2 and hardware were not tested.

## Repository layout

```text
controllers/        controllers per phase plus shared rover_vision.py
worlds/             main.wbt and one world per experiment
analysis/           grid runners, figure scripts, media builder
docs/               research-plan.md, experiments.md, phase-notes.md, references.md
docs/data/          raw and summarized CSV/JSON logs
docs/figures/       regenerated plots
docs/media/         demo GIF and stills
```

## References

Primary sources are in [docs/references.md](docs/references.md): the e-puck platform (Mondada et al., 2009), differential-drive kinematics (Siegwart et al., 2011), visual servoing (Chaumette and Hutchinson, 2006, 2007), intermittent-observation filtering (Sinopoli et al., 2004; Mo and Sinopoli, 2012), and Webots R2025a reference pages.

## Citation

```bibtex
@software{alfarizi_rover_perception_2026,
  author  = {Alfarizi},
  title   = {E-puck Perception Rover: Obstacle Avoidance, Visual Servoing, and Gyro-Aided Bearing Estimation under Camera Dropout},
  year    = {2026},
  url     = {https://github.com/alfar1zi/rover-perception-project},
  license = {MIT}
}
```

## Acknowledgements

The e-puck platform and Webots simulator are from Cyberbotics. This project uses the built-in e-puck model through its original public EXTERNPROTO URL and does not redistribute Webots assets.

## License

MIT for this project's code, see [LICENSE](LICENSE). Webots and e-puck assets remain under Cyberbotics' terms.
