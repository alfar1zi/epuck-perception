# E-puck Perception Rover

**A measured Webots R2025a study of reactive obstacle avoidance, HSV visual servoing, and gyro-aided bearing estimation under camera dropout.**

[Webots R2025a](https://cyberbotics.com/) · [Python 3.12](https://www.python.org/) · [MIT License](LICENSE) · [Technical Report](REPORT.md) · [Experiment Cards](docs/experiments.md) · [References](docs/references.md)

![Phase 1 reactive obstacle avoidance demo](docs/media/phase1_demo.gif)

*Sequence of rendered frames from the stateful reactive controller in `phase1_corner.wbt` (start S1, 16 ms timestep, 5.76 s of simulation). A 50-step turn after proximity warning keeps the robot out of the arena corner where the stateless baseline got stuck 8/10 times.*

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
| Measured runs | 20 corner episodes, 37 detection cases, 9 controller configs, 1 moving-target run, 24 dropout runs, 12 static-control runs |

## Key results

In the frozen Phase 5 ablation, gyro-aided prediction **did not reduce** bearing tracking error during camera dropouts. Holding the last camera bearing gave 0.43 to 9.42 deg RMSE over 0.2 to 1.0 s dropouts; a 1-D Kalman filter with gyro yaw-rate prediction gave 3.15 to 12.14 deg RMSE in the same six condition cells (n = 2 identical repeats per cell, 24 runs). The static-target control (12 runs) gave 0.285 deg for both strategies, confirming that the predictor only acts when the robot is rotating.

| Experiment | Metric | Result | Conditions |
|---|---|---|---|
| Corner avoidance, stateful vs stateless | Stuck episodes | 0/10 vs 8/10 | 5 start poses x 2 repeats, 60 s, 16 ms |
| Pivot at 5 rad/s for 45 steps | Final yaw | -162.8 deg at 16 ms, -85.2 deg at 32 ms, -56.4 deg at 64 ms | Timestep sweep, 3 identical repeats |
| Proximity threshold | Warning lead time | 0.240 s (15 steps) before contact | Threshold 150, straight approach, 16 ms |
| Green-target detection | Detection rate | 1.00 over 0.15 to 0.90 m; 0.00 at 1.20 m | 7 ranges x 5 bearings, 20 frames each, 0/40 false positives |
| Bearing step response | Settling time | P Kp=4: 1.728 s; P Kp=8: 0.864 s; PID Ki=3: 3.424 s with 15.13% overshoot | Initial bearing 16.7 deg, 4.0 s |
| Moving-target tracking | Bearing RMSE | 5.55 deg, 500/500 frames detected | y = 0.15 sin(2*pi*0.25*t), 8.0 s, P Kp=4 |
| Dropout ablation | Bearing RMSE | Hold 0.43 to 9.42 deg; gyro KF 3.15 to 12.14 deg | 2 profiles x 3 dropouts x 2 modes x 2 repeats |

The full per-run tables are in [docs/data](docs/data) and [docs/experiments.md](docs/experiments.md). The protocol, metric definitions, and thresholds fixed before the runs are in [docs/research-plan.md](docs/research-plan.md).

## Approach

```mermaid
flowchart LR
    A["Camera 160x120 BGRA"] --> B["HSV green threshold and contour centroid"]
    B --> C["Pinhole bearing estimate"]
    D["Gyroscope yaw rate"] --> E["Bearing estimator: hold or 1-D KF"]
    C --> E
    E --> F["P pivot u = Kp * error, saturated at 5 rad/s"]
    F --> G["Differential drive: left = u, right = -u"]
    G --> A
    H["Supervisor observer: pose, bearing, contact points"] -.->|evaluation only| I["CSV logs and metrics"]
    A -.->|camera frames| I
```

The controller sees only the camera, gyroscope, and proximity sensors. A separate Supervisor controller records robot pose, robot-relative bearing, and wall-contact points for evaluation; it is never connected to the controller. Phase 2 measured frame layout and FOV, Phase 3 characterized detector range, and Phase 4 selected the bearing controller before the Phase 5 ablation was frozen.

![Phase 5 dropout ablation](docs/figures/phase5_dropout_ablation.png)

*Bearing RMSE during the dropout window. The gyro-aided filter is above the hold baseline in every cell (`docs/data/phase5_ablation_summary.csv`).*

## Quick start

Prerequisites: Linux, Webots R2025a, Python 3.12 with NumPy, Matplotlib, Pillow, SciPy, and OpenCV (`opencv-python-headless`).

```bash
git clone https://github.com/alfar1zi/rover-perception-project.git
cd rover-perception-project
webots --batch --mode=fast --no-rendering --stdout --stderr worlds/phase1_approach.wbt
```

The smoke run regenerates `docs/data/phase1_approach_sensor_dt16_s5.csv` and `docs/data/phase1_approach_observer_dt16_s5.csv` and exits with status 0 in about 13 s on the tested machine.

## Reproduce

```bash
python3 analysis/run_phase1_grid.py          # 20 corner episodes
python3 analysis/analyze_phase1_calibration.py
python3 analysis/plot_phase1_corner.py
python3 analysis/run_phase3_grid.py          # 37 detection cases
python3 analysis/plot_phase3_detection.py
python3 analysis/run_phase4_grid.py          # 9 controller configurations
python3 analysis/plot_phase4_control.py
python3 analysis/run_phase5_ablation.py      # 24 dropout runs
python3 analysis/plot_phase5_fusion.py
```

Outputs are under `docs/data/`, `docs/figures/`, and `docs/media/`. Rendered stills and the GIF used an isolated Xephyr display and `controllers/phase1_frame_exporter`; the commands are in [docs/phase-notes.md](docs/phase-notes.md). Every published visual maps to its run IDs and raw files in [docs/visual-manifest.json](docs/visual-manifest.json).

## Experiments

| EXP | Phase | Question | Result summary | Data |
|---|---|---|---|---|
| 01 | 1 | Pivot yaw vs timestep | -162.8 / -85.2 / -56.4 deg at 16 / 32 / 64 ms | [summary](docs/data/phase1_pivot_summary.csv) |
| 02 | 1 | Threshold calibration at 5 rad/s | Threshold 150 gives 0.240 s warning | [summary](docs/data/phase1_approach_summary.csv) |
| 03 | 1 | Corner grid, stateful vs stateless | 0/10 vs 8/10 stuck | [summary](docs/data/phase1_corner_summary.csv) |
| 04 | 1 | Turn-duration sweep | 50 steps shortest clearing turn | [card](docs/experiments.md#exp-04-turn-duration-sweep-for-the-stateful-controller) |
| 05 | 2 | Camera format, FOV, timing | 160x120 BGRA, 0.84 rad, 0.471 ms mean | [meta](docs/data/phase2_meta_dt16.json) |
| 06 | 3 | Detection range and bearing grid | 100% at 0.15-0.90 m, 0% at 1.20 m | [summary](docs/data/phase3_grid_summary.csv) |
| 07 | 4 | P/PD/PID step response | P Kp=8 fastest (0.864 s); PD slower; PID overshoots | [summary](docs/data/phase4_grid_summary.csv) |
| 08 | 4 | Moving-target tracking | 5.55 deg RMSE, 500/500 frames detected | [log](docs/data/phase4_moving_observer_p_kp4.csv) |
| 09 | 5 | Camera-dropout ablation | Hold beat gyro KF in all 6 cells | [summary](docs/data/phase5_ablation_summary.csv) |

Detailed derivations and failure notes: [docs/phase-notes.md](docs/phase-notes.md). Narrative report: [REPORT.md](REPORT.md).

## Known limitations

- **Timestep-dependent turning.** A fixed-step pivot produced different yaw angles at 16, 32, and 64 ms. Later experiments were fixed at 16 ms and comparisons across timesteps were not made.
- **PD/PID were not useful here.** Positive derivative gain slowed the response; integral action added 6 to 15% overshoot. P alone was adequate.
- **Gyro prediction failed under dropout.** The predictor models robot yaw only, not target motion, and inside the closed loop it reduced the turn command while the target kept moving.
- **Detector is range-limited.** At 1.20 m the projected sphere falls below the 20 px minimum contour area.
- **Simulation only.** One arena, one target color and lighting, one timestep, deterministic repeats. The grids are descriptive for the fixed conditions, not population estimates. ROS2 and hardware were not tested.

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
