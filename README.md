# E-puck Perception Rover

**Reactive obstacle avoidance, monocular visual servoing, and gyro-aided bearing estimation under camera dropout in Webots R2025a.**

[Technical Report](REPORT.md) | [Experiments](docs/experiments.md) | [References](docs/references.md) | [MIT License](LICENSE)

https://github.com/user-attachments/assets/49a4d1e8-aabd-401b-975b-8c431526a5ab

*Full 1080p60 MP4 in [Release v1.2](https://github.com/alfar1zi/epuck-perception/releases/download/v1.2/demo.mp4) | [WebVTT captions](docs/media/captions.vtt)*

## Highlights

- **Camera dropout (negative result):** Adding a gyro-only 1-D Kalman filter worsened tracking during peak-velocity blackouts (**4.8–15.5°** vs. **0.8–9.9°** RMSE for holding the last camera bearing). Across target motion phases, gyro prediction helps near reversals (90°, 270°) and hurts at peak speed (0°, 180°).
- **Visual servoing:** HSV centroid tracking with proportional control (**P, Kp = 8**) settles a 17.7° step in **0.88 s** with 0% overshoot and tracks a moving target at **5.9°** RMSE.
- **Obstacle avoidance:** A committed 50-step pivot clears walls with **0/10** stuck runs vs. **4/10** for stateless turning.

## Architecture

```mermaid
flowchart LR
    Cam["Camera 160x120"] --> Det["HSV Centroid & Bearing"]
    Gyro["Gyroscope Yaw Rate"] --> Est["Estimator: Hold or 1-D KF"]
    Det --> Est
    Est --> Ctrl["P Pivot (±5 rad/s)"]
    Prox["Proximity Sensors"] --> Ctrl
    Ctrl --> Wheels["Differential Drive"]
    Wheels --> Cam
    Sup["Supervisor Observer"] -.->|ground truth only| Logs["CSV Logs"]
    Cam -.-> Logs
```

The robot controller reads only onboard sensors (camera, gyro, proximity). An independent Webots Supervisor logs ground-truth pose, camera-relative bearing, and wall contacts for evaluation.

**Platform:** Webots R2025a | e-puck | `16 ms` step | `2 m × 2 m` arena | `0.04 m` green sphere | `160×120` camera (`0.84 rad` FOV) | `±5.0 rad/s` wheel limit.

## Visual results

### Camera-dropout estimation

![Hold vs gyro-aided 1-D Kalman filter trace during a 0.5 s camera dropout](docs/figures/phase5_dropout_trace.png)

*Why gyro prediction degrades during a peak-velocity blackout (0.25 Hz target, 0.5 s dropout): holding the last bearing stays close to the target (**1.40°** RMSE). Because the 1-D Kalman filter integrates robot yaw without a target-velocity state, robot rotation drives the predicted bearing toward zero, weakening the turn command while the target keeps moving (**8.89°** RMSE).*

![Bearing RMSE across dropout durations and target speeds](docs/figures/phase5_dropout_ablation.png)

*RMSE across 0.21–1.01 s blackouts at 0.25 Hz and 0.50 Hz. Control tests confirm the cause: starting both modes from the identical pre-dropout reading still leaves the filter worse (**3.53–12.98°** vs. **0.84–9.90°**), ruling out filter lag, while both match on a static target (**0.30°**). Varying dropout timing across the target cycle shows the filter helps near reversals and hurts at peak speed ([full analysis](REPORT.md)).*

### Visual detection and bearing servoing

![P, PD, and PID bearing step response from a 17.7 deg offset](docs/figures/phase4_step_response.png)

*HSV thresholding detects the target at **100%** over `0.15–0.90 m` and `±20°` with **0/40** false positives ([detection grid](docs/figures/phase3_detection_grid.png)). On a 17.7° step, **P (Kp = 8)** settles fastest (**0.880 s**, 0% overshoot); derivative gain slows response and integral gain adds up to **15.14%** overshoot. On a 0.25 Hz oscillating target, **P (Kp = 4)** tracks at **5.90°** RMSE across `500/500` frames ([trace](docs/figures/phase4_moving_target.png)).*

### Reactive obstacle avoidance

![Stateful reactive obstacle avoidance in Webots](docs/media/phase1_demo.gif)

*Committing to a 50-step pivot when front proximity crosses `150` (`0.224 s` warning before contact) clears walls cleanly and eliminates corner trapping (**0/10** stuck runs vs. **4/10** stateless over 60 s episodes).*

### Data index

| Module | Experiment | Key result | Raw data |
|---|---|---|---|
| Obstacle avoidance | Corner grid (stateful vs. stateless) | **0/10** vs. **4/10** stuck (60 s) | [corner](docs/data/phase1_corner_summary.csv) |
| Obstacle avoidance | Turn-duration & threshold calibration | 50-step turn clears; `0.224 s` lead | [turns](docs/data/phase1_turn_sweep_summary.csv) |
| Visual detection | Range & bearing grid (`0.15–0.90 m`) | **100%** detection, `0/40` false positives | [grid](docs/data/phase3_grid_summary.csv) |
| Bearing control | Step response & moving target | **0.880 s** settling; **5.90°** moving RMSE | [step](docs/data/phase4_grid_summary.csv) / [moving](docs/data/phase4_moving_summary.csv) |
| Dropout estimation | Hold vs. gyro KF ablation & controls | Hold **0.84–9.90°** vs. KF **4.79–15.49°** RMSE | [ablation](docs/data/phase5_ablation_summary.csv) / [controls](docs/data/phase5_matched_summary.csv) |

Full methodology, failure analysis, and asset provenance: [REPORT.md](REPORT.md) | [docs/experiments.md](docs/experiments.md) | [docs/visual-manifest.json](docs/visual-manifest.json).

## Limitations

- **Simulation only:** Webots R2025a under fixed lighting and a single target color; hardware and ROS 2 transfer were not tested.
- **No target-velocity model:** Gyro prediction tracks robot rotation only, so dropout performance depends on target motion phase.
- **Timestep-coupled turns:** Open-loop step counts scale with simulation step (`-162.8°` at 16 ms vs. `-85.2°` at 32 ms, [data](docs/data/phase1_pivot_summary.csv)); all main benchmarks fix the step at `16 ms`.
- **Bounded arena range:** Detection is characterized from `0.15 m` to `0.90 m` inside the `2 m × 2 m` arena.

## Quick start

Prerequisites: Linux, Webots R2025a, Python 3.12, and `pip install -r requirements.txt`.

```bash
git clone https://github.com/alfar1zi/epuck-perception.git
cd epuck-perception
webots --batch --mode=fast --no-rendering --stdout --stderr worlds/phase1_approach.wbt
```

Exits `0` in ~4 s and writes fresh sensor and observer logs under `docs/data/`.

<details>
<summary>Reproduce all benchmarks and figures</summary>

```bash
# Obstacle avoidance & calibration
python3 analysis/run_phase1_calibration.py
python3 analysis/analyze_phase1_calibration.py
python3 analysis/run_phase1_grid.py
python3 analysis/run_phase1_turn_sweep.py
python3 analysis/plot_phase1_corner.py

# Visual detection
python3 analysis/run_phase3_grid.py
python3 analysis/plot_phase3_detection.py
python3 analysis/make_phase3_overlay.py

# Bearing control
python3 analysis/run_phase4_grid.py
python3 analysis/run_phase4_moving.py
python3 analysis/plot_phase4_control.py

# Camera-dropout estimation & controls
python3 analysis/run_phase5_ablation.py
python3 analysis/run_phase5_matched.py
python3 analysis/run_phase5_static_control.py
python3 analysis/run_phase5_phase_sweep.py
python3 analysis/plot_phase5_fusion.py
```

</details>

<details>
<summary>Repository layout</summary>

```text
controllers/   Webots robot/supervisor controllers and shared HSV vision module
worlds/        Simulation worlds for each benchmark
analysis/      Experiment runners, figure scripts, and media builders
docs/          Experiment cards, notes, references, CSV/JSON logs, figures, and media
REPORT.md      Full technical report (model, protocol, results, failure analysis)
```

</details>

## Citation

```bibtex
@software{alfarizi_epuck_perception_2026,
  author  = {Alfarizi},
  title   = {E-puck Perception Rover: Obstacle Avoidance, Visual Servoing, and Gyro-Aided Bearing Estimation under Camera Dropout},
  year    = {2026},
  url     = {https://github.com/alfar1zi/epuck-perception},
  license = {MIT}
}
```

## License

MIT for project code ([LICENSE](LICENSE)). Webots and the e-puck model are referenced via Cyberbotics' public `EXTERNPROTO` and remain under Cyberbotics' terms.
