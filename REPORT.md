# Technical Report: E-puck Perception Rover

## Abstract

This report studies an e-puck robot in Webots R2025a across four measured capabilities: reactive obstacle avoidance, HSV color detection, camera-bearing visual servoing, and gyro-aided bearing estimation during camera dropouts. We measured 20 corner-grid episodes, 37 detection-grid cases, 9 controller configurations, one moving-target tracking run, and 24 dropout ablation runs plus 12 static-target control runs. The main finding is negative: gyro-aided prediction did not reduce bearing error during moving-target camera dropouts (hold 0.43 to 9.42 deg RMSE versus filter 3.15 to 12.14 deg). The contribution is an artifact with raw data, reproducible scripts, and a bounded claim, not a new algorithm.

## Motivation and related work

A common robotics portfolio stops at "the robot follows the target." The engineering decision here is whether the added state and estimation layers are justified by measurements. We borrow differential-drive kinematics from Siegwart et al. (2011), the platform description from Mondada et al. (2009), image-based visual servoing framing from Chaumette and Hutchinson (2006, 2007), and intermittent-observation Kalman filtering from Sinopoli et al. (2004) and Mo and Sinopoli (2012). Our contribution is a benchmark, a measurement protocol, and a diagnosis: the simple hold-last-measurement baseline outperformed the gyro KF under the tested conditions.

## System/model

- Platform: Webots R2025a built-in E-puck, Python Robot API, e-puck wheel radius 0.020 m, axle length used 0.052 m, v1 motor limit 6.28 rad/s.
- Timebase: all main experiments use `basicTimeStep 16` ms, `randomSeed 1`, `optimalThreadCount 1`. One physics step is 16 ms; the controller sampling period is 16 ms.
- Camera: 160 x 120 px, FOV 0.84 rad (48.13 deg), BGRA bytes. Pinhole focal length f = (width/2)/tan(FOV/2).
- Vision: HSV green range `[45,90,60]` to `[85,255,255]`, 3x3 open/close morphology, largest contour, minimum area 20 px, centroid via moments, bearing = atan2(cx - width/2, f).
- Control: P pivot `u = Kp*e`, saturated at +/-5.0 rad/s, `left = u`, `right = -u`. Phase 4 also tests PD and PID on the same loop.
- Ground-truth isolation: a separate Supervisor controller logs true robot pose, robot-relative bearing, and wall-contact points. The robot controller receives only its camera, gyroscope, and proximity sensors. Supervisors also set initial conditions for grid episodes.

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

*Method diagram (schematic, Mermaid source): sensor path to motors and the separate evaluation path.*

## Evaluation protocol

- Split: development cases are the fixed start poses in EXP-03 and the detection grid in EXP-06. The Phase 5 moving-target dropout grid was frozen in `analysis/run_phase5_ablation.py` and `docs/research-plan.md` before scoring.
- Baseline: Phase 1 stateless reactive controller for corner evaluation; hold-last-camera-bearing for the Phase 5 ablation.
- Metrics: wall-contact fraction, longest contact episode, path length, stuck count; detection rate, bearing error, processing time; rise time, 2%-band settling time, overshoot, last-0.8 s mean |error|; bearing RMSE and max error during dropout; reacquisition time.
- Success rule (fixed before Phase 1 runs): stuck if any contact episode >= 2.0 s, contact fraction >= 0.25, or path < 0.25 m.
- Failures counted: every run's exit code is in its summary CSV. All planned grid runs completed; no run was dropped.

## Results

### Phase 1: pivot calibration and corner evaluation

![Pivot response](docs/figures/phase1_pivot_response.png)

*Measured yaw after a 45-step pivot at 5 rad/s vs timestep. Data: `docs/data/phase1_pivot_summary.csv`.*

The pivot yaw is not timestep-invariant: -162.8 deg at 16 ms, -85.2 deg at 32 ms, -56.4 deg at 64 ms, while the wheel encoder rate stays near 215 deg/s. The gyroscope z axis is the yaw axis. Repeats are bit-identical. This is why all later experiments declare 16 ms and do not compare across timesteps.

At 5.0 rad/s and 16 ms, threshold 150 crosses 15 steps (0.240 s) before the first wall contact (step 922), giving the controller time to commit to a 50-step turn (measured 90-degree duration).

![Corner results](docs/figures/phase1_corner_results.png)

Corner grid (20 episodes, 60 s each): the stateful 50-step turn had 0/10 stuck; the stateless reaction had 8/10 stuck. A prior sweep found 25 and 40 steps still caused contact on S1/S3, so 50 steps is the shortest clearing duration in the tested set.

### Phase 2: camera

The camera returns 160 x 120 x 4 BGRA frames; FOV 0.84 rad; mean capture processing 0.471 ms (max 0.852 ms) over 30 frames. The saved frame shows the green sphere centered at x = 79.3 px (image center 80). See `docs/data/phase2_meta_dt16.json`.

### Phase 3: detection

![Detection grid](docs/figures/phase3_detection_grid.png)

Detection rate is 1.00 at 0.15 to 0.90 m across -20 to +20 deg and 0.00 at 1.20 m; the two target-absent cases had 0/40 false positives. Mean absolute bearing error is 0.09 to 3.75 deg, and mean processing is 0.57 to 1.48 ms per frame. The 1.20 m failure matches the projected sphere falling below the 20 px minimum. Data: `docs/data/phase3_grid_summary.csv`.

### Phase 4: visual servoing

![Bearing step response](docs/figures/phase4_step_response.png)

Step response for a 16.7 deg initial bearing error: P Kp=4 settles in 1.728 s; P Kp=8 in 0.864 s; P Kp=1 does not settle in 4 s. PD with Kd 0.1 to 0.4 settles more slowly (1.856 to 2.272 s). PID Ki=1 does not settle in 4 s with 6.1% overshoot; Ki=3 settles in 3.424 s with 15.13% overshoot. P alone was adequate.

Moving target (y = 0.15 sin(2*pi*0.25*t), 8.0 s, P Kp=4): 500/500 frames detected, bearing RMSE 5.55 deg, max 8.60 deg. Figure: `docs/figures/phase4_moving_target.png`.

### Phase 5: fusion ablation

![Dropout ablation](docs/figures/phase5_dropout_ablation.png)

| Profile | Dropout | Hold RMSE (deg) | KF RMSE (deg) |
|---|---|---|---|
| 0.25 Hz | 0.2 s | 0.430 | 3.146 |
| 0.25 Hz | 0.5 s | 0.918 | 7.128 |
| 0.25 Hz | 1.0 s | 1.628 | 11.784 |
| 0.50 Hz | 0.2 s | 3.385 | 6.605 |
| 0.50 Hz | 0.5 s | 4.971 | 12.138 |
| 0.50 Hz | 1.0 s | 9.418 | 11.947 |

The filter is worse in all six cells; repeats are identical. Reacquisition after dropout was 0.0 s for both. The static-target control (12 runs) gave 0.285 deg RMSE for both strategies at all durations, showing the predictor adds nothing when yaw rate is zero. Data: `docs/data/phase5_ablation_summary.csv`, `docs/data/phase5_ablation_static_summary.csv`.

## Failure analysis

![Dropout trace](docs/figures/phase5_dropout_trace.png)

Run `kf_d05_f025_r1`, dropout window 4.0 to 4.5 s. During the dropout the true bearing changes by about 15 deg as the target moves, while the KF estimate moves toward zero: the filter predicts the robot's own yaw, the controller reduces its turn command because the estimate is near zero, and the true error grows. The hold baseline keeps the last measured bearing and therefore keeps turning at the pre-dropout command. Demonstrated cause: missing target-motion model plus closed-loop interaction. Hypothesis, not yet tested: adding target angular velocity to the state would reverse the result. The gyro prediction sign was verified in a tracked trace; an earlier sign flip produced a 97 deg error and was reverted.

## Limitations and artifact

Not tested: physical hardware, physical occlusion, other arenas or lighting, other timesteps in Phases 3 to 5, ROS2, and dropout starting while the robot is already slewing. The simulation is deterministic at 16 ms with one threads and seed 1; repeat equality is exact on this machine and not claimed across platforms. The artifact is the committed repository at tag `phase1-complete` through `phase5-complete` plus the release commit; every figure has a generation script and raw CSV listed in `docs/visual-manifest.json`. The commands to regenerate all CSVs and figures are in `README.md`. Simulation validation is not hardware validation.
