# Technical Report: E-puck Perception Rover

## Abstract

This report studies an e-puck robot in Webots R2025a across four measured capabilities: reactive obstacle avoidance, HSV color detection, camera-bearing visual servoing, and gyro-aided bearing estimation during camera dropouts. We measured 20 corner-grid episodes, 8 turn-duration sweep runs, 32 detection-grid cases, 9 controller configurations, one moving-target tracking run, 24 dropout ablation runs, 24 matched-start control runs, 12 static-target control runs, and a 96-run frozen multi-phase dropout sweep. The main finding is negative for the scheduled condition: at the tested dropout phase, gyro-aided prediction did not reduce bearing error (hold 0.84 to 9.90 deg RMSE versus filter 4.79 to 15.49 deg). A post hoc phase sweep shows the direction of the effect depends on target phase, so the tested-phase result does not generalize. The contribution is an artifact with raw data, reproducible scripts, and a bounded claim, not a new algorithm.

## Motivation and related work

The engineering decision is whether the added state and estimation layers are justified by measurements. We use differential-drive kinematics (Siegwart et al., 2011), the e-puck platform description (Mondada et al., 2009), bearing-only visual servoing framing (Chaumette and Hutchinson, 2006, 2007), and the general idea of Kalman filtering under intermittent observations (Sinopoli et al., 2004; Mo and Sinopoli, 2012). The Phase 5 experiment is a deterministic scheduled frame discard with one dropout phase, not a stochastic observation process, so the intermittent-observation literature is background rather than a method claim. Our contribution is a benchmark, a measurement protocol, and a diagnosis: under the tested conditions a simple hold-last-measurement baseline outperformed the gyro-propagated 1-D filter.

## System/model

- Platform: Webots R2025a built-in E-puck, Python Robot API, e-puck wheel radius 0.020 m, axle length used 0.052 m, v1 motor limit 6.28 rad/s.
- Timebase: main experiments use `basicTimeStep 16` ms, `randomSeed 1`, `optimalThreadCount 1`. One physics step is 16 ms; the controller sampling period is 16 ms. The pivot calibration also sweeps 8, 32, and 64 ms.
- Camera: 160 x 120 px, FOV 0.84 rad (48.13 deg), BGRA bytes, mounted 0.03 m forward of the robot origin. Pinhole focal length f = (width/2)/tan(FOV/2).
- Vision: HSV green range `[45,90,60]` to `[85,255,255]`, 3x3 open/close morphology, largest contour, minimum area 20 px, centroid via moments, bearing = atan2(cx - width/2, f).
- Control: P pivot `u = Kp*e`, limited to +/-5.0 rad/s, `left = u`, `right = -u`. Phase 4 also tests PD and PID on the same loop; no run reached the limit.
- Ground-truth isolation: a separate Supervisor controller logs true robot pose, camera-position robot-relative bearing, and wall-contact points. The robot controller receives only its camera, gyroscope, and proximity sensors. Supervisors also set initial conditions for grid episodes.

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

*Method diagram (schematic, Mermaid source): sensor path to motors and the separate evaluation path.*

## Evaluation protocol

- Splits: development cases are the five fixed start poses in EXP-03 and the static target grid in Phase 3. The Phase 5 grid is 2 modes x 3 dropout durations x 2 target profiles x 2 repeats at one dropout start phase; it is not a held-out split with new start poses. The 24-run matched-start control and the 96-run frozen multi-phase sweep are reported separately from the primary grid. The multi-phase sweep protocol (8 phases at 45 deg spacing, 2 profiles, 3 durations, 1 deterministic run per cell, paired hold/KF at identical phase/profile/duration) is committed in `analysis/run_phase5_phase_sweep.py` (commit 8a73b53) ahead of the recorded results commit (a050a7c); it extends the earlier 16-run exploratory sweep and is not a pre-registration of the grid design. The earlier 16-run exploratory sweep is superseded and removed from the published data.
- Baseline: Phase 1 stateless reactive controller for corner evaluation; hold-last-camera-bearing for the Phase 5 ablation.
- Metrics: wall-contact fraction, longest contact episode, path length, stuck count; detection rate, bearing error, processing time; rise time, 2%-band settling time, overshoot, last-0.8 s mean |error|; bearing RMSE and max error during dropout; reacquisition time.
- Success rule: stuck if any contact episode >= 2.0 s, contact fraction >= 0.25, or path < 0.25 m.
- Failures counted: exit codes are in the summary CSVs for Phases 1 corner, 3, 4, 5 moving, 5 matched, and 5 static; the pivot and approach exit codes are in `docs/data/phase1_calibration_runs.csv`. All planned grid runs completed; no run was dropped.
- Repeats: deterministic setup, bit-identical repeats, effective n = 1 per condition cell.

## Results

### Phase 1: pivot calibration and corner evaluation

![Pivot response](docs/figures/phase1_pivot_response.png)

*Measured yaw after a 45-step pivot at 5 rad/s vs timestep. Data: `docs/data/phase1_pivot_summary.csv`.*

The pivot yaw is not timestep-invariant: -162.8 deg at 16 ms, -85.2 deg at 32 ms, -56.4 deg at 64 ms, while the wheel encoder rate stays near 218 to 221 deg/s. The gyroscope z axis is the yaw axis. Repeats are bit-identical. At 16 ms the 25-step pivot gave -86.8 deg, the ~90-degree calibration; the corner controller uses 50 steps (~175-185 deg) because that is the shortest tested clearing turn.

At 5.0 rad/s and 16 ms, threshold 150 crosses 14 steps (0.224 s) before the first wall contact (step 914).

![Corner results](docs/figures/phase1_corner_results.png)

Corner grid (20 episodes, 60 s each, corrected start headings): the stateful 50-step turn had 0/10 stuck; the stateless reaction had 4/10 stuck (bottom wall and left wall). The turn sweep (`docs/data/phase1_turn_sweep_summary.csv`) found 25 steps stuck on S3, 40 steps stuck on S1, and 50 and 60 steps clear on both.

### Phase 2: camera

The camera returns 160 x 120 x 4 BGRA frames; FOV 0.84 rad; mean capture processing 0.471 ms (max 0.852 ms) over 30 frames. The saved frame shows the green sphere with detector centroid x = 78.96 px (image center 80). See `docs/data/phase2_meta_dt16.json`.

### Phase 3: detection

![Detection grid](docs/figures/phase3_detection_grid.png)

Detection rate is 1.00 at 0.15 to 0.90 m across -20 to +20 deg; the two target-absent cases had 0/40 false positives. On unclipped frames the bearing error is 0.06 to 0.96 deg; all 0.15 m cells and the +/-20 deg cells at 0.25 to 0.70 m touch the image border and are excluded from that average. Mean processing is 0.78 to 2.04 ms per frame, max 17.1 ms. The earlier 1.20 m range was removed because the target was outside the 2 m x 2 m arena, behind the wall. Data: `docs/data/phase3_grid_summary.csv`.

### Phase 4: visual servoing

![Bearing step response](docs/figures/phase4_step_response.png)

Step response for a 17.7 deg initial bearing error: P Kp=4 settles in 1.728 s; P Kp=8 in 0.880 s; P Kp=1 does not settle in 4 s. PD with Kd 0.1 to 0.4 settles more slowly (1.856 to 2.288 s). PID Ki=1 does not settle in 4 s with 6.1% overshoot and 0.717 deg steady-state error; Ki=3 settles in 3.424 s with 15.14% overshoot and 0.250 deg steady-state error. No run saturated the +/-5.0 rad/s limit. P alone was adequate.

Moving target (y = 0.15 sin(2*pi*0.25*t), 8.0 s, P Kp=4): 500/500 frames detected, true bearing error 5.90 deg RMSE (mean 5.25, max 9.14), camera measurement residual 0.42 deg RMSE. Figure: `docs/figures/phase4_moving_target.png`.

### Phase 5: fusion ablation

![Dropout ablation](docs/figures/phase5_dropout_ablation.png)

| Profile | Dropout | Hold RMSE (deg) | KF RMSE (deg) |
|---|---|---|---|
| 0.25 Hz | 0.208 s | 0.844 | 4.790 |
| 0.25 Hz | 0.496 s | 1.395 | 8.889 |
| 0.25 Hz | 1.008 s | 1.744 | 13.753 |
| 0.50 Hz | 0.208 s | 4.097 | 9.738 |
| 0.50 Hz | 0.496 s | 5.782 | 15.491 |
| 0.50 Hz | 1.008 s | 9.904 | 15.203 |

The filter is worse in all six primary cells (1.5x to 7.9x); repeats are identical. Reacquisition to within 2 deg after dropout was 0.0 s for hold and 0.016 to 0.096 s for KF. The matched-start control (24 runs; both modes set the pre-dropout estimate to the last camera measurement, then KF propagates the gyro during dropout) gave KF 3.53 to 12.98 deg versus hold 0.84 to 9.90 deg, so the filter remained worse in all six cells without the pre-dropout filter lag. The exploratory static-target control (12 runs) gave 0.303 deg RMSE for hold and 0.304 deg for KF at all durations. Data: `docs/data/phase5_ablation_summary.csv`, `docs/data/phase5_matched_summary.csv`, `docs/data/phase5_ablation_static_summary.csv`.

The frozen multi-phase sweep (96 runs: 8 target phases at 45 deg spacing, 2 profiles, 3 dropout durations, 2 modes; n = 8 phases per mode/profile/duration cell) shows a phase-dependent result. The filter was better in 20 of 48 paired phase cells; by phase across both profiles and all three durations it was better in 6/6 cells at pi/2 and 3pi/2 and 0/6 cells at 0 and pi. At 0.5 Hz and 1.008 s dropout the KF mean RMSE was 18.33 deg vs 26.61 deg for hold; at 0.25 Hz and 0.208 s it was 3.13 vs 1.52 deg. Data: `docs/data/phase5_phase_sweep_summary.csv`, `docs/figures/phase5_phase_sweep.png`.

## Failure analysis

![Dropout trace](docs/figures/phase5_dropout_trace.png)

Run `kf_d05_f025_r1`, dropout window steps 250-280 (4.016 to 4.496 s). The true bearing changes by about 6.8 deg during the dropout while the KF estimate is propagated by the gyro term and moves toward zero; the controller reduces its turn command because the estimate is near zero, and the true error grows. The hold baseline keeps the last measured bearing and therefore keeps turning at the pre-dropout command. The matched-start control removes pre-dropout filter lag and still gives KF 7.65 deg versus hold 1.40 deg at 0.25 Hz / 0.496 s, so the failure is the gyro prediction itself, not the continuous filter's initial condition. The static-target control shows both modes at 0.303 to 0.304 deg when the target does not move, so the failure requires target motion; the current controls do not separate a missing target-motion model from the closed-loop command reduction. The gyro prediction sign was verified against a tracked trace during development; the failed sign check was not committed as raw data. Camera measurements also carry a systematic offset of about -0.25 to -0.30 deg relative to Supervisor truth in the static and step tests; it was not calibrated out and affects both modes equally.

## Limitations and artifact

Not tested: physical hardware, physical occlusion, other arenas or lighting, other timesteps in Phases 3 to 5, ROS2, dropout starting while the robot is already slewing, and a phase-robust primary grid. The simulation is deterministic at 16 ms with one thread and seed 1; repeat equality is exact on this machine and not claimed across platforms. The audited artifact is the committed repository at tag `v1.0`; the historical `phase1-complete` through `phase5-complete` tags mark pre-audit phase milestones and are retained for provenance. Every published figure has a generation script and raw CSV listed in `docs/visual-manifest.json`. The commands to regenerate all CSVs and figures are in `README.md`. Simulation validation is not hardware validation.
