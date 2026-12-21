# Experiment Cards

Each card records the question, hypothesis, setup, procedure, result, and conclusion for one experiment. Hypotheses are recorded per card; the commit history does not prove every hypothesis was written before its run.

## EXP-01: Pivot yaw response and timestep sensitivity

Date / commit: 2026-12-20, baseline `fcb193c` plus working-tree calibration files.
Question: What is the actual pivot rotation rate of the e-puck at wheel speed 5.0 rad/s, and does it agree with the differential-drive prediction?
Hypothesis (before run): The gyroscope z-axis is the yaw axis. The measured rate should be close to the kinematic prediction of 2*r*omega/L = 2 * 0.020 * 5.0 / 0.052 = 3.85 rad/s (220.5 deg/s), with some contact/slip reduction. The 90-degree turn should take about 25 steps at 16 ms.
Setup: `worlds/calibrate.wbt` (basicTimeStep 8, 16, 32, 64 ms), controller `calibrate_pivot`, Supervisor observer `calibrate_observer`; runner `analysis/run_phase1_calibration.py`. Command: 5 settle steps, 45 pivot steps at +5.0 / -5.0 rad/s, 15 tail steps; 3 repeats per timestep plus 3 repeats of the 25-step pivot at 16 ms; randomSeed 1; optimalThreadCount 1.
Procedure: Run Webots headless in fast batch mode, log raw gyro axes, wheel position sensors, and independent ground-truth yaw from the Supervisor. Compare to the kinematic model. Integration uses rows start+1..end inclusive because the command set on row `start` takes effect in the following step.
Result: See `docs/data/phase1_pivot_summary.csv` and `docs/figures/phase1_pivot_response.png`. At 16 ms, the 45-step pivot produced -162.8 deg at stop (-162.4 deg after settling), a rate of -226.1 deg/s, gyro z integral -162.8 deg, encoder rate 220.3 deg/s. At 32 ms, -85.2 deg at stop (-84.8 deg after settling) and -59.1 deg/s. At 8 ms, -72.6 deg. At 64 ms, -56.4 deg. At 16 ms the 25-step pivot produced -86.8 deg at stop (-86.4 deg after settling). Encoder rate is 218.3 to 220.7 deg/s across timesteps. Repeats are bit-identical. Gyro z is the yaw axis. Raw gyro values are converted using the E-puck.proto lookup table endpoint (13.315805 rad/s maps to 100000 counts).
Conclusion: The yaw rate is not timestep-invariant in this simulation: 45 commanded steps at 32 ms do not equal 45 steps at 16 ms. The 16 ms yaw is 1.91x the 32 ms yaw and 2.89x the 64 ms yaw. The encoder rate and gyro samples indicate the wheels spin at the commanded rate, but the body yaw per step does not scale linearly with basicTimeStep, so the physical integration of wheel contact over one large step is not equivalent to multiple small steps. This is a simulation limitation, not a controller bug. The 25-step pivot is the ~90-degree calibration; the corner controller uses 50 steps (~175-185 deg) because that is the shortest tested turn that cleared both hard start poses (EXP-04).
Next: Run all later phases at basicTimeStep 16 ms (declared operating envelope); record timestep with every result; do not compare turn durations across timesteps.

## EXP-02: Proximity threshold calibration at 5.0 rad/s

Date / commit: 2026-12-20.
Question: At the final forward wheel speed of 5.0 rad/s and 16 ms timestep, how many steps before wall contact does the proximity reading cross candidate thresholds?
Hypothesis: The threshold 150 is still above the noise floor (about 50-80) and gives at least one full control step of warning at 5.0 rad/s.
Setup: `worlds/phase1_approach.wbt`, e-puck starts at x=-0.5, y=0, yaw=0, drives straight toward the +x wall at 5.0 rad/s; controller `phase1_approach_logger`; supervisor observer `phase1_run_observer`; 1150 steps; randomSeed 1.
Procedure: Log ps0 and ps7 every step; detect first wall contact from Supervisor contact points; compare first crossing of thresholds 100, 120, 150, 200 with contact step.
Result: `docs/data/phase1_approach_summary.csv`, `docs/figures/phase1_threshold_calibration.png`. First wall contact at step 914 (t=14.624 s). First crossing 150 at step 900 (t=14.400 s), 0.224 s (14 steps) before contact. First crossing 200 at step 903 (0.176 s before contact). Peak sensor value 1569.1 on contact.
Conclusion: At 5.0 rad/s and 16 ms, threshold 150 provides 14 steps (0.224 s) of warning before first contact, which is sufficient for the fixed 50-step turn command. Threshold 200 would give 11 steps (0.176 s). Keep 150.
Next: Use 150 in the corner-grid evaluation.

## EXP-03: Corner-grid obstacle avoidance, stateful vs stateless

Date / commit: 2026-12-20.
Question: Does a stateful fixed-duration turn improve corner escape compared with a stateless reactive controller at the calibrated threshold?
Hypothesis: The stateless controller will graze the wall and fail to escape corners; the stateful controller will complete more episodes without getting stuck.
Setup: 5 start poses x 2 repeats x 2 controllers = 20 episodes, `worlds/phase1_corner.wbt` template, 16 ms timestep, 60 s simulation each, randomSeed 1, one thread. Stateful: pivot for 50 steps (~175-185 deg); stateless: decide every step. Success rule: stuck if any wall contact episode lasts >= 2.0 s, or wall-contact fraction >= 0.25, or path length < 0.25 m. Start poses: S1 corner (-0.85,-0.85,0 deg), S2 corner 45 deg, S3 bottom wall -90 deg, S4 left wall 180 deg, S5 diagonal 225 deg; the runner converts degrees to radians before setting the pose.
Procedure: `python3 analysis/run_phase1_grid.py`; one isolated world per episode; contact points from the supervisor observer; all 20 runs counted.
Result: `docs/data/phase1_corner_summary.csv`. Stateful (50-step turn): 0/10 stuck, mean contact fraction 0.000, mean path 5.8 m. Stateless: 4/10 stuck (S3 and S4, two repeats each), mean contact fraction 0.075, mean path 1.8 m. Exact repeats are identical.
Conclusion: The stateful fixed-duration turn prevents the wall grazing seen in the stateless controller on the bottom-wall and left-wall poses. The turn-duration sweep (`docs/data/phase1_turn_sweep_summary.csv`) found 25 steps stuck on S3, 40 steps stuck on S1, and 50 and 60 steps clear on both; 50 steps is the shortest tested duration that cleared both poses.
Next: The fixed timer was not replaced in this study; the gyroscope was used in Phase 5 for bearing fusion instead.

## EXP-04: Turn-duration sweep for the stateful controller

Date / commit: 2026-12-20.
Question: Which fixed turn duration clears the two failing start poses (S1 corner, S3 bottom wall)?
Hypothesis: Longer turns clear the corner; too short turns leave the wall within threshold range.
Setup: 2 start poses x 4 durations (25, 40, 50, 60 steps), one run each, same success rule as EXP-03.
Procedure: Build and run isolated worlds with `phase1_corner_eval` and the calibrated threshold 150.
Result: `docs/data/phase1_turn_sweep_summary.csv` (runner `analysis/run_phase1_turn_sweep.py`, corrected initial poses). 25 steps: S1 clear, S3 stuck (contact fraction 0.289, longest 9.504 s); 40 steps: S1 stuck (0.218, longest 12.688 s), S3 clear; 50 steps: 2/2 clear; 60 steps: 2/2 clear.
Conclusion: 50 steps is the shortest duration in the tested set that clears both poses. The full EXP-03 grid then used 50 steps and produced 0/10 stuck.
Next: Confirm on the full grid (done in EXP-03); heading feedback was not added in this study.


## EXP-05: Camera frame format, FOV, and capture timing

Date / commit: 2026-12-20.
Question: Does the e-puck camera deliver BGRA frames with the declared resolution and FOV, and how long does one capture take?
Hypothesis (before run): `getImage()` returns `width * height * 4` bytes in BGRA; the green sphere will appear near the image center when placed straight ahead at 0.45 m.
Setup: `worlds/phase2_camera.wbt`, camera 160 x 120, FOV 0.84 rad, target green sphere at (0.45, 0, 0.04), e-puck at the origin, 16 ms timestep, 30 frames.
Procedure: `webots --batch --mode=fast --stdout --stderr worlds/phase2_camera.wbt` on an isolated Xephyr display; save frame at step 10 and metadata; verify with a direct pixel check.
Result: `docs/data/phase2_meta_dt16.json`, `docs/data/phase2_capture_dt16.csv`, `docs/data/phase2_frame_dt16.png`. Shape 160 x 120 x 4, FOV 0.84 rad (48.13 deg), mean capture 0.471 ms (max 0.852 ms), detector contour 646 px (691 mask pixels), bbox x 63..96, y 38..64, centroid x = 78.96 (center 80).
Conclusion: Frame shape, channel order, FOV, and capture timing are verified. The green sphere renders in the expected location.
Next: Use the same `frame_from_bgra` helper in Phase 3 detection.


## EXP-06: Phase 3 color-detection range and bearing grid

Date / commit: 2026-12-20.
Question: Over what target range and bearing does the green HSV detector find the target, with what centroid/bearing error and processing time?
Hypothesis (before run): Detection will succeed wherever the projected sphere is at least about 20 px in area (roughly up to 1.0 m with a 0.04 m sphere at 160 px width); false positives on empty views will be 0.
Setup: 6 ranges (0.15, 0.25, 0.35, 0.5, 0.7, 0.9 m) x 5 bearings (-20, -10, 0, 10, 20 deg) = 30 target-present cases plus 2 target-absent cases (behind, out of view); 16 ms timestep; 20 scored frames after 5 settle steps per case; one isolated world per case. An earlier 1.20 m range was removed because those targets were outside the 2 m x 2 m arena, behind the wall.
Procedure: `python3 analysis/run_phase3_grid.py`; compare the controller bearing with the Supervisor ground-truth bearing from the camera position on the same step; count clipped frames where the bounding box touches the image border and exclude them from the bearing-error average.
Result: `docs/data/phase3_grid_summary.csv`, `docs/figures/phase3_detection_grid.png`. Detection rate 1.00 at 0.15 to 0.90 m across all five bearings. False positives 0/40 frames across the two negative cases. Bearing error 0.06 to 0.96 deg on unclipped cells; all 0.15 m cells and the +/-20 deg cells at 0.25 to 0.70 m are clipped at the image border and excluded from that average. Mean processing 0.78 to 2.04 ms per frame, max 17.1 ms.
Conclusion: The detector is reliable within 0.15 to 0.90 m in this arena and lighting for detection, with bearing error under 1 deg on unclipped frames. The operating range beyond 0.90 m was not tested inside the arena. The result is a bounded operating envelope, not a general detector claim.
Next: Use the same detector in Phase 4 visual servoing and Phase 5 fusion; handle "no detection" by holding or predicting the bearing.


## EXP-07: Phase 4 P/PD/PID bearing step response

Date / commit: 2026-12-20.
Question: How do P, PD, and PID gains affect bearing step response in the camera-only pivot controller?
Hypothesis (before run): Increasing Kp reduces rise time; D reduces overshoot if overshoot appears; I removes steady-state error but can add overshoot.
Setup: Fixed target at (0.5, -0.15) m, initial true bearing 0.3089 rad (17.7 deg); 9 configurations (P Kp=1,2,4,8; PD Kp=4 with Kd=0.1,0.2,0.4; PID Kp=4 Kd=0.2 with Ki=1,3); 4.0 s per run; 16 ms; one isolated world each; truth from Supervisor observer at the camera position.
Procedure: `python3 analysis/run_phase4_grid.py`; compute rise, settling (2% band), overshoot, last-0.8 s mean |error|, saturation, detection rate.
Result: `docs/data/phase4_grid_summary.csv`, `docs/figures/phase4_step_response.png`, `docs/figures/phase4_control_summary.png`. P Kp=4 settles in 1.728 s; P Kp=8 in 0.880 s; P Kp=1 fails to settle within 4 s. PD with Kd=0.1/0.2/0.4 settles in 1.856/2.000/2.288 s, slower than P Kp=4. PID Ki=1 does not settle within 4 s (6.1% overshoot, steady-state 0.717 deg); Ki=3 settles in 3.424 s (15.14% overshoot, steady-state 0.250 deg). No run saturated the +/-5.0 rad/s limit.
Conclusion: P alone is sufficient for this bearing loop in the tested range; positive Kd slowed the response and integral action was not justified given the ~0.26 deg residual. Negative result on PD/PID is reported as observed.
Next: Use P Kp=4 as the baseline bearing controller for the Phase 4 moving-target test and Phase 5 fusion.

## EXP-08: Phase 4 moving-target bearing tracking

Date / commit: 2026-12-20.
Question: Can the P controller track a moving target in bearing?
Hypothesis (before run): With y = 0.15 sin(2*pi*0.25*t), a P Kp=4 loop will track the target with bounded error and continuous detection.
Setup: `worlds/phase4_moving.wbt`, target x=0.5 m, y amplitude 0.15 m, 0.25 Hz; P Kp=4; 500 steps (8.0 s) at 16 ms.
Procedure: Supervisor moves the target each step and logs true bearing; controller logs detection and command.
Result: `docs/data/phase4_moving_summary.csv`, `docs/data/phase4_moving_observer_p_kp4.csv`, `docs/data/phase4_controller_moving_p_kp4.csv`, `docs/figures/phase4_moving_target.png`; runner `analysis/run_phase4_moving.py`. Detection 500/500 frames; true bearing error 5.90 deg RMSE, mean 5.25 deg, max 9.14 deg; camera measurement residual 0.42 deg RMSE.
Conclusion: The loop tracks the moving target without losing it; the error is lag, not loss of detection. A velocity feedforward or lead term is the natural next step for moving targets.
Next: Phase 5 adds gyro prediction during camera dropout.


## EXP-09: Phase 5 camera-dropout ablation (primary grid)

Date / commit: 2026-12-20.
Question: During 0.2/0.5/1.0 s camera dropouts while tracking a moving target, does gyro-aided bearing prediction reduce error compared with holding the last camera bearing?
Hypothesis (before run): Gyro prediction will reduce bearing RMSE during dropout because it accounts for the robot's own turning; the effect should grow with dropout duration.
Setup: 2 modes (hold, kf) x 3 durations (0.208, 0.496, 1.008 s) x 2 profiles (0.15 m amplitude at 0.25 and 0.50 Hz) x 2 repeats = 24 runs; dropout starts at step 250 (4.016 s) of 600; 16 ms; P Kp=4 on the estimate; R=2.47e-5, Q=1.96e-6 fixed tuning constants (not re-estimated after the calibration fix); one isolated world per run. Repeats are bit-identical (effective n=1 per cell).
Procedure: `python3 analysis/run_phase5_ablation.py`; compute RMSE/max error against Supervisor true bearing from the camera position during the dropout window; all 24 runs counted. Static control: `python3 analysis/run_phase5_static_control.py`. Frozen multi-phase sweep: `python3 analysis/run_phase5_phase_sweep.py`.
Result: `docs/data/phase5_ablation_summary.csv`, `docs/figures/phase5_dropout_ablation.png`, `docs/figures/phase5_dropout_trace.png`. Hold RMSE: 0.84-9.90 deg; KF RMSE: 4.79-15.49 deg. The filter was worse in all 6 condition cells (1.5x to 7.9x). Reacquisition to within 2 deg was 0.0 s for hold and 0.016-0.096 s for KF. Exploratory static-target control: hold 0.303 deg, KF 0.304 deg at all durations (`docs/data/phase5_ablation_static_summary.csv`). Frozen multi-phase sweep: the filter was better in 20/48 paired phase cells, 6/6 at pi/2 and 3pi/2 and 0/6 at 0 and pi (`docs/data/phase5_phase_sweep_summary.csv`, `docs/figures/phase5_phase_sweep.png`).
Conclusion: Hypothesis rejected for the scheduled phase and operating envelope. Gyro prediction models robot yaw but not target motion; at the zero-crossing phase it cancels the turn that the hold baseline keeps. The matched-start control (EXP-11) rules out pre-dropout filter lag, and the phase sweep shows the direction of the effect depends on target phase, so the phase-0 result is phase-specific. A model that includes target angular velocity is required before gyro fusion is justified.
Next: A target-velocity state or a visual-inertial estimator, and a multi-phase primary protocol, before claiming a general fusion result.


## EXP-10: Phase 5 frozen multi-phase dropout sweep

Date / commit: 2026-12-21. Protocol definition committed in `8a73b53` (analysis/run_phase5_phase_sweep.py) ahead of the recorded results commit `a050a7c`; the grid extends the earlier 16-run exploratory sweep and is not a pre-registered design.
Question: Does the Phase 5 hold-vs-KF comparison depend on the target phase at dropout?
Hypothesis: Because the primary grid drops at a zero crossing, the direction of the effect depends on target phase; a multi-phase grid can measure the phase dependence rather than a single phase.
Setup: 8 target phases (0, 45, 90, 135, 180, 225, 270, 315 deg) x 2 profiles (0.25 and 0.50 Hz, 0.15 m amplitude) x 3 dropout durations (0.208, 0.496, 1.008 s) x 2 modes (hold, kf); 8 phases per mode/profile/duration cell (n = 8); paired hold/KF at identical phase/profile/duration; 1 deterministic run per cell = 96 runs; dropout starts at step 250 (4.016 s); 600 steps; 16 ms.
Procedure: `python3 analysis/run_phase5_phase_sweep.py`; observer adds the phase offset to y(t); compare dropout bearing RMSE against Supervisor truth.
Result: `docs/data/phase5_phase_sweep_summary.csv`, `docs/figures/phase5_phase_sweep.png`. All 96 runs completed (one run hit an infrastructure timeout and was rerun with the same arguments; the retried row is in the summary). The filter was better in 20/48 paired phase cells. By phase across both profiles and all three durations it was better in 6/6 cells at pi/2 and 3pi/2 and 0/6 at 0 and pi. Mean RMSE by cell: 0.25 Hz / 0.208 s hold 1.52 vs KF 3.13 deg; 0.25 Hz / 0.496 s 4.03 vs 6.07; 0.25 Hz / 1.008 s 10.03 vs 10.83; 0.5 Hz / 0.208 s 4.52 vs 6.37; 0.5 Hz / 0.496 s 12.04 vs 11.81; 0.5 Hz / 1.008 s 26.61 vs 18.33.
Conclusion: The effect is phase-dependent. The filter is better when the target is near peak velocity in the direction the robot is turning (pi/2 and 3pi/2) and worse at the zero-crossing phases (0 and pi). The primary phase-0 result is phase-specific, not a general claim about gyro fusion. This is a frozen grid with n = 8 phases per cell, not a population estimate.
Next: Add a target-velocity state and test whether a phase-conditioned prior or a better process model removes the zero-crossing failure.

## EXP-11: Phase 5 matched-start dropout control

Date / commit: 2026-12-21, after the primary grid.
Question: Is the KF failure in EXP-09 caused by pre-dropout filter lag rather than the gyro prediction during dropout?
Hypothesis: If the continuous filter's pre-dropout estimate lags the measurement, setting both modes' pre-dropout estimate to the last camera measurement should reduce the KF error; if the gyro prediction itself is wrong, KF will still be worse than hold.
Setup: `controllers/phase5_sensor_fusion` mode `kf_matched` (pre-dropout estimate equals the camera measurement; during dropout propagate `estimate + omega*dt`). 2 modes (hold, kf_matched) x 3 durations x 2 profiles x 2 repeats = 24 runs; same world, 600 steps, 16 ms, dropout start step 250.
Procedure: `python3 analysis/run_phase5_matched.py`; compare dropout bearing RMSE against Supervisor truth.
Result: `docs/data/phase5_matched_summary.csv`. Hold 0.84 to 9.90 deg; KF matched 3.53 to 12.98 deg; KF worse in all six cells (e.g. 0.25 Hz / 0.496 s: hold 1.395, KF 7.649). Pre-dropout RMSE is identical between modes (0.2802 and 0.7258 deg for the two profiles).
Conclusion: Pre-dropout filter lag is not the cause; the gyro propagation itself increases error at this dropout phase. Together with EXP-10, the effect is phase-dependent and requires a target-motion model.
Next: Add a target-velocity state and freeze a multi-phase protocol.
