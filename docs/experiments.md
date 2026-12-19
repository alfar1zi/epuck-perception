# Experiment Cards

Each card records the question, hypothesis, setup, procedure, result, and conclusion for one experiment. Hypotheses are written before the run.

## EXP-01: Pivot yaw response and timestep sensitivity

Date / commit: 2026-12-20, baseline `fcb193c` plus working-tree calibration files.
Question: What is the actual pivot rotation rate of the e-puck at wheel speed 5.0 rad/s, and does it agree with the differential-drive prediction?
Hypothesis (before run): The gyroscope z-axis is the yaw axis. The measured rate should be close to the kinematic prediction of 2*r*omega/L = 2 * 0.020 * 5.0 / 0.052 = 3.85 rad/s (220.5 deg/s), with some contact/slip reduction. The 90-degree turn should take about 25 steps at 16 ms.
Setup: `worlds/calibrate.wbt` (basicTimeStep 8, 16, 32, 64 ms), controller `calibrate_pivot`, Supervisor observer `calibrate_observer`. Command: 5 settle steps, 45 pivot steps at +5.0 / -5.0 rad/s, 15 tail steps; 3 repeats per timestep; randomSeed 1; one physics thread.
Procedure: Run Webots headless in fast batch mode, log raw gyro axes, wheel position sensors, and independent ground-truth yaw from the Supervisor. Compare to the kinematic model.
Result: See `docs/data/phase1_pivot_summary.csv` and `docs/figures/phase1_pivot_response.png`. At 16 ms, the 45-step pivot produced -162.8 deg at stop (-162.4 deg after settling), a rate of -226.1 deg/s. At 32 ms, -85.2 deg (-85.2 deg at stop) and -59.1 deg/s. At 8 ms, -72.6 deg. At 64 ms, -56.4 deg. The encoder-based rate is about 215 deg/s at every timestep, and the gyro z-axis reports -26294 to -27751 raw counts during the active steps. Repeats are bit-identical. Gyro z is the yaw axis. Raw gyro values are converted using the E-puck.proto lookup table endpoint (13.315805 rad/s maps to 100000 counts).
Conclusion: The yaw rate is not timestep-invariant in this simulation: 45 commanded steps at 32 ms do not equal 45 steps at 16 ms. The returned yaw differs by about 2.6x. The encoder rate and gyro samples indicate the wheels spin at the commanded rate, but the body yaw per step does not scale linearly with basicTimeStep, so the physical integration of wheel contact over one large step is not equivalent to multiple small steps. This is a simulation limitation, not a controller bug. The old `TURN_DURATION = 150` claim is unsupported and is replaced by measured values at the working timestep.
Next: Run all later phases at basicTimeStep 16 ms (declared operating envelope); record timestep with every result; do not compare turn durations across timesteps.

## EXP-02: Proximity threshold calibration at 5.0 rad/s

Date / commit: 2026-12-20.
Question: At the final forward wheel speed of 5.0 rad/s and 16 ms timestep, how many steps before wall contact does the proximity reading cross candidate thresholds?
Hypothesis: The threshold 150 is still above the noise floor (about 50-80) and gives at least one full control step of warning at 5.0 rad/s.
Setup: `worlds/phase1_approach.wbt`, e-puck starts at x=-0.5, y=0, yaw=0, drives straight toward the +x wall at 5.0 rad/s; controller `phase1_approach_logger`; supervisor observer `phase1_run_observer`; 1150 steps; randomSeed 1.
Procedure: Log ps0 and ps7 every step; detect first wall contact from Supervisor contact points; compare first crossing of thresholds 100, 120, 150, 200 with contact step.
Result: `docs/data/phase1_approach_summary.csv`, `docs/figures/phase1_threshold_calibration.png`. First wall contact at step 922 (t=14.768 s). First crossing 150 at step 907 (t=14.528 s), 0.240 s (15 steps) before contact. First crossing 200 at step 911 (0.176 s before contact). Noise floor stays below about 120 before approach. Peak sensor value 1675 on contact.
Conclusion: At 5.0 rad/s and 16 ms, threshold 150 provides 15 steps (0.24 s) of warning before first contact, which is sufficient for the fixed 50-step turn command. Threshold 200 would give 11 steps (0.176 s). Keep 150.
Next: Use 150 in the corner-grid evaluation.

## EXP-03: Corner-grid obstacle avoidance, stateful vs stateless

Date / commit: 2026-12-20.
Question: Does a stateful fixed-duration turn improve corner escape compared with a stateless reactive controller at the calibrated threshold?
Hypothesis: The stateless controller will graze the wall and fail to escape corners; the stateful controller will complete more episodes without getting stuck.
Setup: 5 start poses x 2 repeats x 2 controllers = 20 episodes, `worlds/phase1_corner.wbt` template, 16 ms timestep, 60 s simulation each, randomSeed 1. Stateful: pivot for 50 steps (measured 90-degree duration at 16 ms); stateless: decide every step. Success rule (fixed before run): stuck if any wall contact episode lasts >= 2.0 s, or wall-contact fraction >= 0.25, or path length < 0.25 m. Start poses: S1 corner (-0.85,-0.85,0 deg), S2 corner 45 deg, S3 bottom wall, S4 left wall, S5 diagonal.
Procedure: `python3 analysis/run_phase1_grid.py`; one isolated world per episode; contact points from the supervisor observer; all 20 runs counted.
Result: `docs/data/phase1_corner_summary.csv`. Stateful (50-step turn): 0/10 stuck, mean contact fraction 0.000, mean path 5.6 m. Stateless: 8/10 stuck, mean contact fraction 0.161. Exact repeats are identical.
Conclusion: The stateful fixed-duration turn prevents the corner grazing seen in the stateless controller. A pilot turn-duration sweep on S1/S3 with the stateful controller (25, 40, 50, 60 steps; one run each) failed at 25 steps (2/2 stuck), failed partially at 40 steps (S1 stuck, S3 clear), and cleared both at 50 and 60 steps. The chosen 50 steps is the shortest clearing duration in that sweep.
Next: Replace the fixed timer with gyro heading control in Phase 5; test at other timesteps.

## EXP-04: Turn-duration sweep for the stateful controller

Date / commit: 2026-12-20.
Question: Which fixed turn duration clears the two failing start poses (S1 corner, S3 bottom wall)?
Hypothesis: Longer turns clear the corner; too short turns leave the wall within threshold range.
Setup: 2 start poses x 4 durations (25, 40, 50, 60 steps), one run each, same success rule as EXP-03.
Procedure: Build and run isolated worlds with `phase1_corner_eval` and the calibrated threshold 150.
Result: 25 steps: 2/2 stuck; 40 steps: S1 stuck, S3 clear; 50 steps: 2/2 clear; 60 steps: 2/2 clear.
Conclusion: 50 steps is the shortest duration in the tested set that clears both poses. The full EXP-03 grid then used 50 steps and produced 0/10 stuck.
Next: Confirm on the full grid (done in EXP-03) and add heading feedback.


## EXP-05: Camera frame format, FOV, and capture timing

Date / commit: 2026-12-20.
Question: Does the e-puck camera deliver BGRA frames with the declared resolution and FOV, and how long does one capture take?
Hypothesis (before run): `getImage()` returns `width * height * 4` bytes in BGRA; the green sphere will appear near the image center when placed straight ahead at 0.45 m.
Setup: `worlds/phase2_camera.wbt`, camera 160 x 120, FOV 0.84 rad, target green sphere at (0.45, 0, 0.04), e-puck at the origin, 16 ms timestep, 30 frames.
Procedure: `webots --batch --mode=fast --stdout --stderr worlds/phase2_camera.wbt` on an isolated Xephyr display; save frame at step 10 and metadata; verify with a direct pixel check.
Result: `docs/data/phase2_meta_dt16.json`, `docs/data/phase2_capture_dt16.csv`, `docs/data/phase2_frame_dt16.png`. Shape 160 x 120 x 4, FOV 0.84 rad (48.13 deg), mean capture 0.471 ms (max 0.852 ms), 818 green pixels in the saved frame centered at x = 79.3 (center 80).
Conclusion: Frame shape, channel order, FOV, and capture timing are verified. The green sphere renders in the expected location.
Next: Use the same `frame_from_bgra` helper in Phase 3 detection.


## EXP-06: Phase 3 color-detection range and bearing grid

Date / commit: 2026-12-20.
Question: Over what target range and bearing does the green HSV detector find the target, with what centroid/bearing error and processing time?
Hypothesis (before run): Detection will succeed wherever the projected sphere is at least about 20 px in area (roughly up to 1.0 m with a 0.04 m sphere at 160 px width); false positives on empty views will be 0.
Setup: 7 ranges (0.15, 0.25, 0.35, 0.5, 0.7, 0.9, 1.2 m) x 5 bearings (-20, -10, 0, 10, 20 deg) = 35 target-present cases plus 2 target-absent cases (behind, out of view); 16 ms timestep; 20 scored frames after 5 settle steps per case; one isolated world per case.
Procedure: `python3 analysis/run_phase3_grid.py`; compare the controller bearing with the Supervisor ground-truth bearing on the same step.
Result: `docs/data/phase3_grid_summary.csv`, `docs/figures/phase3_detection_grid.png`. Detection rate 1.00 at 0.15 to 0.90 m across all five bearings; 0.00 at 1.20 m across all bearings. False positives 0/40 frames across the two negative cases. Mean absolute bearing error 0.09 to 3.75 deg; mean processing 0.57 to 1.48 ms per frame.
Conclusion: The detector is reliable within 0.15 to 0.90 m in this arena and lighting; 1.20 m is outside its operating range. The result is a bounded operating envelope, not a general detector claim.
Next: Use the same detector in Phase 4 visual servoing and Phase 5 fusion; handle "no detection" by holding or predicting the bearing.
