# Development Log: E-puck Perception Rover

This document records the technical process, decisions, calibration data, and issue history for each development phase of this project. Its purpose is to show the engineering method behind the results, not only the final outcome.

Each entry follows the same structure: Objective, Approach, Implementation, Data (if applicable), Issues and Resolutions, Result, Known Limitations and Future Work.

**Setup:** Webots R2025a, Python 3, Linux Mint 22.3. All controllers use the native Webots Robot API.

**How to run:** open `worlds/main.wbt` in Webots. The `phase1_basic_motion` controller (in `controllers/`) is assigned to the e-puck robot in that world. Press Play.

---

## Phase 0: Setup and Scope Decisions

### Objective
Define the platform and the scope of the project so that development effort goes into perception and control, not into infrastructure.

### Decision 1: Use the built-in E-puck model
Webots provides an E-puck model with a camera, an accelerometer and a gyroscope, 8 infrared proximity sensors, and two independently driven wheels (differential drive). Designing a custom chassis was rejected because this project focuses on perception, control, and sensor fusion, not on mechanical design. Using a validated platform removes work that would not contribute to the project objectives.

### Decision 2: Native Webots API first, ROS2 last
Webots controllers run through the native Robot API and do not require ROS2. ROS2 is available only as an optional bridge (`webots_ros2`).

ROS2 integration is placed in the final phase. The perception and control core should be built and understood with a single software layer first, so that any problem can be isolated to one layer at a time. ROS 2 Jazzy is the distribution targeted at Ubuntu 24.04, which is the base of Linux Mint 22.3. Before that phase starts, two points must be verified: that the `webots_ros2` release matches Webots R2025a, and that the Jazzy packages install cleanly on Linux Mint.

---

## Phase 1: Basic Motion and Reactive Obstacle Avoidance

### Objective
Replace the default demo controller with a custom Python controller that drives the robot forward, pivots, and reacts to obstacles using program logic. Measure the pivot response and calibrate the proximity threshold instead of choosing values by eye.

### Approach
The controller uses the native Webots Python API. Each wheel motor (`left wheel motor`, `right wheel motor`) is switched to velocity-control mode with `setPosition(float('inf'))` and then driven with `setVelocity()`. Wheel speeds are in rad/s. Obstacle detection uses two of the e-puck infrared proximity sensors: `ps7` (front left) and `ps0` (front right). Higher readings mean a closer obstacle.

### Motion Model: Differential Drive Kinematics
With wheel angular velocities $\omega_L$ and $\omega_R$, wheel radius $r$, and axle length $L$, the robot's forward speed $v$ and rotation rate $\omega$ are:

$$v = \frac{r(\omega_R + \omega_L)}{2} \qquad \omega = \frac{r(\omega_R - \omega_L)}{L}$$

The E-puck proto defines wheel radius 0.020 m. The axle length used here is 0.052 m (the value commonly cited for the e-puck; the exact contact geometry differs slightly because the wheels sit at y = +/-0.026 m). At a pivot command of +5.0 / -5.0 rad/s the model predicts $\omega = 2 * 0.020 * 5.0 / 0.052 = 3.85$ rad/s (220.5 deg/s), or 90 degrees in 0.41 s (about 25 steps at 16 ms).

### Calibration Data: Pivot Response (EXP-01)
Raw gyroscope axes, wheel position sensors, and independent ground-truth yaw (Supervisor) were logged for a 45-step pivot at +5.0 / -5.0 rad/s. Three repeats were identical at each timestep. The full table is `docs/data/phase1_pivot_summary.csv`; the plot is `docs/figures/phase1_pivot_response.png`.

| basicTimeStep | Steps | Yaw at stop (deg) | Yaw rate (deg/s) | Gyro z integral (deg) | Encoder rate (deg/s) |
|---|---|---|---|---|---|
| 8 ms | 45 | -72.6 | -201.5 | -72.5 | 220.7 |
| 16 ms | 45 | -162.8 | -226.1 | -162.8 | 220.3 |
| 32 ms | 45 | -85.2 | -59.1 | -85.2 | 219.7 |
| 64 ms | 45 | -56.4 | -19.6 | -56.7 | 218.3 |

The gyroscope yaw axis is z. Raw gyro values are converted with the E-puck.proto lookup table endpoint (13.315805 rad/s maps to 100000 counts).

A second calibration at 16 ms with a 25-step pivot produced -86.8 deg at stop and -86.4 deg after settling; this is the ~90-degree turn duration. The corner controller uses 50 steps, which measures about 175-185 deg (a U-turn), because 50 steps was the shortest tested duration that cleared both hard start poses (EXP-04).

### Calibration Data: Proximity Threshold (EXP-02)
With the robot driving straight at 5.0 rad/s from x = -0.5 m toward the +x wall at 16 ms, first wall contact occurred at step 914 (14.624 s) after the robot-height drop transient was removed (robot z = 0). The raw sensor trace is `docs/data/phase1_approach_sensor_dt16_s5.csv`, the summary is `docs/data/phase1_approach_summary.csv`, and the plot is `docs/figures/phase1_threshold_calibration.png`.

| Threshold | First crossing step | Lead time before first contact |
|---|---|---|
| 100 | 891 | 0.368 s |
| 120 | 895 | 0.304 s |
| 150 | 900 | 0.224 s (14 steps) |
| 200 | 903 | 0.176 s |

The contact plateau reached 1569.1 raw units. Threshold 150 gives 14 steps (0.224 s) of warning, which is enough for the controller to commit to the 50-step clearing turn.

### Implementation Detail: Stateful Turning as a Finite State Machine
The first version decided the turn direction again at every simulation step, with no memory of earlier steps. The robot started to turn, and as soon as the sensor value dropped below the threshold after only a small rotation, it resumed forward motion. The result was repeated grazing along the wall, and in corners the robot could not escape.

The fix was to add explicit state (`turning`, `turn_counter`). The controller is now a two-state finite state machine:

| State | Action | Transition |
|---|---|---|
| CRUISE | Drive straight at +5.0, +5.0 | If either sensor exceeds 150: choose the pivot direction, load `turn_counter = TURN_DURATION`, go to TURN |
| TURN | Pivot at +5.0, -5.0 (or the reverse) | Decrement `turn_counter` each step; when it reaches 0, go to CRUISE |

The pivot direction is chosen by comparing the two sensor values: the robot turns away from the side with the higher reading.

### Corner Evaluation (EXP-03, EXP-04)
Success rule: an episode is stuck if any wall-contact episode lasts at least 2.0 s, or the wall-contact fraction is at least 0.25, or the path length is below 0.25 m. Runs: 5 start poses x 2 repeats x 2 controllers = 20 episodes, 60 s simulation each, 16 ms timestep. A pilot sweep of the stateful turn duration on two poses (25, 40, 50, 60 steps, `docs/data/phase1_turn_sweep_summary.csv`) found 25 steps stuck on S3, 40 steps stuck on S1, and 50 and 60 steps clear on both; 50 steps is the shortest tested duration that cleared both poses.

| Controller | Turn duration | Stuck episodes | Mean wall-contact fraction | Mean path |
|---|---|---|---|---|
| stateful FSM | 50 steps | 0 / 10 | 0.000 | 5.8 m |
| stateless reaction | decision every step | 4 / 10 | 0.075 | 1.8 m |

The stateful controller escaped all ten episodes. The stateless controller got stuck on S3 (bottom wall) and S4 (left wall), two repeats each, and escaped S1, S2, and S5. Full per-episode numbers are in `docs/data/phase1_corner_summary.csv`; plots are `docs/figures/phase1_corner_results.png` and `docs/figures/phase1_corner_trajectories.png`.

### Issues and Resolutions

| Issue | Cause | Resolution |
|---|---|---|
| `NameError` for `turn_left_speed` and `turn_right_speed` | The speed variables were used in the execution branch but never assigned in the detection branch | Assign the speed variables inside the detection branch and use them once in the execution branch |
| `NameError` for `false` | Python boolean literals are case sensitive (`True` and `False`), so `false` was read as an undefined variable | Corrected the capitalization |
| Robot drove in reverse when no obstacle was present | Negative velocities from an earlier reverse-motion test were left in the default branch | Restored forward velocities in the default branch |
| PositionSensor `getPosition` AttributeError | The Webots Python API uses `getValue()` for PositionSensor | Replaced with `getValue()` |
| Phase 1 start headings wrong for S2-S5 | Runner passed degrees to the observer, which applied radians | Convert degrees to radians in the runner, set the initial pose before the first step, and rerun the 20-episode grid |
| Corner runner stale controllerArgs match | Template had 50 steps while the runner matched 25, so per-episode tags were not written | Match controllerArgs with a regex and clean stale per-run files |
| Pivot gyro/encoder off-by-one | Command set on row `start` takes effect on rows `start+1..end`; analysis included the wrong rows | Shift integration to `start+1..end` inclusive; rerun calibration and summary |
| Approach drop transient | `phase1_approach.wbt` started the robot at z=0.02 m above the floor | Set z=0 and add `optimalThreadCount 1`; rerun approach |

### Result
The robot drives forward, pivots away from a detected wall, and returns to forward motion. The pivot rate and turn duration are measured, the proximity threshold is calibrated at the final speed, and the stateful turn order cleared 10 of 10 corner-grid episodes at 16 ms; the stateless baseline was stuck in 4 of 10.

### Known Limitations and Future Work
1. **Turning is time-based at a fixed timestep, not angle-based.** The measured yaw for a 45-step pivot depends strongly on `basicTimeStep` (162.8 deg at 16 ms, 85.2 deg at 32 ms, 56.4 deg at 64 ms), while the wheel encoder rate stays near 218 to 221 deg/s. This is a simulation contact-integration limitation and is why all experiments in this project declare `basicTimeStep = 16 ms` in the operating envelope. The fixed timer was not replaced in this study; Phase 5 used the gyroscope for a bearing-fusion question instead.
2. **Corner behavior was tested at one timestep and one arena size** (`floorSize 2 2`, 60 s per episode). The grid uses 2 repeats per pose and reports descriptive counts, not population confidence intervals.
3. **The threshold and turn duration were calibrated on one approach geometry** (straight-on wall at 5.0 rad/s). Different approach angles were not tested.
4. **No gyro heading feedback yet.**

### References
- R. Siegwart, I. R. Nourbakhsh, D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed., MIT Press, 2011 (differential drive kinematics).
- F. Mondada et al., "The e-puck, a Robot Designed for Education in Engineering," Robotica 2009 (platform).
- Cyberbotics, Webots R2025a Reference Manual: Gyro, WorldInfo (see `docs/references.md`).

## Phase 2: Camera Data Capture

### Objective
Verify that camera frames from the Webots E-puck camera are read with the
correct shape, byte order, field of view, and timing in Python.

### Approach
The e-puck camera node was resized to 160 x 120 pixels through the E-puck
proto fields (`camera_width`, `camera_height`). The controller calls
`camera.enable(timestep)` and reads `camera.getImage()`, which returns raw BGRA
bytes. The helper `controllers/rover_vision.py` reshapes to `(height, width,
4)` and drops the alpha channel for the BGR frame. A bright green sphere
(radius 0.04 m) is placed at x = 0.45 m as a known reference.

### Data
- `docs/data/phase2_meta_dt16.json`: width 160, height 120, FOV 0.84 rad
  (48.13 deg), 30 frames, mean capture processing 0.471 ms, max 0.852 ms.
- `docs/data/phase2_capture_dt16.csv`: per-step capture time and mean BGR.
- `docs/data/phase2_observer_dt16.json`: Supervisor pose and target position
  for the same 30 steps.
- `docs/data/phase2_frame_dt16.png`: saved frame at step 10.

### Verification
The saved PNG displays the arena and green sphere with the expected colors.
Running `detect_green` on the saved frame finds a 646 px contour (691 mask
pixels) with bounding box x 63..96, y 38..64 and centroid x = 78.96 (image
center 80), consistent with the target at 0.45 m in front of the robot.

### Issues and Resolutions
| Issue | Cause | Resolution |
|---|---|---|
| `ModuleNotFoundError: rover_vision` | Webots starts each controller with its own folder as cwd | Insert the project controllers directory into `sys.path` before import |
| Controller output written under the controller folder | Relative output path resolved from the controller cwd | Resolve the output directory from `__file__` |

### Result
Frames are 160 x 120 x 4 BGRA, the BGR view renders the green sphere correctly,
FOV is 0.84 rad, and processing is below 1 ms per frame on this machine.

### Known Limitations
1. The camera has no noise or motion blur enabled; real cameras would need
   those effects tested separately.
2. Resolution 160 x 120 is a project choice; the default proto resolution is
   52 x 39.



## Phase 3: Color-Target Detection

### Objective
Detect a bright green target in the e-puck camera frame and measure detection
rate, centroid error, and processing time across target range and bearing.

### Approach
`controllers/rover_vision.py` converts the BGRA frame to BGR, converts BGR to
HSV, thresholds the green hue band `[45..85, 90..255, 60..255]`, applies a 3x3
open/close morphology, finds contours, takes the largest contour (minimum area
20 px), and computes the centroid from image moments. Horizontal bearing is
computed with the pinhole model using the camera FOV (0.84 rad) and the frame
width (160 px). The camera is mounted 0.03 m forward of the robot origin in
`E-puck.proto`; the Supervisor observer computes ground-truth bearing from the
camera position. `phase3_color_detection` logs the detection geometry; the
Supervisor observer `phase3_observer` logs ground-truth target pose and true
bearing, which the controller never receives.

### Data
`analysis/run_phase3_grid.py` ran 30 target-present cases (6 ranges x 5
bearings) and 2 target-absent negative cases (behind, out of view). One result
row per case is in `docs/data/phase3_grid_summary.csv`; per-case raw logs are
`docs/data/phase3_detection_<case>.csv` and `docs/data/phase3_observer_<case>.csv`.
Grid plot: `docs/figures/phase3_detection_grid.png`. Overlay example:
`docs/figures/phase3_overlay_example.png`.

An earlier grid included a 1.20 m range. Those targets were outside the 2 m
x 2 m arena (x = 1.13 to 1.20 m, behind the wall), so the zero detections at
1.20 m were confounded by wall occlusion and the case was removed. The arena
boundary is at 1.0 m; the detector was characterized inside it to 0.90 m.

### Results
| Range (m) | Detection rate across 5 bearings | Mean area (px) | Mean absolute bearing error (deg) | Clipped cells |
|---|---|---|---|---|
| 0.15 | 1.00 | 3447 to 8251 | not scored (all cells clipped) | 5/5 |
| 0.25 | 1.00 | 1510 to 2698 | 0.06 to 0.96 | 2/5 |
| 0.35 | 1.00 | 850 to 1218 | 0.15 to 0.59 | 2/5 |
| 0.50 | 1.00 | 482 to 545 | 0.25 to 0.37 | 2/5 |
| 0.70 | 1.00 | 233 to 303 | 0.19 to 0.35 | 2/5 |
| 0.90 | 1.00 | 135 to 176 | 0.16 to 0.28 | 0/5 |

The two target-absent cases had 0/20 detections each (0/40 frames, no false
positives). Mean processing time was 0.78 to 2.04 ms per frame, max 17.1 ms.

At 0.15 m the sphere fills or crosses the image border at every bearing
(`clipped_frames = 20` per cell), so the centroid is biased and no bearing error
is scored there. At 0.25 to 0.70 m the +/-20 deg cells are clipped at the
image edge (the target projects outside the 24.05 deg half-FOV from the camera
position) and are also excluded from the bearing-error average; detection rate
still counts a partial blob. Unclipped cells give bearing error 0.06 to 0.96
deg.

### Issues and Resolutions
| Issue | Cause | Resolution |
|---|---|---|
| 1.20 m case had zero detections | Target placed outside the 2 m x 2 m arena, behind the wall | Remove 1.20 m from the grid; report the tested range 0.15 to 0.90 m inside the arena |
| 0.15 m and +/-20 deg cells clipped | Projected sphere crosses the image border at close range | Count `clipped_frames`, exclude clipped frames from bearing-error average, and report the clipping explicitly |
| Bearing sign and offset | Webots +y is robot left, image right is +x; camera is 0.03 m forward of origin | Bearing = atan2(cx - width/2, f_px); observer computes ground truth from camera position |
| Phase 3 processing max | Max over all cells is 17.1 ms, not 3.06 ms | Report the measured range 0.78 to 2.04 ms mean, 17.1 ms max |

### Known Limitations
1. Only one target color, one lighting setup, and two negative cases were
   tested. Other backgrounds or distractors were not tested.
2. The operating range inside the arena was tested up to 0.90 m only; the
   detector was not characterized beyond that.
3. The HSV thresholds were chosen from a rendered frame; the commit history
   records no retuning after the grid results.

## Phase 4: Visual Servoing Control

### Objective
Turn the robot to null the camera bearing error with a proportional loop first,
then PD and PID, and measure step-response metrics from independent ground
truth.

### Approach
`controllers/phase4_visual_servoing/phase4_visual_servoing.py` detects the green target with the
Phase 3 detector, converts the centroid to a bearing error (right-positive),
and computes `u = Kp*e + Kd*de/dt + Ki*integral(e)`. The command is limited
to +/-5.0 rad/s and applied as `left = u`, `right = -u` (pivot). The controller
only sees camera detections; a Supervisor observer logs true robot-relative
bearing from the camera position and range. A 3-step startup delay lets the
sensors settle. In all nine runs the command stayed below the +/-5.0 rad/s
limit (saturation fraction 0.0).

### Step-response grid (EXP-07)
Target fixed at (0.5, -0.15) m, initial true bearing 0.3089 rad (17.7 deg) to
the right; 4.0 s per run; 16 ms timestep; one isolated world per configuration.
Metrics: rise time = first time |e| <= 10% of |e0|; settling time = last time
|e| > 2% of |e0| (4.0 s means not settled within the run); overshoot relative
to e0; steady-state = mean |e| over the last 0.8 s. Full table:
`docs/data/phase4_grid_summary.csv`. Figures:
`docs/figures/phase4_step_response.png`, `docs/figures/phase4_control_summary.png`.

| Configuration | Rise (s) | Settling (s) | Overshoot (%) | Steady-state (deg) |
|---|---|---|---|---|
| P Kp=1 | 3.296 | not settled (>4.0) | 0 | 1.472 |
| P Kp=2 | 1.664 | 3.440 | 0 | 0.342 |
| P Kp=4 | 0.848 | 1.728 | 0 | 0.263 |
| P Kp=8 | 0.448 | 0.880 | 0 | 0.263 |
| PD Kp=4 Kd=0.1 | 0.912 | 1.856 | 0 | 0.263 |
| PD Kp=4 Kd=0.2 | 0.976 | 2.000 | 0 | 0.265 |
| PD Kp=4 Kd=0.4 | 1.104 | 2.288 | 0 | 0.267 |
| PID Kp=4 Kd=0.2 Ki=1 | 0.768 | not settled (>4.0) | 6.10 | 0.717 |
| PID Kp=4 Kd=0.2 Ki=3 | 0.608 | 3.424 | 15.14 | 0.250 |

Observations:
1. Higher Kp reduces settling time without overshoot in the tested range;
   P Kp=8 was fastest in the grid.
2. Adding positive derivative gain slowed the response instead of damping it
   (rise 0.848 to 1.104 s; settling 1.728 to 2.288 s). With no overshoot to
   damp, the derivative term acts as braking during the ramp. The earlier
   explanation that this is centroid quantization noise was not measured.
3. Integral action: Ki=1 made steady-state error worse (0.717 deg vs 0.263 deg
   for P Kp=4) with 6.1% overshoot; Ki=3 improved it slightly to 0.250 deg but
   added 15.14% overshoot and slowed final settling. The integral term is not
   justified for this loop.
4. The residual ~0.26 deg steady-state error at Kp=4/8 is consistent with the
   detector bearing residual (0.28 to 0.30 deg static control in Phase 5).

### Moving-target test (EXP-08)
`worlds/phase4_moving.wbt` moves the target as y = 0.15 sin(2*pi*0.25*t) with
x = 0.5 m; the target starts at y=0 and the observer updates it each step. The
P Kp=4 controller tracked for 8.0 s (500 steps, 16 ms) with 100% detection
rate. Against Supervisor ground truth, the true bearing error was 5.90 deg RMSE
(mean 5.25 deg, max 9.14 deg); the camera measurement residual was 0.42 deg
RMSE. The tracking lag is consistent with a 0.25 Hz target and a proportional
loop without velocity feedforward. Data:
`docs/data/phase4_moving_summary.csv`,
`docs/data/phase4_moving_observer_p_kp4.csv`,
`docs/data/phase4_controller_moving_p_kp4.csv`;
figure: `docs/figures/phase4_moving_target.png`.

### Issues and Resolutions
| Issue | Cause | Resolution |
|---|---|---|
| Grid runs showed no motion while the pilot worked | Observer true bearing was absolute world bearing, not robot-relative, so metrics did not reflect sensor feedback | Compute the angle from the robot heading to the target and wrap to [-pi, pi] |
| Duplicate last column in the controller CSV | Leftover debug column with the same value as `detected` | Removed the duplicate column and reran the grid |
| Observer bearing offset | Observer measured from robot origin, camera is 0.03 m forward | Compute ground truth from the camera position and rerun |
| Moving-target step 0 mismatch | World initialized the target at y=-0.15, observer teleported it to y=0 on step 0 | Start the target at y=0 and rerun |

### Known Limitations
1. The controller controls bearing only. It does not drive forward to hold a
   target range, so range stays open-loop.
2. Derivative and integral gains were tested on one step condition, not tuned
   across multiple step sizes.
3. The moving-target test used one frequency and amplitude.

## Phase 5: Sensor Fusion and Camera-Dropout Ablation

### Objective
Answer the research question: during short camera dropouts, does gyro-aided
bearing prediction reduce target-tracking error compared with holding the last
camera bearing?

### Approach
`controllers/phase5_sensor_fusion/phase5_sensor_fusion.py` runs a P Kp=4 pivot loop on the bearing
estimate. The camera detection is discarded during a scheduled dropout window
(step 250 onward for 13, 31, or 63 steps = 0.208, 0.496, or 1.008 s; this
simulates a dropped camera stream, not an occluded target). Two strategies are
compared on identical starts, target motion, and dropout schedule:
- `hold`: the last measured camera bearing is held constant during dropout.
- `kf`: a 1-D Kalman filter predicts `estimate = estimate + omega_gyro*dt`
  (right-positive bearing; CCW yaw moves the target image right) and applies
  the Kalman update only when a camera frame is accepted. During the dropout
  the filter therefore runs prediction only; the R/Q values only affect the
  pre-dropout estimate and the first post-dropout update.

R and Q are fixed tuning constants: R = 2.47e-5 (~(0.285 deg)^2) and
Q = 1.96e-6 (~(0.08 deg/step)^2), chosen from an earlier residual scale and
not re-estimated after the off-by-one calibration fix. During a dropout the
filter runs prediction only, so R/Q do not affect the dropout estimate; they
affect the pre-dropout estimate and the first post-dropout update. The
controller never receives Supervisor ground truth.

### Primary protocol (EXP-09)
24 runs = 2 modes x 3 dropout durations (0.208, 0.496, 1.008 s) x 2
moving-target profiles (y = 0.15 sin(2*pi*f*t), f = 0.25 and 0.50 Hz) x 2
repeats; 600 steps (9.6 s) each at 16 ms; dropout starts at step 250 (4.016 s).
Repeats are exact (effective n = 1 per cell; the two repeats are identical by
determinism and are not independent samples). Metrics: bearing RMSE during the
dropout window, max absolute error, whole-run RMSE, and reacquisition time
after the stream returns.

### Result (EXP-09): gyro-aided prediction did NOT reduce error
`docs/data/phase5_ablation_summary.csv`, `docs/figures/phase5_dropout_ablation.png`,
`docs/figures/phase5_dropout_trace.png`.

| Profile | Dropout | Hold RMSE (deg) | KF RMSE (deg) | Hold max (deg) | KF max (deg) |
|---|---|---|---|---|---|
| 0.25 Hz | 0.208 s | 0.844 | 4.790 | 1.298 | 7.087 |
| 0.25 Hz | 0.496 s | 1.395 | 8.889 | 1.802 | 13.733 |
| 0.25 Hz | 1.008 s | 1.744 | 13.753 | 4.622 | 18.710 |
| 0.50 Hz | 0.208 s | 4.097 | 9.738 | 6.091 | 13.972 |
| 0.50 Hz | 0.496 s | 5.782 | 15.491 | 7.288 | 20.541 |
| 0.50 Hz | 1.008 s | 9.904 | 15.203 | 26.281 | 20.541 |

The gyro-aided filter increased bearing RMSE in all six condition cells (1.5x
to 7.9x). Whole-run RMSE was also worse for the filter (e.g. 0.42 vs 1.39 deg
for 0.208 s at 0.25 Hz). Reacquisition to within 2 deg after dropout was 0.0 s
for hold and 0.016 to 0.096 s for KF.

A matched-start control (`analysis/run_phase5_matched.py`,
`docs/data/phase5_matched_summary.csv`, 24 runs) sets the pre-dropout estimate
to the last camera measurement for both modes, then propagates the gyro during
dropout. KF gave 3.53 to 12.98 deg versus hold 0.84 to 9.90 deg, still worse
in all six cells (0.25 Hz / 0.496 s: 7.649 vs 1.395 deg). Pre-dropout RMSE was
identical between modes, so pre-dropout filter lag is not the cause.

A separated exploratory static-target control (`analysis/run_phase5_static_control.py`,
`docs/data/phase5_ablation_static_summary.csv`, `docs/figures/phase5_static_control.png`)
gave 0.303 deg RMSE for hold and 0.304 deg for KF at all three durations.

### Frozen multi-phase sweep
The primary grid drops the camera at step 250 (4.016 s), a zero crossing of both
target sinusoids, so every primary cell shares one target phase.
`analysis/run_phase5_phase_sweep.py` runs 8 phase offsets (0 to 315 deg in
45 deg steps) x 2 profiles x 3 dropout durations x 2 modes, one deterministic
run per cell (96 runs), paired hold/KF at identical phase/profile/duration, so
n = 8 phases per mode/profile/duration cell. All 96 runs completed; one run
hit an infrastructure timeout and was rerun with the same arguments.
Results are in `docs/data/phase5_phase_sweep_summary.csv` and
`docs/figures/phase5_phase_sweep.png`. The filter was better in 20/48 paired
phase cells; by phase across both profiles and all durations it was better in
6/6 cells at pi/2 and 3pi/2 and 0/6 at 0 and pi. Mean RMSE: 0.25 Hz / 0.208 s
hold 1.52 vs KF 3.13 deg; 0.25 Hz / 0.496 s 4.03 vs 6.07; 0.25 Hz / 1.008 s
10.03 vs 10.83; 0.5 Hz / 0.208 s 4.52 vs 6.37; 0.5 Hz / 0.496 s 12.04 vs
11.81; 0.5 Hz / 1.008 s 26.61 vs 18.33. The earlier 16-run exploratory sweep
is superseded by this frozen grid.

### Why the hypothesis failed at the tested phase
1. The prediction models only rotation of the robot, not the target's own
   angular motion. During the dropout the target keeps moving along the
   sinusoid while the controller acts on the estimated bearing.
2. The predictor is inside a closed loop. When the gyro term moves the estimate
   toward zero, the controller reduces its turn command, the robot stops
   following the moving target, and the true error grows (visible in
   `docs/figures/phase5_dropout_trace.png`).
3. At this phase, the hold baseline keeps turning in the same direction
   as the target's peak velocity; the KF cancels that turn. The frozen multi-phase sweep
   shows this is phase-dependent, not a general property of the filter.

### Issues and Resolutions
| Issue | Cause | Resolution |
|---|---|---|
| R/Q provenance mismatch | Initial R/Q values did not match the measured static residual or gyro residual | Set R=2.47e-5, Q=1.96e-6 from the residual scale and rerun the grid; they remain fixed tuning constants |
| Static-target control had no runner | The 12 static runs were produced ad hoc | Add `analysis/run_phase5_static_control.py` and rerun |
| Primary grid at one target phase | Dropout start fixed at step 250, a zero crossing | Report as a limitation and add a frozen 8-phase sweep; the primary phase-0 result is phase-specific |
| Gyro prediction sign | Bearing is right-positive while gyro z is CCW-positive; a wrong sign was tried during development | Verified the sign with the tracked trace and kept `estimate + omega*dt`; the failed sign check was not committed as raw data |

### Known Limitations
1. The primary result is for one dropout start phase (4.016 s) with a sinusoidal
   target. The frozen multi-phase sweep (96 runs, n = 8 phases per cell) shows
   the sign of the effect depends on phase: better at pi/2 and 3pi/2, worse at
   0 and pi.
2. The camera dropout is a software discard of frames; physical occlusion was
   not simulated.
3. Repeats are bit-identical, so effective n = 1 per cell; the numbers are
   descriptive for this fixed grid, not population estimates.
4. The 1-D filter uses only the gyro yaw rate; a target-velocity state or a
   visual-inertial estimator was not tested.
