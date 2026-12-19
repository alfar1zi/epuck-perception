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
| 8 ms | 45 | -72.6 | -201.5 | -70.9 | 215.3 |
| 16 ms | 45 | -162.8 | -226.1 | -159.2 | 215.3 |
| 32 ms | 45 | -85.2 | -59.1 | -78.7 | 214.9 |
| 64 ms | 45 | -56.4 | -19.6 | -56.7 | 213.4 |

The gyroscope yaw axis is z. Raw gyro values are converted with the E-puck.proto lookup table endpoint (13.315805 rad/s maps to 100000 counts).

A second calibration at 16 ms with a 25-step pivot produced -86.8 deg at stop (about -87 deg after settling), which is the working 90-degree turn duration for this project.

### Calibration Data: Proximity Threshold (EXP-02)
With the robot driving straight at 5.0 rad/s from x = -0.5 m toward the +x wall at 16 ms, first wall contact occurred at step 922 (14.768 s). The raw sensor trace is `docs/data/phase1_approach_sensor_dt16_s5.csv`, the summary is `docs/data/phase1_approach_summary.csv`, and the plot is `docs/figures/phase1_threshold_calibration.png`.

| Threshold | First crossing step | Lead time before first contact |
|---|---|---|
| 100 | 899 | 0.368 s |
| 120 | 903 | 0.304 s |
| 150 | 907 | 0.240 s (15 steps) |
| 200 | 911 | 0.176 s |

The baseline noise floor stayed below about 120 before the approach; the contact plateau was about 1460-1480. Threshold 150 gives 15 steps of warning, which is enough for the controller to commit to a turn.

### Implementation Detail: Stateful Turning as a Finite State Machine
The first version decided the turn direction again at every simulation step, with no memory of earlier steps. The robot started to turn, and as soon as the sensor value dropped below the threshold after only a small rotation, it resumed forward motion. The result was repeated grazing along the wall, and in corners the robot could not escape.

The fix was to add explicit state (`turning`, `turn_counter`). The controller is now a two-state finite state machine:

| State | Action | Transition |
|---|---|---|
| CRUISE | Drive straight at +5.0, +5.0 | If either sensor exceeds 150: choose the pivot direction, load `turn_counter = TURN_DURATION`, go to TURN |
| TURN | Pivot at +5.0, -5.0 (or the reverse) | Decrement `turn_counter` each step; when it reaches 0, go to CRUISE |

The pivot direction is chosen by comparing the two sensor values: the robot turns away from the side with the higher reading.

### Corner Evaluation (EXP-03, EXP-04)
Success rule, fixed before the runs: an episode is stuck if any wall-contact episode lasts at least 2.0 s, or the wall-contact fraction is at least 0.25, or the path length is below 0.25 m. Runs: 5 start poses x 2 repeats x 2 controllers = 20 episodes, 60 s simulation each, 16 ms timestep. A pilot sweep of the stateful turn duration on two poses (25, 40, 50, 60 steps) found 25 and 40 steps still caused contact; 50 steps was the shortest duration that cleared both poses.

| Controller | Turn duration | Stuck episodes | Mean wall-contact fraction | Mean path |
|---|---|---|---|---|
| stateful FSM | 50 steps | 0 / 10 | 0.000 | 5.6 m |
| stateless reaction | decision every step | 8 / 10 | 0.161 | 1.7 m |

The stateful controller escaped all ten episodes. The stateless controller escaped the corner-start episode but failed the other four poses. Full per-episode numbers are in `docs/data/phase1_corner_summary.csv`; plots are `docs/figures/phase1_corner_results.png` and `docs/figures/phase1_corner_trajectories.png`.

### Issues and Resolutions

| Issue | Cause | Resolution |
|---|---|---|
| `NameError` for `turn_left_speed` and `turn_right_speed` | The speed variables were used in the execution branch but never assigned in the detection branch | Assign the speed variables inside the detection branch and use them once in the execution branch |
| `NameError` for `false` | Python boolean literals are case sensitive (`True` and `False`), so `false` was read as an undefined variable | Corrected the capitalization |
| Robot drove in reverse when no obstacle was present | Negative velocities from an earlier reverse-motion test were left in the default branch | Restored forward velocities in the default branch |
| PositionSensor `getPosition` AttributeError | The Webots Python API uses `getValue()` for PositionSensor | Replaced with `getValue()` |

### Result
The robot drives forward, pivots away from a detected wall, and returns to forward motion. The pivot rate and turn duration are measured, the proximity threshold is calibrated at the final speed, and the stateful turn order cleared 10 of 10 corner-grid episodes at 16 ms.

### Known Limitations and Future Work
1. **Turning is time-based at a fixed timestep, not angle-based.** The measured yaw for a 45-step pivot depends strongly on `basicTimeStep` (162.8 deg at 16 ms, 85.2 deg at 32 ms, 56.4 deg at 64 ms), while the wheel encoder rate stays near 215 deg/s. This is a simulation contact-integration limitation and is why all experiments in this project declare `basicTimeStep = 16 ms` in the operating envelope. The timer will be replaced by gyroscope heading feedback in Phase 5.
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
A pixel check on the saved RGB image found 818 green pixels with bounding box
x 63..95, y 38..69; the target is centered near x = 79 (image center is 80),
consistent with the target at 0.45 m in front of the robot.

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
width (160 px). `phase3_color_detection` logs the detection geometry; the
Supervisor observer `phase3_observer` logs ground-truth target pose and true
bearing, which the controller never receives.

### Data
`analysis/run_phase3_grid.py` ran 35 target-present cases (7 ranges x 5
bearings) and 2 target-absent negative cases (behind, out of view). One result
row per case is in `docs/data/phase3_grid_summary.csv`; per-case raw logs are
`docs/data/phase3_detection_<case>.csv` and `docs/data/phase3_observer_<case>.csv`.
Grid plot: `docs/figures/phase3_detection_grid.png`. Overlay example:
`docs/figures/phase3_overlay_example.png`.

### Results
| Range (m) | Detection rate across 5 bearings | Mean area (px) | Mean absolute bearing error (deg) |
|---|---|---|---|
| 0.15 | 1.00 | 3447 to 8251 | 0.23 to 3.75 |
| 0.25 | 1.00 | 1510 to 2698 | 0.46 to 2.32 |
| 0.35 | 1.00 | 850 to 1218 | 0.09 to 1.52 |
| 0.50 | 1.00 | 482 to 545 | 0.32 to 1.01 |
| 0.70 | 1.00 | 233 to 304 | 0.26 to 1.26 |
| 0.90 | 1.00 | 135 to 176 | 0.18 to 0.94 |
| 1.20 | 0.00 | 0 | no detection |

The two target-absent cases had 0/20 detections (no false positives). Mean
processing time was 0.57 to 1.48 ms per frame, max 3.06 ms.

The 1.20 m failure is expected geometrically: the sphere should project to
about 2.4 px diameter and less than 10 px area, below the 20 px minimum
contour area. At 0.90 m the sphere still covered 135 to 176 px.

### Issues and Resolutions
| Issue | Cause | Resolution |
|---|---|---|
| No detections at 1.20 m | Projected area falls below the minimum contour area | Report the operating range as 0.15 to 0.90 m; do not change the threshold after seeing the grid |
| Bearing sign | Webots +y is robot left, image right is +x | Bearing is computed as atan2(cx - width/2, f_px) and compared with Supervisor ground truth defined as right-positive |

### Known Limitations
1. Only one target color, one lighting setup, and two negative cases were
   tested. Other backgrounds or distractors were not tested.
2. Centroid error includes the perspective effect of the sphere silhouette;
   the mean absolute bearing error at close range (up to 3.75 deg at 0.15 m)
   is consistent with a finite-size sphere rather than a point.
3. The HSV thresholds were chosen from the rendered frame before the grid and
   were not retuned after seeing the grid results.


## Phase 4: Visual Servoing Control

### Objective
Turn the robot to null the camera bearing error with a proportional loop first,
then PD and PID, and measure step-response metrics from independent ground
truth.

### Approach
`controllers/phase4_visual_servoing.py` detects the green target with the
Phase 3 detector, converts the centroid to a bearing error (right-positive),
and computes `u = Kp*e + Kd*de/dt + Ki*integral(e)`. The command is saturated
at +/-5.0 rad/s and applied as `left = u`, `right = -u` (pivot). The controller
only sees camera detections; a Supervisor observer logs true robot-relative
bearing and range. A 3-step startup delay lets the sensors settle.

### Step-response grid (EXP-07)
Target fixed at (0.5, -0.15) m, initial true bearing 0.2915 rad (16.7 deg) to
the right; 4.0 s per run; 16 ms timestep; one isolated world per configuration.
Metrics: rise time = first time |e| <= 10% of |e0|; settling time = last time
|e| > 2% of |e0|; overshoot relative to e0; steady-state = mean |e| over the
last 0.8 s. Full table: `docs/data/phase4_grid_summary.csv`. Figures:
`docs/figures/phase4_step_response.png`, `docs/figures/phase4_control_summary.png`.

| Configuration | Rise (s) | Settling (s) | Overshoot (%) | Steady-state (deg) |
|---|---|---|---|---|
| P Kp=1 | 3.296 | not settled (>4.0) | 0 | 1.387 |
| P Kp=2 | 1.664 | 3.424 | 0 | 0.322 |
| P Kp=4 | 0.848 | 1.728 | 0 | 0.248 |
| P Kp=8 | 0.448 | 0.864 | 0 | 0.248 |
| PD Kp=4 Kd=0.1 | 0.912 | 1.856 | 0 | 0.248 |
| PD Kp=4 Kd=0.2 | 0.976 | 2.000 | 0 | 0.249 |
| PID Kp=4 Kd=0.2 Ki=1 | 0.768 | not settled (>4.0) | 6.10 | 0.676 |
| PID Kp=4 Kd=0.2 Ki=3 | 0.608 | 3.424 | 15.13 | 0.236 |

Observations:
1. Higher Kp reduces settling time without overshoot in this saturated pivot
   loop; P Kp=8 was fastest in the grid.
2. Adding derivative gain with positive Kd slowed the response instead of
   damping it, because the discrete derivative over 16 ms amplifies the
   small centroid quantization noise and partly cancels the proportional term
   during the initial ramp. This was not expected from the hypothesis.
3. Integral action reduced the small steady-state offset but introduced
   overshoot and slower final settling; Kp=4 alone already reaches about
   0.25 deg mean error, so the integral term is not justified for this loop.
4. The residual ~0.25 deg steady-state error at Kp=4/8 is consistent with the
   detector's centroid/bearing quantization (0.2 to 1 deg per frame) rather
   than a proportional-loop limit.

### Moving-target test (EXP-08)
`worlds/phase4_moving.wbt` moves the target as y = 0.15 sin(2*pi*0.25*t) with
x = 0.5 m; the P Kp=4 controller tracked for 8.0 s (500 steps, 16 ms) with
100% detection rate. Bearing RMSE against Supervisor ground truth was 5.55 deg
(mean 4.94 deg, max 8.60 deg). The tracking lag is consistent with a 0.25 Hz
target and a proportional loop without velocity feedforward. Data:
`docs/data/phase4_moving_observer_p_kp4.csv`,
`docs/data/phase4_controller_moving_p_kp4.csv`;
figure: `docs/figures/phase4_moving_target.png`.

### Issues and Resolutions
| Issue | Cause | Resolution |
|---|---|---|
| Grid runs showed no motion while the pilot worked | Observer true bearing was absolute world bearing, not robot-relative, so metrics did not reflect sensor feedback | Compute the angle from the robot heading to the target and wrap to [-pi, pi] |
| Duplicate last column in the controller CSV | Leftover debug column with the same value as `detected` | Removed the duplicate column and reran the grid |

### Known Limitations
1. The controller controls bearing only. It does not drive forward to hold a
   target range, so range stays open-loop.
2. Derivative and integral gains were tested on one step and one moving-target
   condition, not tuned across multiple step sizes.
3. The moving-target test used one frequency and amplitude.


## Phase 5: Sensor Fusion and Camera-Dropout Ablation

### Objective
Answer the research question: during short camera dropouts, does gyro-aided
bearing prediction reduce target-tracking error compared with holding the last
camera bearing?

### Approach
`controllers/phase5_sensor_fusion.py` runs a P Kp=4 pivot loop on the bearing
estimate. The camera detection is discarded during a scheduled dropout window
(step 250 onward for 0.2, 0.5, or 1.0 s; this simulates a dropped camera
stream, not an occluded target). Two strategies are compared on identical
starts, target motion, and dropout schedule:
- `hold`: the last measured camera bearing is held constant during dropout.
- `kf`: a 1-D Kalman filter predicts `estimate = estimate + omega_gyro*dt`
  (right-positive bearing; CCW yaw moves the target image right) and updates
  with the camera bearing when a frame is available.

Noise parameters were estimated before the dropout runs from earlier data:
R = (8e-5 rad)^2 from the static settled camera residual; Q = (1.8e-4 rad per
step)^2 from the gyro/ground-truth pivot residual (EXP-01). The controller
never receives Supervisor ground truth.

### Frozen protocol (EXP-09)
24 runs = 2 modes x 3 dropout durations (0.2, 0.5, 1.0 s) x 2 moving-target
profiles (y = 0.15 sin(2*pi*f*t), f = 0.25 and 0.50 Hz) x 2 repeats; 600 steps
(9.6 s) each at 16 ms; dropout starts at step 250 (4.0 s). Repeats are exact.
Metrics: bearing RMSE during the dropout window, max absolute error, whole-run
RMSE, and reacquisition time after the stream returns.

### Result (EXP-09): gyro-aided prediction did NOT reduce error
`docs/data/phase5_ablation_summary.csv`, `docs/figures/phase5_dropout_ablation.png`,
`docs/figures/phase5_dropout_trace.png`.

| Profile | Dropout | Hold RMSE (deg) | KF RMSE (deg) | Hold max (deg) | KF max (deg) |
|---|---|---|---|---|---|
| 0.25 Hz | 0.2 s | 0.430 | 3.146 | 0.777 | 5.228 |
| 0.25 Hz | 0.5 s | 0.918 | 7.128 | 1.257 | 11.631 |
| 0.25 Hz | 1.0 s | 1.628 | 11.784 | 4.785 | 16.424 |
| 0.50 Hz | 0.2 s | 3.385 | 6.605 | 5.224 | 10.451 |
| 0.50 Hz | 0.5 s | 4.971 | 12.138 | 6.368 | 16.811 |
| 0.50 Hz | 1.0 s | 9.418 | 11.947 | 25.246 | 16.811 |

The gyro-aided filter increased bearing RMSE in every condition (about 1.3x
to 7.3x). Whole-run RMSE was also worse for the filter (e.g. 0.62 vs 3.84 deg
for 1.0 s at 0.25 Hz). Both strategies reacquired the measurement on the first
frame after dropout (0.0 s).

A separated exploratory check with a static target (`px5` static sweep, see
`docs/data/phase5_ablation_static_summary.csv`, `docs/figures/phase5_static_control.png`)
gave 0.285 deg RMSE for both strategies at all three durations: with the target
static and the loop already settled, the gyro angular rate is ~0, so prediction
adds nothing.

### Why the hypothesis failed
1. The prediction only models rotation of the robot, not the target's own
   angular motion. During the dropout the target keeps moving along the
   sinusoid while the controller acts on the estimated bearing.
2. The predictor is inside a closed loop. When the estimate moves toward zero
   from the gyro term, the controller reduces its turn command, the robot stops
   following the moving target, and the true error grows (visible in
   `phase5_dropout_trace.png`).
3. With Q and R estimated from a noise-free deterministic simulation, the
   filter's correction step is weak relative to the prediction. In this
   setup the camera-only hold was the stronger baseline.

### Issues and Resolutions
| Issue | Cause | Resolution |
|---|---|---|
| Initial grid showed no difference for a static target | With a settled static target, yaw rate is zero, so pure gyro prediction adds zero | Report as an exploratory control and keep it separate from the frozen moving-target grid |
| Sign of gyro prediction | Bearing is right-positive while gyro z is CCW-positive; adding the wrong sign caused a 97 deg error | Verified the sign with the tracked trace and kept `estimate + omega*dt`; the sign flip experiment is recorded as a failed check |

### Known Limitations
1. The result is for a moving target with sinusoidal bearing; a static target
   during a commanded slew (robot actually rotating at dropout start) was not
   in the frozen grid.
2. The camera dropout is a software discard of frames; physical occlusion was
   not simulated.
3. Only 2 repeats (bit-identical) and 2 motion profiles were tested; the
   numbers are descriptive for this fixed grid, not population estimates.

