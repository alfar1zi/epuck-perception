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
Replace the default demo controller with a custom Python controller that drives the robot forward, turns it, and reacts to obstacles using program logic instead of a pre-scripted path.

### Approach
The controller uses the native Webots Python API. Each wheel motor (`left wheel motor`, `right wheel motor`) is switched to velocity-control mode with `setPosition(float('inf'))` and then driven with `setVelocity()`. Wheel speeds are in rad/s.

Obstacle detection uses two of the e-puck infrared proximity sensors: `ps7` (front left) and `ps0` (front right). Higher readings mean a closer obstacle.

### Motion Model: Differential Drive Kinematics
With wheel angular velocities $\omega_L$ and $\omega_R$, wheel radius $r$, and axle length $L$, the robot's forward speed $v$ and rotation rate $\omega$ are:

$$v = \frac{r(\omega_R + \omega_L)}{2} \qquad \omega = \frac{r(\omega_R - \omega_L)}{L}$$

Parameters used: $r = 20.5$ mm and $L = 53$ mm. These are the values commonly given for the e-puck in Webots teaching material (some sources give $L = 52$ mm; the difference of about 2 percent is small compared with expected wheel slip in simulation).

What this predicts for the speeds used in this controller:

| Motion | Wheel speeds (rad/s) | Prediction |
|---|---|---|
| Straight, calibration run | +3.0, +3.0 | $v = 0.0615$ m/s |
| Straight, final controller | +5.0, +5.0 | $v = 0.1025$ m/s |
| Pivot in place | +5.0, -5.0 | $v = 0$, $\omega = 3.87$ rad/s (about 222 degrees per second) |

The angle turned in $N$ simulation steps of duration $\Delta t$ (the world's `basicTimeStep`) is $\theta = \omega N \Delta t$. Solving for the steps needed for a target angle gives $N = \theta / (\omega \Delta t)$. For example, a 90 degree pivot needs about 0.41 s and a 180 degree pivot about 0.81 s, whatever the step size.

### Calibration Data
Raw sensor values were printed to the console at every simulation step while the robot drove straight toward a wall at wheel speed 3.0.

| Condition | ps7 (left) | ps0 (right) |
|---|---|---|
| Far from wall (baseline noise) | about 55 to 80 | about 55 to 80 |
| Approaching wall | rises past 100 and continues upward | rises in parallel, lower magnitude |
| In contact with wall | plateau at about 1800 | plateau at about 370 |

The left and right plateau values differ strongly (about 1800 versus 370). This is consistent with the robot reaching the wall at a slight angle, but it was not verified (for example by logging the robot's orientation). Differences in sensor placement or in the simulated sensor response could also contribute.

From this data, the detection threshold was set to **150**. It is clearly above the baseline noise ceiling (about 80). In the recorded run, the readings reached the contact plateau about 15 simulation steps after first crossing 150.

The calibration run used wheel speed 3.0, while the final controller drives at 5.0. The distance covered per step scales with speed, so the margin shrinks in proportion: an estimate of about 15 x (3.0 / 5.0) = 9 steps at speed 5.0, assuming the same approach geometry. The threshold has not been recalibrated at speed 5.0.

### Implementation Detail: Stateful Turning as a Finite State Machine
The first version decided the turn direction again at every simulation step, with no memory of earlier steps. This produced unstable behavior. The robot started to turn, and as soon as the sensor value dropped below the threshold after only a small rotation, it resumed forward motion. The result was repeated grazing along the wall, and in corners the robot could not escape.

The fix was to add explicit state (`turning`, `turn_counter`). The controller is now a two-state finite state machine:

| State | Action | Transition |
|---|---|---|
| CRUISE | Drive straight at +5.0, +5.0 | If either sensor exceeds 150: choose the pivot direction, load `turn_counter = TURN_DURATION`, go to TURN |
| TURN | Pivot at +5.0, -5.0 (or the reverse) | Decrement `turn_counter` each step; when it reaches 0, go to CRUISE |

The pivot direction is chosen by comparing the two sensor values: the robot turns away from the side with the higher reading. Commitment to the turn (the timer) is what prevents the immediate return to forward motion described above.

### Issues and Resolutions

| Issue | Cause | Resolution |
|---|---|---|
| `NameError` for `turn_left_speed` and `turn_right_speed` | The speed variables were used in the execution branch but never assigned in the detection branch | Assign the speed variables inside the detection branch and use them once in the execution branch |
| `NameError` for `false` | Python boolean literals are case sensitive (`True` and `False`), so `false` was read as an undefined variable | Corrected the capitalization |
| Robot drove in reverse when no obstacle was present | Negative velocities from an earlier reverse-motion test were left in the default branch | Restored forward velocities in the default branch |

### Result
The robot drives forward, turns away from a detected wall, and returns to forward motion after the turn, controlled entirely by the Python controller.

### Known Limitations and Future Work
1. **Turning is time-based, not angle-based.** The controller only knows how long it has been turning, not how far it has rotated. `TURN_DURATION = 150` steps was chosen by trial. The kinematic model predicts that for any `basicTimeStep` above about 11 ms this is more than one full rotation ($\omega N \Delta t > 2\pi$), which is far more than needed to clear a wall. The real turn angle has not been measured yet.
2. **Corner behavior has not been tested systematically** with the final controller.
3. **The detection threshold was calibrated at a lower speed** than the one used in the final controller (see Calibration Data).
4. **No quantitative evaluation yet.** The result is described qualitatively.

**Planned work:**
- Measure the actual turn angle for a given `TURN_DURATION`, compare it with the prediction $\theta = \omega N \Delta t$, and use the difference to calibrate the effective axle length.
- Replace the timer with angle-based turning using gyroscope data in Phase 5 (integrating angular velocity gives a heading estimate).
- Add a quantitative evaluation: a fixed number of runs from different start positions, with a defined success criterion such as contact steps per run.

### References
- R. Siegwart, I. R. Nourbakhsh, D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed., MIT Press, 2011 (differential drive kinematics).
- V. Braitenberg, *Vehicles: Experiments in Synthetic Psychology*, MIT Press, 1984 (direct sensor-to-motor coupling; the controller here adds a timer-based state on top of this idea).

---

## Phase 2: Not yet started
