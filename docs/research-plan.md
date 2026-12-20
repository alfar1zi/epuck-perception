# Research Plan and Operating Envelope

This document records the research question, operating envelope, primary
metric, guardrails, and success thresholds used for the study. The original
text was committed at 9c0e2be (Phase 1) and described a held-out split that was
not actually implemented; this revision (after the audit) matches the protocol
that was run. The Phase 5 grid parameters are in
`analysis/run_phase5_ablation.py`. There is no separate pre-run freeze commit,
so the protocol should be read as the analysis definition, not a
pre-registration.

## Research question

**Primary question (Phase 5):** When the camera loses the green target for a
short interval (0.2 s to 1.0 s), how much does gyroscope-aided prediction
reduce the bearing tracking error compared with using the last camera bearing
alone?

The question is falsifiable: the null hypothesis is that gyro prediction does
not reduce bearing RMSE during camera dropout. A negative result is a valid
answer and will be reported.

## Engineering decision informed

Whether the controller should fuse the gyroscope with the camera bearing or
keep a simpler camera-only loop when the target is temporarily out of view.
The result determines whether Phase 5 complexity is justified for this platform.

## Operating envelope

| Item | Value |
|---|---|
| Simulator | Webots R2025a, e-puck built-in model |
| Physics timestep | 16 ms (`basicTimeStep 16`) for all main experiments |
| Physics threads | 1 (`optimalThreadCount 1`) |
| Random seed | 1 (`WorldInfo.randomSeed 1`) |
| Arena | RectangleArena, 2 m x 2 m, default walls |
| Camera | 160 x 120 pixels, field of view 0.84 rad (48.13 deg) |
| Target | Green sphere, radius 0.04 m, HSV [45..85, 90..255, 60..255] |
| Wheel speed range | 0 to 5.0 rad/s (below the 6.28 rad/s v1 motor limit) |
| Timestep exclusions | Pivot turn angle varies with timestep (EXP-01); comparisons across timesteps are not made |
| Scenario exclusions | No ROS2, no hardware, no moving target until Phase 4 defines one |

## Primary metric and guardrails

- **Phase 1 primary metric:** stuck-episode count out of 10 with the fixed
  successful-rule (wall contact episode >= 2.0 s, contact fraction >= 0.25, or
  path < 0.25 m). Guardrails: no wall contact preferred, path > 0.25 m.
- **Phase 2 primary metric:** frame shape and channel order verified against a
  known green target; capture processing time in ms.
- **Phase 3 primary metric:** detection rate across distance and bearing grid;
  guardrails: false positive rate on empty frames, centroid error in pixels.
- **Phase 4 primary metric:** step-response settling time and overshoot for
  P, PD, and PID, with steady-state bearing error. Guardrail: wheel saturation.
- **Phase 5 primary metric:** bearing RMSE against Supervisor ground truth
  during camera dropouts, paired across identical starts and target motion.
  Guardrail: reacquisition time after the dropout ends.

## Thresholds and rationale

- A 2.0 s wall contact episode is long enough to be visible as a stuck attempt
  (the stateful turn itself lasts 0.8 s at 16 ms).
- A wall-contact fraction of 0.25 over 60 s is a quarter of the run; below
  that the robot is making progress.
- A 0.25 m path is more than twice the robot diameter (0.07 m), so shorter
  paths indicate no useful motion.
- Phase 5 improvement threshold: at least 20 percent lower bearing RMSE during
  the dropout, with all paired episodes counted. Exploratory sweep values are
  labeled exploratory.

## Splits and evidence discipline

- Development cases: the five fixed start poses in EXP-03 and the static target
  grid in Phase 3.
- Phase 5 grid: 2 modes x 3 dropout durations x 2 target profiles x 2 repeats
  at one dropout start phase (step 250). It is not a held-out split with new
  start poses; the robot starts at the origin as in Phases 3 and 4. A matched-start
  control (24 runs) and an exploratory phase sweep (16 runs) were run after
  the grid and are labeled as controls/exploratory.
- Independence unit: one episode (one run of one scenario). Repeats are exact
  in this deterministic setup, so effective n = 1 per condition cell; repeats
  are reported but are not independent samples.
- All failures, timeouts, and contact episodes are counted; no failed run is
  dropped silently. Exit codes are in the summary CSVs for Phases 1 corner,
  3, 4, 5 moving, and 5 static; the pivot and approach summaries are generated
  by `analysis/run_phase1_calibration.py`, which reports exit codes to stdout.

## Status labels

- **planned:** not run yet.
- **observed:** measured in at least one run.
- **repeatable:** rerun within declared tolerance (exact equality for this
  deterministic single-thread setup at 16 ms).
- **independently reproduced:** not yet claimed; needs an external rerun.
