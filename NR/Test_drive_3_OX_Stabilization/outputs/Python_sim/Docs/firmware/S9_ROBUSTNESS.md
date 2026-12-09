# S9 — Robust acquisition, estimation and vision (simulation envelope and cube test plan)

Owner: Sensing developer. Consumers: Control (C10 final tests, C6 modes), the
whole team for the five live tests.

Roadmap: *"S9 — Robust acquisition/estimation/vision, Level 6. Depends on the
relevant S4–S8 tasks and the group scenarios. Evidence: illumination,
vibration, occlusion and degraded-data evidence that explains final control
behaviour."*

**Status: simulation envelope plus a test plan for the cube.**

- The real S9 evidence needs the cube: real lighting, real wheel vibration, the
  motors' magnetic field, the real camera latency. None of that exists yet.
- What exists is:
  - sweeps that run the **same** Sensing code over **hypothetical**
    degradations;
  - two fixes those sweeps found (below);
  - the plan for measuring the real values on the cube.
- No level and no live test is claimed.

## Files

| Path | Purpose |
|---|---|
| `Tests/firmware/sensing/test_robustness.cpp` | The sweeps (CTest `sensing.robustness`). They print the tables below and assert design properties. |
| `adcs_core/include/adcs/attitude_estimator.hpp` | Estimator robustness additions (below). |
| `Tests/firmware/sensing/test_attitude_estimator.cpp` | Unit test of those additions. |
| `Docs/firmware/S3_CALIBRATION_AND_ESTIMATION.md` | Starting configuration updated. |

Reproduce:

```
ctest --test-dir <build> -R sensing.robustness -V
```

## What the sweeps found and what was changed

1. **Estimator: vibration was gated selectively (fixed here).**
   - **Problem.** A horizontal 5 Hz, 2 m/s² shaking of the gimbal centre keeps
     |f| within the magnitude tolerance but swings the measured "up" by about
     11°. A sinusoid spends most of its time near its peaks. With
     σ_accel = 0.03 rad, the χ² gate locked onto one side, and the tilt walked
     to **9.4° while the output stayed Valid** (its own 1σ was 0.15–0.5°): an
     overconfident wrong estimate.
   - **Fix: accelerometer scatter.** The scatter of the measured gravity
     direction about its own running mean (time constant 1 s) is now added to
     the accelerometer noise. Vibration is then averaged, not gated.
     `accel_sigma_rad()` reports the value used, as a vibration indicator.
   - **Fix: rotation gate.** It now uses the body rate low-passed with a 0.1 s
     time constant. A zero-mean angular vibration no longer stops every
     accelerometer update. Before, with 0.2° at 50 Hz, the tilt went to 4.2°.
   - **Results.**
     - The 5 Hz case is now 0.13°.
     - A 15° tilt error is corrected in 3.3 s instead of 50 s.
     - The Level 2 results are unchanged within rounding (S3 document).
   - **Configuration.** Both additions are configuration values
     (`accel_scatter_time_constant_s`, `accel_rate_filter_time_constant_s`).
     Setting them to 0 gives the S3 behaviour.
2. **S8: two design flaws.** These were fixed in the S8 change itself, before
   its PR.
   - **State timeouts.** They counted from the capture instant, so a latency of
     0.3 s or more prevented acquisition entirely (0 % valid). They now count
     from the frame arrival.
   - **Correction jumps.** The target memory was anchored in the estimator's
     world frame. Estimator correction jumps, such as a magnetometer
     disturbance during an occlusion, leaked into the pointing: up to 2.4°. The
     memory now lives in a gyro-odometry frame.

## Simulation envelope

**Camera model:** the simulator camera (160×120, 100° horizontal field of view),
a dot of 3° radius, background 200 and dot 25 grey levels, noise σ 3.

**Sensor model:** the Level 2 MPU-6050/LIS3MDL datasheet profiles.

**All amplitudes are hypothetical.**

### A. Vision (S6 renderer → S7 detector)

Each case uses 100 frames with the dot at random positions, plus 50 frames
without it.

"Wrong" means a reported position more than 3 px (≈2.6°, more than the ±2°
hold tolerance) from the dot. "Centre" means dots within 15° of the boresight.

| Case | Detected | Max error px (centre) | Wrong | False+ | Main refusal |
|---|---|---|---|---|---|
| nominal | 100 % | 0.52 (0.13) | 0 | 0/50 | — |
| contrast 100 / 60 / 45 | 100 % | ≤ 0.54 (≤ 0.17) | 0 | 0 | — |
| contrast 35 / 25 | **0 %** | — | 0 | 0 | NotFound / LowContrast |
| dim light ×0.5 / ×0.3 (bg 100 / 60) | 100 % | ≤ 0.54 | 0 | 0 | — |
| dim light ×0.2 / ×0.15 (bg 40 / 30) | **0 %** | — | 0 | 0 | NotFound / LowContrast |
| over-exposed (bg 255, dot 60) | 100 % | 0.52 | 0 | 0 | — |
| noise σ 8 / 15 / 25 / 40 | 100 % | 0.52 / 0.55 / 0.63 / 0.78 | 0 | 0 | — |
| side-light gradient 0.3–1.5 levels/px | 100 % | ≤ 0.54 | 0 | 0 | — |
| vignetting 0.3 / 0.6 / 0.9 | 100 / 100 / 92 % | ≤ 0.60 | 0 | 0 | NotFound |
| dot radius 1° / 1.5° / 2° | 88 / 100 / 100 % | ≤ 0.37 | 0 | 0 | NotFound |
| dot radius 6° / 10° / 15° | 99 / 67 / 0 % | 1.84 / 2.02 (0.23 / 0.61) | 0 | 0 | NotFound (too large) |
| second dark dot, same size | 58 % | 0.46 | 0 | **50/50** | Ambiguous |
| second dark dot, 30 % larger | 46 % (**30 frames: the other dot**) | — | 0 | **50/50** | Ambiguous |

What this explains:

- **Contrast.** Detection needs background − dot ≥ 40 grey levels
  (`min_contrast`). Below that, frames are refused, never reported wrongly. For
  a black dot, the exposure must keep the background brighter than about 50
  grey levels.
- **Other degradations.** Noise up to σ 40, strong side light and strong
  vignetting do not produce wrong positions.
- **Off-centre bias.** Away from the centre, the 100° lens shifts the centroid
  of a big dot by up to 2 px (perspective). Near the centre it is about 0.25 px
  or less for 1.5–6° dots, which is where pointing matters.
- **Limitation: other dark round objects.**
  - With the real dot out of view, another dark dot **is** reported: the
    detector cannot tell them apart.
  - With both in view, similar dots are refused (Ambiguous). A clearly larger
    dot can be picked: 30 of 100 frames.
  - S8 then follows a consistent other dot after 3 frames.
  - **Test set-up requirement:** the poster dot must be the only dark round
    object in the camera's field of view.

### B. Magnetic disturbance (motors, currents)

The disturbance is added on body +Y: horizontal, across the field
(B = 45 µT, inclination 55°, horizontal part 25.8 µT). The cube is at rest and
the disturbance starts at 30 s.

| Disturbance | Heading shift at 90 s | atan(m / B_h) | Max tilt | Magnetometer gate |
|---|---|---|---|---|
| 0 µT | −0.03° | 0 | 0.03° | — |
| 1 µT | −2.16° | 2.22° | 0.09° | all accepted |
| 2 µT | −4.35° | 4.43° | 0.19° | all accepted |
| 5 µT | −11.31° (max 13.5°) | 10.96° | 0.48° | partly rejected |
| 10 µT, 20 µT step | −0.40° | 21°, 38° | 0.03° | χ² gate rejects every update afterwards (gyro-only heading) |
| 10 µT ramped over 30 s | **−25.4°** | 21° | 0.45° | all accepted |

What this explains:

- **Undetectable disturbance.** A disturbance across the field barely changes
  the magnitude or the dip, so those checks cannot see it.
- **Bias.** The heading follows it at about **2.2° per µT** (half-way in about
  4–6 s).
- **Steps versus ramps.** Only a large *step* is refused (χ² gate). A
  disturbance that grows slowly, like a motor speeding up, is followed.
- **Tilt.** It moves only through the filter's cross-covariance, at a few
  percent of the heading shift.
- **Pointing is not affected (S8).** The disturbance was switched on while the
  camera was covered (18–20 s, cube turning 10°):

  | Disturbance | Max pointing error while covered | After re-acquisition |
  |---|---|---|
  | 0 µT | 0.20° | 0.08° |
  | 2 µT | 0.23° | 0.10° |
  | 5 µT | 0.20° | 0.13° |
  | 10 µT | 0.20° | 0.08° |

  The S8 target memory uses gyro odometry, not the magnetometer heading.
- **Level 2 without the camera *is* affected.** The motor field at the
  magnetometer has to be measured on the cube (plan item 4).

### C. Vibration

The sensor model has **no anti-alias/DLPF filter**, so these results are
pessimistic.

**C1 — linear vibration** of the gimbal centre along world X:

| Frequency, amplitude | Max tilt | Accelerometer updates |
|---|---|---|
| 5 Hz: 0 / 0.5 / 2 / 5 m/s² | 0.04 / 0.06 / 0.13 / 0.15° | at 2 m/s² almost all accepted; at 5 m/s² 58 % rejected by the magnitude check |
| 50 Hz: 0 / 0.5 / 2 / 5 m/s² | 0.04 / 0.04 / 0.08 / 0.14° | similar (5 m/s²: 44 % magnitude-rejected) |
| 5 Hz, 2 m/s², **S3 estimator** | **9.38° while Valid** | 7240 rejected by the χ² gate |

**C2 — two-axis angular vibration ("coning") at 50 Hz.** The magnetometer is
withheld after 15 s, so the heading comes from the gyro alone.

| Amplitude | Heading drift change | Max tilt | Notes |
|---|---|---|---|
| 0.05° | 0.00 °/min | 0.21° | |
| 0.10° | 0.72 °/min | 0.35° | |
| 0.20° | 3.56 °/min | 0.64° | Output Invalid for part of the run: the covariance grows honestly |
| 0.20°, S3 estimator | — | 4.16° | Accelerometer updates stopped by the instantaneous rate gate |

What this explains:

- Coning produces real heading drift. It **grows with the square of the
  amplitude** here: twice the amplitude gives about 5× the drift change. The
  classical coning error, 0.5·a²·ω, also grows with the frequency. Without
  magnetometer or camera aiding, wheel vibration of a few tenths of a degree
  would defeat the 2 °/min drift figure.
- The real vibration amplitude and frequency have to be measured (plan
  item 3).

### D. Degraded data

**D1 — IMU sample loss and bus errors** (60 s with slews, magnetometer on):

| Drop / bus error | Result |
|---|---|
| 0.5 / 0.2 % | max 0.30° |
| 5 / 2 % | max 0.28° |
| 20 / 5 % | max 0.36° |
| 40 / 10 % | 6 re-initializations |

The 40 % case re-initializes because gyro gaps longer than
`max_gyro_interval_us` (50 ms) occur. Each re-initialization redefines the world
frame. S8 sees an Unavailable estimate, which is a reference reset with the
target memory dropped.

**D2 — camera rate and latency** (S8, during the nudge trajectory):

| Rate, latency | Valid | Pointing error | Raw late camera ray |
|---|---|---|---|
| 20 fps, 100 ms | 100 % | 0.24° | 12.6° |
| 10 fps, 100 ms | 100 % | 0.29° | 14.8° |
| 5 fps, 100 ms | 100 % | 0.27° | 15.6° |
| 20 fps, 200 ms | 100 % | 0.33° | 17.9° |
| 20 fps, 300 ms | 100 % | 0.37° | 19.9° |
| 10 fps, 300 ms | 100 % | 0.37° | 19.9° |

The usable latency is limited by `max_observation_age_us` (0.5 s) and the
attitude history span (0.64 s at 200 Hz).

### Design properties asserted by the test

- No wrong vision position and no detection without a dot in any single-dot
  case.
- Refusals below the contrast limit.
- Ambiguous refusals with two similar dots.
- Tilt below 1° under every magnetic disturbance.
- Re-anchored pointing after re-acquisition, below 0.5°.
- Tilt below 0.5° under every linear vibration, with the S3 estimator's failure
  reproduced (> 2°).
- Coning drift growing with amplitude.
- No re-initialization and Level 2 accuracy up to 20 % sample loss.
- No loss of the target for any camera rate or latency above.

## Test plan on the cube (S9 proper)

Raw sensor data is recorded with `Cube_Firmware/tools/sensing_recorder` (S4) and
processed with `sensing_tool` (S2/S3). Camera checks need the S6 camera adapter
(not written yet: `esp32-camera` dependency decision). Do the items in this
order. Each item says what to measure and what the result decides.

| # | Hazard | Measurement on the cube | Decides |
|---|---|---|---|
| 1 | Gyro noise / bias stability | ≥ 10 min still recording. Allan variance (offline script, not in the repository yet). Gyro-only heading drift: `sensing_tool replay` on the recording with its `MAG` lines removed | `gyro_noise_std_rad_s`, `gyro_bias_walk…`; whether gyro-only heading meets 2 °/min |
| 2 | Gyro scale | One measured full turn (by hand against a mark, later against the camera) per axis | Whether a gyro scale calibration is needed (suggested: if the error is above about 1 %; it drives the S8 error during fast motion) |
| 3 | Wheel vibration | Recordings with the wheels at 0, 1000, 2000, 3000 rpm (with Control's C4 tests); spectrum of gyro and accelerometer; `accel_sigma_rad()` | DLPF setting / sample rate (watch aliasing: vibration near 200 Hz, e.g. the 2nd harmonic at 6000 rpm, folds to near DC at 200 Hz sampling), balancing, whether coning drift matters |
| 4 | Motor magnetic field | Cube still, wheels off/on at several speeds and torques; change of the magnetometer vector in µT | Heading bias (≈2.2°/µT across the field). Choose between calibrating with the wheels running, disabling the magnetometer while they run, or relying on the camera |
| 5 | Illumination | Frames of the poster under the planned room light: background and dot grey levels, gradient, vignetting; auto-exposure behaviour | Contrast margin (limit 40 levels; suggested ≥ 80); exposure/lighting set-up |
| 6 | Other dark objects | Check the camera's field of view in the test room | Set-up requirement (above) |
| 7 | Camera latency and rate | Capture timestamp vs processing time on the ESP32-S3 (S8 diagnostics `last_latency_us`, `max_latency_us`); frames per second | Within 0.5 s and ≥ 15 fps (Level 4); otherwise adjust `max_observation_age_us` / history size |
| 8 | Occlusion (test 5) | Cover the camera 2 s; log the S8 state and pointing (the telemetry mapping is still to be agreed) | Holding then Tracking, no Lost; Holding error small |
| 9 | I2C errors with motors running | `sensing_tool acquire` counters with the wheels on | Wiring/pull-ups/bus speed (100 kHz fallback) |
| 10 | Supply under load | Battery voltage (S5) during wheel acceleration, against a reference meter | Battery status meaning under load (thresholds are a team decision) |

How the plan explains the five live tests:

- Test 1 (acquisition) and test 3 (disturbance): items 2, 3, 7.
- Test 2 (hold ±2° for a minute): items 1, 3, 4, 5.
- Test 4 (moving target): item 7 and the S8 latency lag.
- Test 5 (occlusion): items 1 and 8.

## Not executed / not claimed

- Real hardware: any measurement above, any camera, any motor.
- Anti-alias filtering in the sensor model.
- Motion blur, rolling shutter, auto-exposure.
- Lens distortion of the real camera.
- Closed-loop control.
- Level 6 and the five live tests.
- Every number is a simulation with hypothetical amplitudes.
- The two estimator time constants (1 s, 0.1 s) are simulation-tuned starting
  values.
