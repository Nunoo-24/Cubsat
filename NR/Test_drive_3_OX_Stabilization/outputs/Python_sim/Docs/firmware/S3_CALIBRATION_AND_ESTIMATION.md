# S3 — Calibration strategy and attitude estimation

Owner: Sensing developer. Consumers: Control (C5/C6 through `Attitude3DEstimate`),
Ground Station (later, through telemetry), the team (bench calibration
procedure).

Baseline: [S1 types](S1_SHARED_TYPES.md), [S2 acquisition](S2_SIMULATED_SENSORS.md),
[SHARED_CONTRACT_v0.2](SHARED_CONTRACT_v0.2.md). Roadmap evidence for S3:
*"error < 2 degrees and drift < 2 degrees/minute against independent truth in a
documented scenario. Supplies C5."*

**Everything here is verified in simulation only.** The sensor error values come
from datasheets or are hypothetical (listed below). No result is a measurement
of the kit, and passing the simulated scenarios is **not** a Level 2
demonstration.

## Pipeline

```
raw reading ─► acquisition (S2: rejections, gaps, mounting q_BS, body axes)
            ─► static calibration (S3, applied ONCE: x = C (y − b))
            ─► AttitudeEstimator (S3: MEKF, online residual gyro bias)
            ─► Attitude3DEstimate (S1)  ─► Control (C5/C6), telemetry snapshot
```

Plant truth never enters this chain. In simulation it is used only by the
sensor models and by the evaluation harness.

## Files

| Path | Purpose |
|---|---|
| `adcs/small_linear_algebra.hpp` | Fixed-size matrices; Cholesky solve (refuses non-SPD), SPD inverse, symmetric 3×3 eigen-decomposition (Jacobi), square root, 3×3 inverse. |
| `adcs/sensor_calibration.hpp` | Calibration parameters and their application; streaming statistics; gyro bias with stationarity checks; accelerometer six-position calibration; ellipsoid fit (magnetometer hard/soft iron). |
| `adcs/attitude_initialization.hpp` | TRIAD and attitude-from-gravity. |
| `adcs/attitude_estimator.hpp` | The estimator, its configuration, diagnostics and the simulation-tuned starting configuration. |
| `Tests/firmware/sensing/support/estimation_scenario.hpp` | Host harness: simulated calibration procedure and estimation runs with error metrics. |
| `Tests/firmware/sensing/support/offline_pipeline.hpp` | Host: calibration file, face averaging, field collection, replay of recorded logs. |
| `Tests/firmware/sensing/tools/sensing_tool.cpp` | New commands `estimate`, `calibrate-accel`, `calibrate-mag`, `replay`. |
| `Tests/firmware/sensing/test_*.cpp` | Tests listed below. |

As in S1/S2, all portable code is header-only in `adcs_core`. No Control-owned
file changes.

## Static calibration

The correction model is the same for every triaxial sensor: `x = C (y − b)`, in
**body axes** (after the mounting rotation of the acquisition stage). If the
mounting changes, calibrate again.

| Sensor | b | C | How it is obtained |
|---|---|---|---|
| Gyroscope | turn-on bias | identity | **At every start**, by the estimator's stationary initialization window. Static `gyro_bias_rad_s` exists for completeness, but defaults to zero so the bias is never removed twice. Gyro scale/cross-axis cannot be calibrated without a rate table and is covered by process noise (below). |
| Accelerometer | bias | full 3×3 scale + cross-axis | **Six faces**: the cube rests on each face; `calibrate_accel_six_position`. |
| Magnetometer | hard iron | symmetric soft iron | **Ellipsoid fit** of readings taken while the cube turns through many orientations; `fit_ellipsoid`. |

- A default-constructed `ImuCalibration` / `MagCalibration` is **invalid**. Using
  it turns a Valid sample into Invalid. "No correction" must be chosen
  explicitly with `identity()`.
- Applying a calibration keeps the S1 metadata. A non-Valid sample passes
  through unchanged. Nothing is normalized or repaired.

### Six-position model

`y = M f + b` with the true specific force `f = ±g·e_j`:

- column `j` of `M` is `(y_j,up − y_j,down)/(2g)`;
- `b` is the mean of the six faces;
- the correction is `C = M⁻¹`.

The calibration is refused if a face is missing, a value is non-finite, `M` is
singular, or a diagonal scale is outside [0.5, 2] (wrong face labels). The
report gives:

- `bias_consistency` — how well the three axis pairs agree on the bias. A large
  value means a face was not level;
- the largest gravity error after correction.

### Ellipsoid fit

The data are normalized (mean, RMS radius) for conditioning. The fit is the
least-squares quadric `φ·p = 1` with
`φ = [x², y², z², 2xy, 2xz, 2yz, 2x, 2y, 2z]`, solved with a 9×9 Cholesky. From
the quadric come the centre and the shape `Q`, and then the **symmetric**
correction `W = r·√Q`:

- `r` is the requested radius, or the volume-equivalent radius when no radius is
  given;
- for a symmetric soft iron this recovers `M⁻¹` exactly (tested);
- a rotational part of the soft iron cannot be observed from magnitudes and
  stays as a small mounting rotation.

Quality checks:

- the minimum sample count;
- `Q` must be positive definite;
- **coverage** = smallest eigenvalue of `mean(u uᵀ)` of the corrected
  directions. It is 1/3 for a full sphere and 0 for one plane. The default
  minimum is 0.05, so a yaw-only rotation is refused;
- one outlier pass removes samples with |relative radius error| above
  `max(3·rms, 1 %)`, then the fit is repeated.

### Bench procedure for the real cube

The tool commands process raw logs in the S2 format. The firmware (S4) only has
to print the raw lines. Write all files under `chat_outputs/`.

1. **Mounting.** Write `imu_mount_rotation_vector_rad` and
   `mag_mount_rotation_vector_rad` in a calibration file. These come from the
   chip axes printed on the boards versus the cube's body axes, and are checked
   with the sign tests of S4.
2. **Accelerometer.** Record about 10 s on each face (+X up, −X up, +Y up, −Y up,
   +Z up, −Z up), cube still, motors off. Then run
   `sensing_tool calibrate-accel xup=… xdown=… yup=… ydown=… zup=… zdown=… cal=<mounting file> out=<cal.txt>`.
3. **Magnetometer.** With the wheels stopped and away from steel, slowly turn the
   cube through as many orientations as possible for 60 s or more (the gimbal
   allows this). Then run
   `sensing_tool calibrate-mag sensors=… cal=<cal.txt> out=<cal.txt>`.
   Repeat the recording with the wheels spinning to see how much the motors
   disturb the field (S9).
4. **Check.** Run `sensing_tool replay sensors=<any recording> cal=<cal.txt> out=attitude.csv`
   and inspect the result.

The gyro needs no step: keep the cube still for the first 2 s after start.

## Attitude estimator (MEKF)

- **State:** `q_WB` and the residual gyro bias `b`.
- **Error state:** 6 components, `δx = [δθ (body), δb]`, with
  `q = q̂ ⊗ Exp(δθ)` and `b = b̂ + δb`.
- **Covariance:** `P` is 6×6, Joseph-form updates, symmetrized.

| Step | Equations |
|---|---|
| Propagation (each IMU sample) | `ω = (ω_prev + ω_now)/2 − b̂`; `q̂ ← q̂ ⊗ Exp(ω·dt)` (normalized); `Φ = [[R(ω dt)ᵀ, −I·dt], [0, I]]`. Process noise per step: `σ_g²·dt²` (white rate noise) `+ (k·|ω|·dt)²` (gyro scale/cross-axis errors) for the attitude, and `σ_bw²·dt` for the bias, with the matching cross terms. |
| Accelerometer | Unit vector `y = f/|f|` versus world up: `H = [[ŷ×], 0]`, `R = σ_a²·I`. Skipped when `| |f| − g |` exceeds the tolerance, when `|ω|` is too large (centripetal terms), or when the χ² gate (3 dof) rejects it. |
| Magnetometer | **Heading only.** Innovation `ν = wrap(ψ(m_ref) − ψ(R̂ m_b))`. Exact Jacobian `H_θ = (R̂ᵀ (m_ref × g))ᵀ` with `g = (e_z × m_ref)/|m_ref,h|²`, including its small tilt coupling (checked against finite differences). Noise `σ_ψ = σ_m·|m|/|m_h|`. Skipped on a magnitude change (vs the initial magnitude), a dip-angle change, a too-small horizontal part, a time offset, or the χ² gate (1 dof). Field inclination errors therefore do **not** tilt the estimate. |
| Direction (for S8) | `update_direction(measured_body, reference_world, σ, t)`: the same unit-vector update, for later visual aiding. |

**Initialization.** A window of `init_duration_us` (2 s) is checked for
stillness (gyro and accelerometer spread, `|f| ≈ g`). If it is not still, the
window restarts. If it is still:

- tilt comes from the mean specific force;
- the residual gyro bias is the mean gyro;
- heading:
  - `InitialHeading` (default): world X is the initial heading, i.e. yaw =
    `initial_yaw_rad` (contract v0.1: *yaw zero is the declared initial/reference
    direction*). The magnetic reference is measured at that moment;
  - `FixedMagneticReference`: the world field direction is supplied and TRIAD is
    used.

**Output and time semantics.**

| Situation | `Attitude3DEstimate` |
|---|---|
| Not initialized (waiting or collecting the window) | `Unavailable`, zero storage |
| Running, 1σ attitude uncertainty ≤ `max_attitude_sigma_rad` | `Valid`; timestamp = time of the last gyro propagation; `body_rate = ω_last − b̂` |
| Running, uncertainty above the limit | `Invalid`, zero storage (never a plausible pose) |
| No new gyro sample | No propagation. The timestamp stays, so `check_attitude_3d` reports `Stale`. Nothing is extrapolated. |
| Gyro gap > `max_gyro_interval_us`, or a numerical fault | Back to initialization (`reinitializations` counter). |

**Inputs refused (counted).** Wrong clock domain or epoch, non-Valid or
non-finite samples, `Fixture` source, a change of source within a run, and IMU
timestamps that are not increasing. `reset(epoch)` starts over.

**Cost.** The estimator uses fixed-size 6×6 matrices, so a step costs a few
thousand floating-point operations and needs no heap. `double` is kept, as in
S1. The ESP32-S3 emulates `double` in software. **Time per step on the ESP32-S3
is not measured**; it must be measured in C8/PIL before choosing rates.

### Starting configuration

`mpu6050_lis3mdl_starting_config(domain, epoch)` — tuned **only in simulation**
with the S2 datasheet profiles; retune with real recordings.

| Parameter | Value | Reason |
|---|---|---|
| `gyro_noise_std_rad_s` | 1.0e-3 | Datasheet 0.005 °/s/√Hz · √44 Hz = 5.8e-4, with margin. |
| `gyro_bias_walk_rad_s_per_sqrt_s` | 5e-5 | Above the hypothetical simulated 2e-5 (conservative). |
| `gyro_scale_error_fraction` | 0.3 | Keeps the covariance honest during slews despite ±2 % cross-axis errors (systematic, not white). Without it, only 48 % of errors were inside 3σ; with it, 100 %. |
| `accel_direction_sigma_rad` | 0.03 | Noise 2.7 mrad plus calibration residual and motion. |
| `accel_magnitude_tolerance_m_s2` / `accel_max_rate_rad_s` | 0.3 / 0.5 | Reject linear and centripetal acceleration. |
| `accel_scatter_time_constant_s` | 1.0 | Added in S9: the scatter of the measured gravity direction about its running mean is added to `accel_direction_sigma_rad`. Without it, a 5 Hz, 2 m/s² horizontal vibration made the χ² gate lock onto one side of the sinusoid, giving 9.4° tilt error while Valid; with it, 0.13°. A 15° tilt error is also corrected in 3.3 s instead of 50 s ([S9](S9_ROBUSTNESS.md)). |
| `accel_rate_filter_time_constant_s` | 0.1 | Added in S9: the rotation gate uses the low-passed body rate, so a zero-mean angular vibration does not stop every accelerometer update. |
| `mag_direction_sigma_rad` | 0.03 | Noise ~7 mrad plus calibration residual. |
| `mag_magnitude_tolerance_fraction` / `mag_dip_tolerance_rad` | 0.1 / 5° | Reject local field disturbances. |
| `mag_min_horizontal_fraction` | 0.2 | Below this the heading is ill-conditioned. |
| `mag_max_time_offset_us` | 20000 | One magnetometer period plus margin. |
| `max_gyro_interval_us` | 50000 | 10 missed IMU samples at 200 Hz. |
| init window | 2 s, ≥100 IMU and ≥20 magnetometer samples; gyro std ≤ 0.01 rad/s; accel std ≤ 0.2 m/s²; `| |f| − g |` ≤ 0.5 m/s² | Cube hanging still. |
| init σ | tilt 0.02 rad, heading 0.02 rad, bias 0.002 rad/s | |
| `max_attitude_sigma_rad` | 0.1 | Output Invalid above about 5.7° (1σ). Control may want a different limit. |

## Level 2 simulation scenarios (documented)

All scenarios use:

- MPU-6050 / LIS3MDL datasheet error profiles (random draws within the
  tolerances, per seed);
- deliberately rotated mountings (IMU 90° about Z, magnetometer 180° about X);
- IMU at 200 Hz and magnetometer at 80 Hz, with 200 µs jitter, 0.5 % dropped
  samples and 0.2 % IMU bus errors;
- the simulated calibration procedure (six faces, 600-reading magnetometer
  rotation);
- the starting configuration above.

Errors are measured against **independent** truth. In `InitialHeading` mode the
truth world frame is rotated once by the true initial heading, which is
evaluation only.

| Scenario | Truth | Result (author's run) | Criterion |
|---|---|---|---|
| L2-A, 5 seeds | Kinematic, 84 s, rest-to-rest slews of 20–90° about all axes, full aiding | Max error 0.28–0.45°, RMS 0.11–0.14°, all outputs Valid, no re-initialization | < 2° ✔ |
| L2-B, 5 seeds | 130 s at rest, magnetometer withheld after 5 s (gyro-only heading) | Heading drift +1.96, −1.41, +0.62, −0.71, −1.19 °/min; tilt ≤ 0.054° | < 2°/min ✔ (**worst seed close to the limit**) |
| L2-C | As L2-A, magnetometer withheld | Heading drift 1.15 °/min, max heading error 1.35° (informational) | — |
| Consistency | As L2-A | 100 % of errors inside the estimator's 3σ | > 95 % ✔ |
| Uncalibrated | As L2-A with identity calibration | Max error 32° | shows calibration is required |
| Plant L2 (CTest, Python) | `simulator.dynamics.three_axis` `level2_slews`, 123 s | Max 0.33°, RMS 0.10° | < 2° ✔ |
| Plant drift (CTest, Python) | Plant `static`, magnetometer withheld after 5 s | Heading drift 0.15 °/min | < 2°/min ✔ |

Re-run with the two S9 additions (scatter-based accelerometer noise,
low-passed rate gate): L2-A, L2-B, L2-C, consistency and both plant runs are
unchanged within rounding (L2-B tilt ≤ 0.055°). The uncalibrated case becomes
34°.

**Reading the drift result honestly.** Without the magnetometer, heading drift
is set by gyro bias stability. That value (2e-5 rad/s/√s) is **hypothetical**,
and one seed reaches 1.96 °/min. With magnetometer (or, later, camera) aiding
the heading does not drift. Real recordings (Allan variance of the still gyro)
decide whether gyro-only heading is good enough. If the motors disturb the
magnetometer too much (S9), the camera (S8) has to supply heading.

Reproduce:

```
sensing_tool estimate truth=<plant truth.csv> seed=1
sensing_tool estimate truth=<plant static truth.csv> seed=2 mag_off_from_s=5
```

## For Control (C5/C6)

```cpp
adcs::AttitudeEstimator est(adcs::mpu6050_lis3mdl_starting_config(adcs::ClockDomain::Monotonic, epoch));
// each IMU sample: est.process_imu(adcs::apply_imu_calibration(imu_cal, acquired.sample));
// each magnetometer sample: est.process_mag(adcs::apply_mag_calibration(mag_cal, acquired.sample));
const adcs::Attitude3DEstimate a = est.estimate();
if (adcs::check_attitude_3d(a, {now_us, adcs::ClockDomain::Monotonic, epoch, max_age_us}) == adcs::DataCheck::Usable) {
    // use a.body_to_world and a.body_rate_rad_s
}
```

- `body_rate_rad_s` is the bias-corrected gyro rate, not filtered.
- A new epoch (`reset`) invalidates everything from the previous run.
- The wire mapping is unchanged (S1 table). No new message or field is proposed.

## Decisions for the reviewer

1. **MEKF with online residual gyro bias.** It gives an uncertainty used for
   validity, and accepts the camera direction later as one more update (S8).
2. **Gyro turn-on bias is measured at every start** by the estimator (2 s still).
   The static gyro calibration stays zero, to avoid double correction.
3. **Heading-only magnetometer update** with the exact linearization. Magnetic
   inclination errors do not tilt the estimate.
4. **`InitialHeading` default.** Yaw zero is the start heading (contract v0.1).
   `FixedMagneticReference` is available.
5. **Rate-proportional process noise** (`k = 0.3`) for unmodelled gyro
   scale/cross-axis errors.
6. **Invalid when uncertain** (`max_attitude_sigma_rad`). Stale data is
   expressed by the timestamp, never by extrapolation.
7. **Calibration in body axes**, applied once between acquisition and
   estimator.
8. **`double` kept**; ESP32 timing is to be measured.

## Tests and evidence

| Test | What it covers |
|---|---|
| `sensing.linear_algebra` | Cholesky solve on random SPD 9×9; refusal of indefinite, singular, numerically singular (below the relative tolerance), zero and NaN inputs; SPD inverse; Jacobi eigen-decomposition (200 random cases, repeated eigenvalues); square root; 3×3 inverse. |
| `sensing.sensor_calibration` | Application rules (invalid default, identity, pass-through); Welford statistics; gyro bias with the datasheet model (10 seeds); every stationarity refusal; six-position exact recovery of a full M and b, refusals, and datasheet-model tilt error < 0.1° after calibration; ellipsoid exact recovery of a symmetric soft iron with hard iron larger than the field; datasheet-noise heading error < 2°; refusal of too few, NaN, planar, small-cap and identical samples; outlier exclusion. |
| `sensing.attitude_estimator` | Configuration refusals; both heading modes and no-magnetometer initialization (exact with ideal data); stillness requirement and window restart; heading and vector linearizations against finite differences; Joseph-form update equal to the short form for the optimal gain; ideal-data accuracy < 0.02° through slews; turn-on bias and later bias change tracking; gating (linear acceleration, fast rotation, magnetic disturbance, inclination-only change, 30° heading jump); timing/epoch/source rules (including a Fixture-only run), Stale ageing, gap re-initialization, reset; Invalid output when uncertain; direction update; bit-identical determinism. |
| `sensing.level2_scenarios` | L2-A/B/C, consistency, uncalibrated (table above). |
| `sensing.offline_pipeline` | Calibration file round trip and strictness; full recorded-data path (six face logs through the file format, magnetometer tumble fit, calibration file, replay of a manoeuvre: worst error 0.3°). |
| `sensing.header_*` (4 new), `sensing.portable_core_boundary` | New headers self-contained and portable. |
| `sensing.plant_level2_*` (Python) | Plant-based accuracy and drift through `sensing_tool estimate`. |

Executed by the author (Linux sandbox; details in the PR description):

- g++ and clang++ with the project warning policy plus extra warnings;
- g++ with AddressSanitizer and UndefinedBehaviorSanitizer;
- `-O3`;
- mutation checks;
- ESP32-S3 cross-compile of every Sensing header with ESP-IDF 6.1 / GCC 15.2.0.

**Not executed:** Windows/llvm-mingw, the ESP32-S3 timing measurement, any
hardware, any data from the real sensors.

## Limitations

- All sensor parameters are datasheet values or hypothetical; the gimbal
  (friction, pendulum motion, vibration) is not modelled.
- Motor and wheel magnetic interference is not modelled yet (S9). It may make
  the magnetometer unusable near the motors.
- Gyro scale and cross-axis errors are not calibrated, only covered by process
  noise.
- The accelerometer update assumes the IMU is close to the rotation centre;
  lever-arm accelerations are rejected by the gates, not compensated.
- `InitialHeading` defines yaw relative to the start, as the contract requires.
  It is not geographic north.
