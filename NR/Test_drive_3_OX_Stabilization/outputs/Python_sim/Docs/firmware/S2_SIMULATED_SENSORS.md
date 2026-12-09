# S2 — Simulated sensor acquisition

Owner: Sensing developer. Consumers: S3 (calibration and estimation), the
Simulator owner (J1 bridge, later), the Control developer (validity of inertial
data).

Baseline: [SHARED_CONTRACT_v0.2](SHARED_CONTRACT_v0.2.md) and the canonical S1
types ([S1_SHARED_TYPES.md](S1_SHARED_TYPES.md)). Roadmap evidence for S2:
*"reproducible timing, units/frame, noise/bias and missing-sample cases; ground
truth remains separate."*

This delivery is **simulation only**. Nothing here reads a device, and no
number in it is a measurement of the kit.

## Scope

In:

- one **acquisition stage** shared by simulated and physical sensors: rejection
  of non-measurements, gap detection, sensor-to-body mounting, S1 metadata;
- **simulated IMU and magnetometer** with declared error terms;
- a reproducible **sampling schedule** (period, jitter, drops, bus errors,
  duplicates, outages);
- a **deterministic random generator** (same numbers on every compiler);
- small **rotation helpers** used by S2 and later tasks;
- two **recorded-data file formats** and a host tool, so the same code can later
  process files recorded on the cube;
- a script that writes **plant truth** from the team's three-wheel simulator.

Out (by design): calibration and estimation (S3), physical I2C drivers (S4),
battery (S5), camera (S6), the J1 native bridge, wire messages, and any change to
Control-owned build files.

## Data flow

```
simulation truth (q_WB, body rate, angular acceleration)       [evaluation input]
        │
        ▼
SimulatedImu / SimulatedMagnetometer  ──►  RawImuReading / RawMagReading
  (sensor axes, SI, declared errors)          (sensor axes, SI, status)
        ▲                                         │
SampleSchedule (instants, drops, ...)             ▼
                                         ImuAcquisition / MagAcquisition
physical driver (S4) ─── same raw types ──►  (rejections, gaps, q_BS mounting,
                                              S1 metadata)
                                                  │
                                                  ▼
                                   S1 ImuSample / MagnetometerSample (body axes)
                                                  │
                                                  ▼
                                   S3 calibration → estimator  (never sees truth)
```

Truth enters only the sensor **models**. The acquisition stage and everything
after it receive raw readings, exactly as they will from the real sensors.

## Files

| Path | Purpose |
|---|---|
| `Cube_Firmware/components/adcs_core/include/adcs/rotation_math.hpp` | Vector, 3x3 matrix and quaternion helpers (Hamilton, q_WB). |
| `Cube_Firmware/components/adcs_core/include/adcs/deterministic_random.hpp` | SplitMix64 + xoshiro256** generator, uniform and normal deviates. |
| `Cube_Firmware/components/adcs_core/include/adcs/sensor_acquisition.hpp` | Raw reading types and the acquisition stage. |
| `Cube_Firmware/components/adcs_core/include/adcs/simulated_sensors.hpp` | Sensor models, sampling schedule, datasheet profiles. |
| `Tests/firmware/sensing/support/` | Host-only support: exact kinematic truth, log formats, sensor simulation runner. |
| `Tests/firmware/sensing/tools/sensing_tool.cpp` | Host-only command-line tool. |
| `Tests/firmware/sensing/tools/plant_truth_log.py` | Writes plant truth from `simulator.dynamics.three_axis`. |
| `Tests/firmware/sensing/test_*.cpp`, `header_*.cpp`, `gen_golden_s2.py`, `golden_*.inc` | Tests and golden vectors. |

All portable code is **header-only** inside `adcs_core`, so
`Cube_Firmware/components/adcs_core/sources.cmake` does not change. The root
`CMakeLists.txt` does not change either. Only the Sensing-owned
`Tests/firmware/sensing/CMakeLists.txt` and `check_portable_core.cmake` were
extended.

## Conventions

- Units: SI inside (rad/s, m/s², T, s), microseconds for time.
- Body frame: X camera-forward, Y left, Z up (right-handed).
- `q_WB` (Hamilton, scalar first) rotates body vectors into world.
- **Sensor axes** are the axes printed on each chip. The mounting quaternion
  `q_BS` rotates sensor vectors into body: `v_B = q_BS (0, v_S) q_BS*`. It is
  applied **once**, in the acquisition stage. A simulated sensor has its own
  "true" mounting, so a mounting error can be simulated deliberately.
- Accelerometer output is **specific force** `f = a − g`. World +Z is up, so
  `g_W = (0, 0, −9.80665)` and a resting IMU at identity reads `(0, 0, +9.80665)`.
- If the IMU is not at the rotation centre (lever arm `r`, body axes), the model
  adds `α × r + ω × (ω × r)`.

## Acquisition stage

`ImuAcquisition` and `MagAcquisition` take one raw reading and return an S1
sample plus an `AcquisitionEvent`. Checks run in this order:

| Order | Condition | Event | S1 validity |
|---|---|---|---|
| 1 | configuration rejected or missing | `NotConfigured` | Invalid |
| 2 | status `NotReady` | `NotReady` | **Unavailable** (not an error) |
| 3 | status `BusError` or a corrupted status value | `BusError` | Invalid |
| 4 | NaN / infinity in any component | `NonFinite` | Invalid |
| 5 | \|component\| ≥ declared saturation level (sensor axes) | `Saturated` | Invalid |
| 6 | timestamp equal to the last accepted one | `Duplicate` | Invalid |
| 7 | timestamp older than the last accepted one | `OutOfOrder` | Invalid |
| — | otherwise | `Accepted` | Valid |

- A rejected reading never becomes a valid-looking zero, and it does not move the
  timestamp reference.
- **Gaps**: when a nominal period is set, an interval strictly greater than the
  gap threshold counts as a gap. The default threshold is 1.5 periods. The number
  of missing samples is `round_half_up(dt / period) − 1` (at least 1). It is
  computed without overflow, even for a timestamp of `UINT64_MAX`. Counters
  saturate instead of wrapping.
- **Configuration** is refused (every reading becomes `NotConfigured`) for:
  - a `Fixture` source or an undeclared source,
  - an undeclared clock domain,
  - a mounting quaternion that is not unit (it is **not** normalized silently),
  - a gap threshold below one period,
  - a saturation level that is ≤ 0 or NaN.
- `reset(epoch)` starts a new run: it clears the timing history and the counters.
  Samples produced from then on carry the new epoch.
- Calibration is **not** done here (S3), so it cannot be applied twice.

## Sensor models

For each triaxial sensor, in sensor axes:

```
y = clamp_±FS( quantize_LSB( M · x_true + b_constant + b_walk(t) + n ) )
```

| Term | Meaning |
|---|---|
| `M` | scale factor and cross-axis matrix (soft iron for the magnetometer) |
| `b_constant` | turn-on bias (hard iron for the magnetometer) |
| `b_walk` | bias random walk, `σ_rw·√dt` per step |
| `n` | white noise, per-sample `σ` |
| `quantize`, `clamp` | one LSB, saturation at full scale |

- White noise uses `σ = noise_density · √(bandwidth)`. This reproduces the
  MPU-6050 datasheet pair "0.005 °/s/√Hz" and "0.05 °/s rms at 100 Hz". Samples
  are modelled as uncorrelated. A real digital low-pass filter correlates
  consecutive samples; this is a declared simplification.
- The magnetometer accepts an extra **disturbance field** (body axes) for each
  sample. This is how S9 will inject motor and wheel magnet effects.
- Invalid truth (non-unit quaternion, non-finite rate) or an invalid
  configuration gives a `BusError` reading. The model refuses instead of
  inventing a value.

### Profiles

| Profile | Source | Notes |
|---|---|---|
| `ideal_imu_config`, `ideal_mag_config` | — | No errors; used for frame and sign tests. |
| `mpu6050_datasheet_imu_config` | MPU-6000/6050 Product Specification Rev 3.4 | Gyro ±250 °/s (131 LSB/(°/s)); turn-on bias drawn within ±20 °/s; noise 0.005 °/s/√Hz; cross-axis ±2 %. Accel ±2 g (16384 LSB/g); zero-g offset ±50 mg (X/Y), ±80 mg (Z); sensitivity ±3 %; cross-axis ±2 %; noise 400 µg/√Hz. |
| `lis3mdl_datasheet_mag_config` | ST LIS3MDL datasheet | ±4 gauss (6842 LSB/gauss); RMS noise 3.2 / 3.2 / 4.1 mgauss (ultra-high-performance mode); hard iron drawn within the **typical** zero-gauss level ±1 gauss. |
| `example_field_world_T` | — | 45 µT at 55° inclination. A plausible magnitude, **not** a measurement of the lab. |

**Hypothetical values** (they are not in any datasheet and must be replaced by
measurements):

- gyro bias random walk 2·10⁻⁵ rad/s/√s;
- accelerometer bias random walk 10⁻⁴ m/s²/√s;
- magnetometer soft-iron matrix ±5 % scale and ±3 % cross-coupling. This depends
  on the assembled cube, not on the chip.

The gyro scale-factor tolerance is not modelled because it was not confirmed
from the datasheet. A tolerance in a datasheet is a bound, not a distribution.
Drawing values **uniformly** inside it is an explicit simulation assumption.

### Sampling schedule

`SampleSchedule` produces the event for each nominal instant
`start + k·period`:

- `Measure`, `Drop` (nothing delivered), `BusError`, or `Duplicate` (the
  previous reading delivered again);
- integer jitter in `[−j, +j]`, with `2j < period` and `j ≤ start`, so the
  timestamps keep increasing and never wrap;
- up to four declared **outages** with no events at all.

Random draws happen in a fixed, documented order. The same seed gives the same
events.

### Determinism

`DeterministicRandom` does not use `<random>`, because its distributions differ
between GCC, Clang and MSVC.

- The integer and uniform sequences are **bit-identical** on every conforming
  platform. Tests compare them with an independent Python implementation.
- Normal deviates also call `std::log`, which may differ in the last bit between
  C libraries. They are therefore reproducible on one toolchain and statistically
  equivalent across toolchains.

## Recorded-data formats

Both formats are plain CSV, LF or CRLF. Numbers are written with 17 significant
digits, so files round-trip exactly.

**adcs-sensor-log v1** holds raw readings, exactly as given to the acquisition
stage:

```
# adcs-sensor-log v1
# clock_domain=Simulation epoch=0 source=Simulated frame=sensor units=SI
# (optional comment lines)
type,timestamp_us,status,v0,v1,v2,v3,v4,v5
IMU,5091,OK,<gyro x,y,z rad/s>,<specific force x,y,z m/s^2>
MAG,12500,OK,<field x,y,z T>
IMU,10000,BUS_ERROR
```

- `status` is `OK`, `NOT_READY` or `BUS_ERROR`. Values are required only for `OK`.
- `source` must be `Simulated` or `Hardware`.
- Rows are in delivery order.
- A recorder on the cube (S4) only has to print these lines. The same tool then
  replays them offline.

**adcs-truth-log v1** holds simulation truth, for **evaluation only**:

```
# adcs-truth-log v1
# clock_domain=Simulation epoch=0 source=Simulated ...
timestamp_us,qw,qx,qy,qz,wx,wy,wz,up_body_x,up_body_y,up_body_z
```

- Timestamps strictly increase, and every quaternion must be a unit quaternion.
- `up_body` is world +Z in body axes, computed by the **producer** (the Python
  plant). The C++ side recomputes it to check that both languages agree on the
  frames.
- Between rows, the attitude is interpolated with slerp and the rate linearly.

## Tools

The plant truth script (Python, from the repository root):

```
python -I Tests/firmware/sensing/tools/plant_truth_log.py --repo . --scenario level2_slews --out chat_outputs/sensing/truth.csv
```

Scenarios:

- `static`: 120 s at rest;
- `short_slews`: about 20 s;
- `level2_slews`: about 123 s, with rest-to-rest slews of 20–90° about all three
  axes.

The plant is `ThreeWheelPlant` with `Parameters3D.hypothetical_orthogonal()`.
Body reaction torques are allocated with the plant's own
`motor_torques_for_body`.

The host tool (built as `sensing_tool` in the CMake build directory):

```
sensing_tool frames-check truth=<truth.csv>
sensing_tool simulate truth=<truth.csv> out=<sensors.csv> profile=datasheet seed=7 jitter_us=200 drop=0.01 bus_error=0.005 duplicate=0.002
sensing_tool acquire sensors=<sensors.csv>
```

Defaults: IMU every 5000 µs (200 Hz), magnetometer every 12500 µs (80 Hz),
noise bandwidth 44 Hz. Generated files belong in `chat_outputs/`, never in git.

**J1 note (integration review, 2 November 2026).** The architecture is already
chosen in [baseline 1.0](../decisions/DECISIONS_BASELINE_v1.0.md): a versioned
native C ABI consumed by Python ctypes. Its implementation is still pending.
These files are an offline validation path, not a replacement architecture or
evidence that J1 is complete. The Python plant supplies truth only, and the
**C++ sensor model is the single implementation of the sensor errors**. A later
J1 bridge can call the same C++ functions step by step, so no second model in
Python is needed.

## Decisions for the reviewer

1. **Raw readings in SI, sensor axes.** The driver (S4) converts counts to SI
   using datasheet sensitivities. The acquisition stage then does the same thing
   for simulated and physical sensors.
2. **Mounting is applied only in acquisition** (`q_BS`). It is not applied in the
   driver and not in the estimator.
3. **NotReady is Unavailable, every other rejection is Invalid.** This follows
   the S1 meaning: "no measurement exists" versus "the producer reports it as
   unusable".
4. **Saturation is judged in sensor axes**, before the mounting rotation. That is
   where the full-scale limits physically apply.
5. **Recorded files instead of a bridge** for now (J1 note above).
6. **No new shared types in `data_types.hpp`.** S2 adds only Sensing-internal
   types in its own headers. The S1 contract is unchanged.

## Tests and evidence

New CTest entries:

| Test | What it covers |
|---|---|
| `sensing.rotation_math` | Parity with the simulator's `rotate_vector`, `inverse_rotate_vector`, `quaternion_from_euler` and `euler_from_quaternion` (golden vectors). Hamilton composition, conventions (+90° yaw maps X→Y, positive pitch moves X toward −Z), q/−q, matrix↔quaternion in every Shepperd branch, exp/log, slerp, angle wrapping, refusal to normalize zero or NaN. |
| `sensing.deterministic_random` | Exact match with an independent Python SplitMix64/xoshiro256** for four seeds; reseeding; uniform and normal statistics; Bernoulli edge cases. |
| `sensing.sensor_acquisition` | Every event and its validity; check order; rejected readings keep the time reference; gap rounding (including exact half periods); mounting; saturation in sensor axes; epoch reset; configuration refusals; magnetometer channel; counter saturation; `UINT64_MAX` timestamps. |
| `sensing.simulated_sensors` | Gravity/field/rate frames with attitude and mounting; lever arm and free fall; each error term; noise and random-walk statistics; reproducibility; refusal of invalid truth or configuration; schedule (period, jitter bounds, drop/bus/duplicate rates, outages, configuration limits); datasheet profiles; end-to-end run through acquisition. |
| `sensing.sensor_log` | Exact round trip, strict rejection of malformed files, CRLF, truth interpolation. |
| `sensing.header_*` (4 new) | Each new header compiles on its own. |
| `sensing.portable_core_boundary` | Now checks all eight Sensing headers. |
| `sensing.plant_truth_generate`, `sensing.plant_frames_check` | Registered only if Python 3 is found: the Python plant writes truth and C++ recomputes the body-frame "up" vector (agreement 0.0 in the author's run). |

Executed by the author (Linux sandbox): see the PR description for the exact
compilers and results. Not executed: Windows/llvm-mingw, Xtensa/ESP32-S3,
hardware.

These are model, consistency and boundary tests. They are **not** evidence of
real sensor accuracy, real noise levels or estimator performance.

## Limitations

- Noise is white per sample; low-pass filter correlation, temperature effects,
  non-linearity and vibration are not modelled.
- The bias random-walk values and the soft-iron matrix are hypothetical.
- There is no model of motor or wheel magnetic interference yet. The magnetometer
  accepts a disturbance field so that S9 scenarios can add one.
- The plant scenarios use hypothetical inertias and do not include gimbal
  friction or gravity torque.
