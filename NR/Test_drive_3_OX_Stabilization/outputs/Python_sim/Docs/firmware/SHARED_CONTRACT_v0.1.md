# Shared firmware data contract v0.1

**Historical scalar contract:** see the prospective [3D successor 0.2](SHARED_CONTRACT_v0.2.md).
Three supplied wheels supersede the one-wheel full-system assumption. This
retained contract/evidence does not claim canonical 3D S1 implementation.

**Publication note — 22 October 2026:** this is the starting source-level S1 specification, not evidence of delivered S1 code. The [adopted decision baseline](../decisions/DECISIONS_BASELINE_v1.0.md) supersedes the earlier open wire/bridge/transport recommendations below; [ICD 0.2](../TMTC_ICD_v0.2.md) supplies the adopted external message profile. The source types and validation order remain unchanged. References to the historical handoff describe its provenance. In particular, STANDBY replaces the preliminary SIMULATION wire-mode example and unusable attitude is omitted.


Status: starting software baseline for C1/S1, prepared under the request to make both workstreams ready. These internal defaults were selected during planning; do not describe them as historic approval by every external subsystem owner. Physical mappings and external integration require the coordination recorded in EXTERNAL_INTERFACES.md.

The contract specifies meaning and source-level types. It is not a packed binary layout, Python ABI, JSON schema or extension of the TMTC wire protocol. Sensing authors the canonical C++ definitions once; Control consumes them.

## 1. Source-language and naming baseline

- C++17, namespace `adcs`, standard fixed-width integer types and ordinary value types.
- `double` for the initial small scalar/vector algorithm data; no numerical image format is implied. Later performance-driven changes require a versioned contract update and measured error/timing impact.
- `std::uint64_t` for non-negative internal microsecond timestamps and uptime_ms. This is an internal storage choice, not a new upper bound imposed on the existing Python wire protocol.
- Unit suffixes in field names; no heap allocation, device handles, ESP-IDF types or JSON objects in the core data types.
- Consumers share one definition in `include/adcs/data_types.hpp`. Do not introduce parallel Control-side/Sensing-side copies.

## 2. Frames, angles and actuator meaning

Use an abstract right-handed body frame for software fixtures: +X is the nominal camera-forward direction, +Y is left, +Z is the positive yaw axis/up direction of the ideal test setup. Positive yaw follows the right-hand rule about +Z. This defines logical signs; actual mounting/calibration must map hardware and the plant's chosen frame into it.

Yaw zero is the declared initial/reference direction of an experiment, not automatically geographic north. Publish yaw in [-pi, pi). Angular differences use the shortest wrapped error; a 179-degree estimate and -179-degree reference give a +2-degree error. Continuous angles may remain private to integration/model state.

`body_yaw_rate_rad_s` is rotation of the cube. `wheel_speed_relative_rad_s` is wheel rotation relative to the motor housing/body; positive uses the same +Z axis. For aligned single-axis interpretation, absolute wheel rate is body yaw rate plus relative wheel rate. The plant owner must use a consistent inertia definition and dynamics.

For future actuation, distinguish desired body reaction torque from torque applied by the motor to the wheel. In the ideal aligned case the signs oppose each other. Choose one explicit conversion point in Motor Command & Status; actual moteus command sign/scale must be calibrated. No physical actuation or controller is implemented in C1/S1.

## 3. Time, origin and validity

Each sample has a `SampleMeta`:

| Field | Logical C++ type | Meaning |
|---|---|---|
| timestamp_us | std::uint64_t | Acquisition/state-estimate instant in the declared domain, not message send time. |
| clock_domain | ClockDomain | Simulation or Monotonic. |
| source | DataSource | Fixture, Simulated or Hardware. |
| validity | SampleValidity | Unavailable, Valid or Invalid. |

Defaults: timestamp_us = 0, clock_domain = Monotonic, source = Fixture, validity = Unavailable. Fixture is the default because no device/model has provided data; it does not make a sample usable. Timestamp zero is a valid instant if validity is Valid.

Simulation time is caller-supplied and may advance independently of wall time. Monotonic time belongs to one runtime; it cannot be compared directly across devices. Within a consumer call, now_us and sample time must share a domain and epoch. Reset clears dependent history/availability; it does not turn old samples from a previous simulation run into current ones.

`dt_s` is an explicit finite positive argument to future stateful algorithm updates, not an automatically fixed 0.1 s. Telemetry publication at 10 Hz does not define acquisition, simulation integration or controller dt.

An unavailable/invalid sample may hold zero-initialized numeric storage, but consumers must not treat it as a valid zero measurement. Non-finite numerical data is not usable. Age limits are supplied by the consuming feature; this contract does not invent a universal timeout.

## 4. Initial S1 types

### Vector3

Fields x, y, z: double. The containing field supplies units/frame.

### ImuSample

| Field | Type | Meaning |
|---|---|---|
| meta | SampleMeta | Acquisition metadata. |
| gyro_rad_s | Vector3 | Angular rate in body coordinates. |
| specific_force_m_s2 | Vector3 | Accelerometer specific force in body coordinates. |

Driver/adaptor output is normalized in units/frame. Static sensor calibration/bias removal belongs to Sensing's explicitly documented calibration stage; do not silently perform it both in the driver and estimator. Future online bias estimates must document whether they represent residual bias after static correction. S1 performs no calibration algorithm.

### MagnetometerSample

Fields meta: SampleMeta and field_T: Vector3, in body coordinates. No magnetometer device/model is implemented in S1.

### AttitudeEstimate

Fields meta: SampleMeta, yaw_rad: double and body_yaw_rate_rad_s: double. Yaw is normalized as above. This is an estimated state or an explicitly labeled fixture, not plant ground truth silently fed into estimation.

### OperatingMode

The first source contract contains **Standby** only. Future wheel-speed, attitude and visual-pointing modes are added when their behavior is specified. Do not expose a new wire mode string just by adding an internal enum value.

### TelemetrySnapshot

Fields uptime_ms: std::uint64_t, operating_mode: OperatingMode, attitude: AttitudeEstimate. Default is zero uptime, Standby and unavailable attitude. Add future battery/motor/vision snapshots through a coordinated contract version change.

uptime_ms is time since program startup, supplied by the runtime, not an alias for a sensor timestamp. Snapshot creation receives values explicitly; it does not query a device, network or hidden global clock. A snapshot is coherent for one call; concurrent producer/consumer transport is chosen later.

## 5. Minimal boundary validation for S1

Expose a pure check in `sample_validation.hpp` for an AttitudeEstimate, now_us, current ClockDomain and max_age_us, returning a `DataCheck` outcome. Exact helper function names may be chosen by the Sensing author and documented; field names and meanings above are fixed for this baseline.

Check in this deterministic order:

1. Unavailable validity -> Unavailable.
2. Invalid validity, non-finite yaw/rate, or yaw outside [-pi, pi) -> InvalidData.
3. Mismatched clock domain -> ClockMismatch.
4. timestamp_us > now_us -> FutureTimestamp.
5. now_us - timestamp_us > max_age_us -> Stale.
6. Otherwise -> Usable.

Perform the future-time check before unsigned subtraction. Equality at max_age_us is usable. Fixture and Simulated sources can be usable in their explicitly identified test/simulation context. Hardware authorization is a separate application decision, not inferred from these numerical checks.

This helper does not normalize angles, mutate measurements, choose a timeout, estimate attitude or send telemetry. Its role is to let consumers handle common boundaries consistently.

## 6. Future interfaces: semantics now, implementation later

| Interface | Required semantics before its feature |
|---|---|
| ImageFrame | Capture time, width/height/format, buffer owner and lifetime. |
| VisualObservation | Target found/validity, capture instant and signed angular error. Lost target is distinct from centred target. |
| ControlReference | Active mode, angular/body-rate reference and its validity; the application selects one coherent source. |
| BodyTorqueDemand | Desired reaction torque on body, with explicit units and limits. |
| WheelCommand | Explicit Disabled, MotorTorque or RelativeWheelSpeed request; non-active fields cannot silently select another mode. |
| MotorStatus | Wheel speed relative to body, timestamp, validity and available mode/fault feedback. |
| BatteryStatus | Measured voltage, timestamp and validity; thresholds await hardware/operation specifications. |

Do not pre-implement these types, filters, drivers or modes during S1 simply because their future semantics are listed.

## 7. Mapping to the existing TMTC envelope

| Internal item | Existing wire item |
|---|---|
| AttitudeEstimate.yaw_rad | ATTITUDE_DATA.data.yaw_rad |
| AttitudeEstimate.body_yaw_rate_rad_s | ATTITUDE_DATA.data.yaw_rate_rad_s |
| runtime uptime_ms | SYSTEM_STATUS.data.uptime_ms |
| runtime/operating state | SYSTEM_STATUS.data.mode, using the value agreed with GS/Simulator. |

SampleMeta fields are internal; they are not automatically added to JSON. A telemetry publisher does not convert unavailable/invalid attitude into valid-looking zeros. The Level 0 simulator may emit deliberately injected valid fictitious samples with its agreed SIMULATION status. Actual unavailable-attitude publication/omission policy in the embedded endpoint is decided with GS/Simulator before C2's wire integration.

## 8. Change control

The first implementation must cite this version. Changes to names, meaning, time/sign convention or validity behavior require a short recorded update and consumer review. Adding a private helper is not a contract version change. Wire extensions remain owned by GS/Simulator.
