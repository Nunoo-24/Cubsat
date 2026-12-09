# TMTC ICD v0.8 - motor-poller timing telemetry (additive)

Status: **draft for team review**. ICD means Interface Control Document; this one is additive to ICD 0.2
(envelope, framing, ACK) and ICD 0.3 (`ATTITUDE_3D_DATA`). ACK means acknowledgement. Nothing in 0.2/0.3 changes;
a 0.3 consumer that never sends a 0.5 command sees exactly the 0.3 stream. Source of truth in code:
`tmtc_commands.py` (used by every device and by the Ground Station, GS). Draft revision 2026-11-06: the GS no longer
carries any command that manipulates a simulation, and the vocabulary is device-agnostic (simulator or real cube).

## 1. Scope and honesty
* Any device may implement this command set; the simulator `webcam3d` profile is the reference implementation.
  Every other simulator profile answers 0.5 commands with `ACK accepted=false` + `COMMAND_REJECTED UNSUPPORTED`.
* The GS commands only the cube's own movement and control. Scene edits of a simulation (placing the dark point,
  resetting the plant) are **not** TMTC: they exist only on the simulator's local web page and command line.
* `ACK accepted=true` means the device accepted the command according to its documented semantics. It does **not**
  mean the manoeuvre is finished or hardware acted. In particular, `APPLY_SENSOR_CALIBRATION` and
  `STABILIZATION_COMMAND START` report queued work, not completed application or motion; watch their dedicated
  status records. Other commands retain the ICD 0.2 meaning of validated and applied.
* Gains, limits and presets measured on the simulator apply to a hypothetical plant. They are not tuned values for
  the real cube.
* Malformed or out-of-range payloads are rejected with `ACK accepted=false`; the session stays open.
* Sending a downlink ID (`CONTROL_STATUS`, `CAMERA_DATA`, `CAMERA_FRAME_CHUNK`, `IMU_DATA`, `MAG_DATA`, `BATTERY_DATA`, `SENSOR_STATUS`, `LINK_STATUS`, `MOTOR_SPEEDS`, `MOTOR_DIAGNOSTICS`, `MOTOR_POLL_TIMING`, `MOTEUS_CONFIG_DATA`, `CAPABILITIES`, `COMMAND_REJECTED`, `MOTOR_CHECK_STATUS`, `MOTOR_PULSE_STATUS`, `PID_PRESETS`, `PID_PRESET_STATUS`, `SENSOR_CALIBRATION_STATUS`, `STABILIZATION_STATUS`, `ESTIMATOR_SOURCES_STATUS`) in the command direction
  closes the session (same rule as the other reserved IDs).
* Link: the cube is a TCP server on Wi-Fi, the GS connects to it. Framing, 1024-byte frame limit and sequence rules are
  those of ICD 0.2.

## 2. Commands (Ground Station -> device)
All payloads are JSON objects with exactly the listed fields.

| msg_id | fields (range, unit) | effect |
|---|---|---|
| `SET_CONTROL_TELEMETRY` | `enabled` (bool) | Opt in/out of `CONTROL_STATUS` + `CAMERA_DATA` for **this session**. Default off; resets on reconnect. |
| `GET_CAPABILITIES` | `{}` | Device answers `ACK` then `CAPABILITIES` (section 3). Always accepted by a 0.5 device. |
| `STOP` | `{}` | Emergency stop: zero torque on every wheel, mode `STOPPED`, latched (section 4.1). Does not brake. |
| `HOLD` | `{}` | Hold the current attitude actively (brakes; cancels turn, spin, point-at, search, lock; clears a `STOPPED` latch). |
| `TURN_BY` | `axis` (`YAW`/`PITCH`/`ROLL`), `delta_deg` (-180..180, not 0), `rate_deg_s` (1..90, default 20) | Rotate by `delta_deg` about a body axis (YAW = body Z, PITCH = body Y, ROLL = body X, right-hand rule) relative to the current attitude at no more than `rate_deg_s`, then `HOLD`. |
| `SPIN` | `axis`, `rate_deg_s` (-90..90, magnitude >= 1) | Rotate continuously until `STOP`, `HOLD` or another motion command. The rate is clamped to 80 % of the reference slew limit; `detail` shows the applied rate. |
| `RETURN_TO_ZERO` | `{}` | Slew to the zero attitude, then `HOLD`: yaw = magnetic north (heading 0), roll and pitch = the device's level reference. |
| `POINT_AT` | `azimuth_deg` (-180..180), `elevation_deg` (-90..90) | Point body +X (camera axis) at a world direction. Oracle command: does not use the camera. Optional: a device that cannot do it leaves it out of `CAPABILITIES`. |
| `SEARCH_START` | `pattern` (`YAW_CIRCLE`/`PITCH_CIRCLE`/`COMBINED`), `rate_deg_s` (1..90, default 20), `elevation_deg` (-80..80, default 0) | Spin and search with the camera (section 5). |
| `SEARCH_STOP` | `{}` | Stop searching/tracking and hold (a no-op while `STOPPED`). |
| `SET_CONTROL_GAINS` | any non-empty subset of `kp_nm_rad` (0.005..1.0 N*m/rad), `ki_nm_per_rad_s` (0..0.5 N*m/(rad*s), 0 = PD), `kd_nm_s_rad` (0.005..1.0 N*m*s/rad), `max_torque_nm` (0.001..0.1), `max_reference_rate_deg_s` (1..360), `max_wheel_rad_s` (5..500) | Replace PID (proportional-integral-derivative) gains/limits; omitted fields keep their value; the integral term is reset. |
| `MOTOR_CHECK_START` | `power_percent` (1..50% of the device's configured safe output ceiling) | Hardware-only test: device runs configured motors 1, 2 and 3 in sequence for one second each. The Ground Station starts at 10% and permits increases of at most 10 percentage points after a completed run, with an absolute 50% ceiling enforced by both host and firmware. Device cutoff and progress reports are required; ACK alone does not prove motion. |
| `MOTOR_CHECK_ABORT` | `{}` | Abort an active motor check and command all outputs to zero; the device reports the resulting state. |
| `MOTOR_PULSE_START` | `{}` | Optional isolated one-shot feature. The Cube profile selects one fixed controller slot, current setpoint and 1000 ms duration. The host cannot select a slot, current or duration. The Cube performs full idle/link/battery/fault preflight, refreshes the controller watchdog locally, then stops and confirms fresh idle feedback. No automatic repeat. |
| `MOTOR_PULSE_ABORT` | `{}` | Abort the isolated one-shot pulse and stop the selected output; completion waits for fresh idle feedback. |
| `SET_WHEEL_RPM` | `wheel_index` (integer 1..3), `target_rpm` (finite signed RPM within the advertised profile limit) | Optional direct wheel-speed target. **0 RPM is a velocity reference, not STOP**; use `STOP_WHEELS` for the separate stop operation. Initial commissioning profile permits one wheel at a time; a request for another wheel while one is active is rejected as `NOT_ALLOWED_NOW`. The device applies its configured acceleration and torque limits. A target, including 0 RPM, has a 300 ms host lease: the Ground Station must repeat the same setpoint at least every 100 ms. The Cube refreshes the moteus command locally every 50 ms with a 100 ms controller watchdog; UI timing never drives the controller watchdog. ACK means target accepted, not reached. Measured speed is exclusively `MOTOR_SPEEDS`; mode/fault are in `MOTOR_DIAGNOSTICS`. Missing/stale feedback, a controller fault, measured speed above the device-advertised ceiling, lease expiry, battery critical, or link loss causes STOP and output inhibit. The command is advertised only when the complete physical mapping, output limits, feedback and watchdog profile is verified. |
| `STOP_WHEELS` | `{}` | Request STOP for all wheels enabled by the direct-RPM profile. ACK confirms stop commands were accepted by the local transport, not that the wheels are stationary. Completion must be determined from fresh `MOTOR_DIAGNOSTICS` mode 0 and `MOTOR_SPEEDS` near-zero feedback; missing or late feedback is stop-unconfirmed and output-inhibiting. Advertise only with `SET_WHEEL_RPM`. |
| `GET_MOTOR_FEEDBACK_TIMEOUT` | `{}` | Read the Cube-local maximum age for motor feedback during direct RPM control. The Cube reports the active timeout and supported range in `MOTOR_FEEDBACK_TIMEOUT_STATUS`. |
| `SET_MOTOR_FEEDBACK_TIMEOUT` | `timeout_ms` (integer, device-advertised range; current firmware supports 100–1500 ms) | Set the Cube-local stale-feedback STOP/inhibit threshold for the current boot only. Accepted only when motor output is idle; the Cube returns the applied value in `MOTOR_FEEDBACK_TIMEOUT_STATUS`. Reboot restores the firmware profile default. This changes neither the controller's own watchdog nor the host lease. |
| `GET_MOTEUS_CONFIG` | `wheel_index` (integer 1..3), `parameter` (read-only whitelist) | Read one saved moteus controller parameter using diagnostic `conf get`; answer with ACK then `MOTEUS_CONFIG_DATA` including wheel, node, bus, parameter, raw textual value, and `read_only=true`. Available only when wheel output profiles are disabled. No `conf set`/`conf write` operation is exposed. |
| `STABILIZATION_COMMAND` | Start: `{ "intent":"START", "face":"+X", "origin_axis":"+OX", "pid_preset":"SAFE" }`; stop: `{ "intent":"STOP" }` | Optional Cube-local maneuver interface. A positive ACK means queued/accepted only, never that motion began or the target was reached. START requires Cube-applied calibration, fresh attitude/body-rate input, a named active preset, safe battery state, and a verified actuator profile. Wheel speeds and diagnostics are published for characterization; missing samples do not enter the attitude PID equation, while a controller fault that is reported causes STOP. STOP remains available during a run. Advertise only when the complete handler is wired. |
| `GET_STABILIZATION_STATUS` | `{}` | Optional readback; ACK then `STABILIZATION_STATUS`. |
| `SET_ESTIMATOR_SOURCES` | `gyro_enabled`, `magnetometer_enabled`, `camera_enabled` (bool each) | Configure estimator-input ablations while disarmed only. Defaults are all enabled. ACK is queue acceptance; `ESTIMATOR_SOURCES_STATUS` reports whether the new selection was applied. |
| `GET_ESTIMATOR_SOURCES` | `{}` | Optional readback of the source selection actually in use. |
| `APPLY_SENSOR_CALIBRATION` | Versioned flat payload (schema below) | Optional capability. If advertised, `ACK accepted=true` means the validated transfer was queued for the owner task only. It does not mean estimator reconfiguration has completed, authorize control, or arm actuators. |

#### `APPLY_SENSOR_CALIBRATION` payload schema 1
The payload has exactly these fields; missing, additional, duplicate, wrongly typed, or invalid values are rejected as
`BAD_PAYLOAD`. `schema_version` is integer `1`; `frame` is `CUBE_BODY_SENSOR_TO_BODY_MAGNETIC_NEU`; `units` is `SI`;
`accel_static_correction` and `mag_hard_soft_iron` are both `UNCALIBRATED`. `m00`…`m22` are the row-major elements
of the sensor-to-body 3×3 proper rotation matrix. `gbx`, `gby`, `gbz` are sensor-frame gyro bias in rad/s;
`mrx`, `mry`, `mrz` are the world magnetic reference vector in tesla. The receiver validates finiteness, rotation,
bias, and reference bounds before invoking its optional apply handler.

When the handler accepts the record, the device sends `ACK accepted=true` followed by `SENSOR_CALIBRATION_STATUS`
with `status="QUEUED_FOR_OWNER_TASK"`, the schema version, and `control_authorized=false`. A missing handler returns
`ACK accepted=false` plus `COMMAND_REJECTED` with `reason="UNSUPPORTED"`; a handler rejection also returns a negative
ACK and rejection reason. `APPLY_SENSOR_CALIBRATION` appears in `CAPABILITIES.commands` only when a handler is wired.
The default firmware profile has no handler; this command therefore cannot update calibration unless an application
explicitly installs an owner-task callback.

`STABILIZATION_STATUS.data` contains exactly `state`, `accepted`, `stabilized`, `intent`, `face`, `origin_axis`,
`pid_preset`, and `detail`. States are `IDLE`, `REJECTED`, `QUEUED`, `RUNNING`, `STABILIZED`, `STOPPED`, and `FAULT`.
`stabilized` is true exactly when the state is `STABILIZED`; `QUEUED` means accepted for asynchronous device work,
not completion. An idle response has `accepted=false` and empty intent/face/origin_axis/pid_preset strings. A
`REJECTED` status identifies a request that was not accepted. `STABILIZED` is a continuing hold state and remains
stoppable. Ground Station sends the selected face, origin axis, active Cube preset, and START/STOP intent. The Cube
captures its first fresh calibrated attitude on START and computes the target and control error locally. Ground
Station displays the selection and Cube-reported state; it does not calculate the target attitude or control error.
Firmware advertises stabilization commands only when a configured runtime handler is installed; a handler may still
reject START until its reviewed actuator, feedback, and stop gates are satisfied.

`ESTIMATOR_SOURCES_STATUS.data` contains exactly Boolean fields `gyro_enabled`, `magnetometer_enabled`,
`camera_enabled`, `applied`, and a `detail` string of at most 160 characters. `applied=true` means the owner task has
installed those sources in the live estimator; an ACK or saved selection alone is not sufficient. The Overview
shows three estimator-ablation checkboxes, initially checked, and keeps them disabled unless the device advertises
both source commands. They are locked while stabilization is queued, running, or holding. The Ground Station refuses
to start stabilization until it has an applied source report, gyro propagation is enabled, and at least one of
magnetometer or camera aiding is enabled. Firmware must enforce the same preflight and refuse source changes while
stabilization is active. The installed C8 firmware does not advertise these commands, so the controls stay disabled.

World frame: +Z up; azimuth 0 = world +X (magnetic north on a real cube); elevation positive up. Body +X is the camera
axis (ICD 0.3). On the simulator, commands take control from the browser input of its page; a new browser session
hands control back (`mode = EXTERNAL`).

Removed in this draft revision: `RESET_SIMULATION`, `PLACE_POINT`, `CLEAR_POINT` and the fields `point_placed`
(`CONTROL_STATUS`, `CAMERA_DATA`). They are now unknown IDs (`ACK accepted=false`, no `COMMAND_REJECTED`).

## 3. Downlink (device -> Ground Station)

### 3.1 `CAPABILITIES` (always, right after the ACK of `GET_CAPABILITIES`)
| field | type |
|---|---|
| `device` | `SIMULATOR` or `CUBE` |
| `icd` | text, for example `"0.7"` |
| `commands` | up to 40 command names the device executes (the GS ignores names it does not know) |
| `limits` | object of `name -> [low, high]` that **narrows** the ICD ranges: `spin_rate_deg_s`, `turn_rate_deg_s` are defined; the GS falls back to the ICD range for anything missing |
| `sensors` | list of text, e.g. `["IMU", "MAGNETOMETER"]` for currently valid hardware producers |
| `zero_reference` | `MAGNETIC_NORTH`, `POWER_ON` or `NONE` |
| `camera` | `POINT_ONLY` (detector output, no pixels), `JPEG_CHUNKS` (frame chunks below), or `NONE` |
| `link_loss_action` | what the device does when the session closes: `HOLD`, `STOP` or `NONE` |
| `wheel_indices` (ICD 0.8, optional) | list of direct-RPM wheel indices (1=X, 2=Y, 3=Z) the device permits this session; omitted by older firmware |

When direct RPM is advertised, a device should include `wheel_indices` so the
Ground Station enables only physically configured output slots. For legacy
Cube images that advertise `SET_WHEEL_RPM` without this field, this Ground
Station keeps the known X-only commissioning axis available and disables Y/Z;
unsupported axes must not be inferred from a shared RPM range.

When `SET_MOTOR_FEEDBACK_TIMEOUT` and `GET_MOTOR_FEEDBACK_TIMEOUT` are advertised,
`limits.motor_feedback_timeout_ms` is the supported `[minimum, maximum]` interval.
The GS reads the current value on connect and changes it only after the Cube
acknowledges and reports the applied setting.

The payload must fit the 1024-byte frame. A device that answers `GET_CAPABILITIES` with `ACK accepted=false` is treated
by the GS as `UNKNOWN`: motion and tuning are unavailable until advertised. Discovery, telemetry opt-in and an
attempted STOP remain available; STOP acceptance is not guaranteed. The simulator derives `spin_rate_deg_s`
(80 % of its slew limit) and `turn_rate_deg_s` (its slew limit), both at most 90 deg/s, from its current gains.

### 3.2 `COMMAND_REJECTED` (right after every `ACK accepted=false` of a 0.5 command)
`ref_seq` (the rejected sequence number), `reason`, `detail` (non-empty text, <= 80 chars).

| reason | meaning |
|---|---|
| `UNKNOWN_COMMAND` | reserved for devices that report unknown IDs; the simulator answers unknown IDs with the plain ACK only |
| `BAD_PAYLOAD` | missing, extra or wrongly typed field |
| `OUT_OF_RANGE` | a value outside its range |
| `UNSUPPORTED` | the device or profile cannot do this |
| `NOT_ALLOWED_NOW` | refused in the current state (a latched `STOP`) |

For Cube `SET_WHEEL_RPM` and `STOP_WHEELS` handler rejections, `reason` remains
`NOT_ALLOWED_NOW` for compatibility and `detail` identifies the bounded failing
gate (for example `BATTERY_NOT_CONFIRMED_SAFE`, `MOTOR_STATE_LOCK_TIMEOUT`,
`X_SPEED_SAMPLE_STALE`, `X_CONTROLLER_MODE_NOT_IDLE`, `CAN_SEND_BUSY`, or
`STOP_FRAME_BUILD_FAILED`). These details explain why the command was refused;
they do not weaken the gate or acknowledge a motor command.

`GET_STATUS` and unknown IDs get no `COMMAND_REJECTED`; the ICD 0.2 `ACK` is unchanged.

### 3.3 `MOTOR_CHECK_STATUS` (device -> Ground Station)

The device reports `{state, motor_number, power_percent, detail}`. `state` is
`IDLE`, `RUNNING`, `COMPLETE`, `ABORTED` or `FAULT`. `motor_number` is 1..3 only
while running and 0 otherwise. These reports let the Ground Station distinguish
a sent request from device-confirmed progress. This is a draft contract: the
installed USB diagnostics recorder does not implement or advertise it, and the
simulator deliberately does not advertise physical motor checks.
During a normal wheel stop or an abort/fault stop, `RUNNING` may continue with
`detail` saying fresh stop feedback is pending. `ABORTED` is sent only after
fresh mode-0, current and speed feedback confirms idle. `FAULT` retains the
original fault cause in `detail` and says whether idle feedback was confirmed;
an unconfirmed stop remains a fault. A separate, reviewed coast-down timeout
is required by the physical profile and is disabled by default.

Before a cube advertises `MOTOR_CHECK_START`, it must identify motor channel
order, map percentage to a configured safe output ceiling, verify read-only
feedback/faults, enforce each one-second deadline on-device, and prove abort and
watchdog behavior. The first UI setting is capped at 10%; no start is sent
unless the cube advertises both commands and a `motor_check_power_percent`
safe limit within [1, 50]. The device must independently enforce the same
10-point step rule, resetting its allowed starting power to 10% after reboot.

### 3.3a `MOTOR_PULSE_STATUS` (device -> Ground Station)

The independent one-shot module reuses the bounded status payload shape
`{state, motor_number, power_percent, detail}`. `motor_number` is the configured
slot 1..3 only while `RUNNING` (including stop confirmation); it is 0 for
terminal states. It is an internal slot identifier, not an X/Y/Z axis mapping.
`power_percent` is always 0 for this interface because the command carries a
reviewed fixed current in the Cube profile. `RUNNING` details distinguish pulse
energization from waiting for stop confirmation; `COMPLETE` is emitted only
after fresh mode/current/speed feedback confirms idle. `FAULT` records the
original cause and whether the stop remains unconfirmed. Advertise the two
commands only when the isolated module and its complete reviewed hardware
profile are installed. This command never starts the three-axis sequencer.

### 3.3b `MOTOR_SPEEDS` (device -> Ground Station)

This additive message reports measured wheel output speed independently of the
attitude estimate. It is not a motor command or an RPM setpoint. The payload has
exactly `timestamp_us`, `source`, `wheel_indices`, `sample_timestamp_us`,
`relative_rad_s`, and `valid`. `timestamp_us` is the publication snapshot clock
in microseconds, bounded by the protocol's 53-bit integer limit. `source` is
`HARDWARE` or `SIMULATED`; simulated data never enables physical output.
`wheel_indices` is exactly `[1,2,3]`. The remaining fields are three-element
arrays in that order. Each `valid=true` entry has a finite measured rad/s and a
sample timestamp in `[0,timestamp_us]`. An invalid entry has null speed and null
sample timestamp. Boolean numbers are rejected. The output is at most 10 Hz.
Samples older than the active Cube feedback timeout are invalid (profile default
500 ms; command-enabled firmware may select 100–1500 ms); the Ground Station
also uses the read-back timeout and its receive clock to mark stale/disconnected
readings. Hardware controllers
are independently valid: a reply from one slot remains visible if another slot
times out. An absent, expired, or never-replied slot is null/invalid. The
aggregate `WheelSpeedSample` used by control remains invalid unless all three
slots are fresh, so partial telemetry never passes an all-axis control gate.
Fixture/simulated producers without independent timestamps retain aggregate
validity semantics. No wheel speed is inferred from attitude or commanded
current. Convert output RPM using
`rad/s * 60/(2*pi)` after verifying the output-to-rotor ratio and axis signs.
`MOTOR_DIAGNOSTICS` separately provides per-controller `sample_timestamp_us`,
`controller_valid`, mode, fault, current, voltage, torque, and temperatures.
Its per-controller timestamp is independent of the speed message and is never
refreshed by it. Invalid controller slots use a null timestamp/mode/fault,
`controller_valid=false`, a zero validity mask, and null metrics. Optional
metrics remain independently nullable according to `valid_fields` even when
the controller itself replied. Firmware may include optional
`firmware_version`, a three-element array containing the raw unsigned 32-bit
moteus register `0x101` (major/minor/micro packed as `0xMMmmpp`) or null when
unavailable. The field is read-only diagnostic metadata and does not affect
motor command permissions. For compatibility, the Ground Station accepts
the earlier complete-snapshot schema without the two per-controller fields and
interprets it as all three controllers valid at the message timestamp; revised
firmware always sends the explicit fields.
`MOTOR_POLL_TIMING` is an optional read-only diagnostic downlink emitted at
most once per second after poll activity is observed, even when controller
diagnostics are unavailable. Its `timestamp_us` is the current monotonic
publication time. This lets a client distinguish no polling from unanswered
polls. It keeps poller counters out of the bounded `MOTOR_DIAGNOSTICS` frame.
`data.poll_stats` uses
the same wheel and physical-bus array indexing as the corresponding fields in
that frame, with additional `wheel_reply_latency_count`,
`wheel_reply_latency_sum_us`, `wheel_reply_latency_min_us`,
`wheel_reply_latency_max_us`, and `wheel_reply_latency_last_us` arrays.
Latency is measured from the poller's per-wheel send timestamp to the time the
receive owner processes an accepted reply; it includes driver/task scheduling
delay and is not a hardware CAN timestamp. Count/sum/min/max/last are
cumulative since boot (latency count saturates at uint32 max; latency sum
saturates at uint64 max); clients can difference count and sum across messages
for a window mean. This record never commands a motor and is not used as a
control input.
Firmware may additionally include `poller_calls`, `poller_state`, and
`poller_fault`; the latter two are ordinal `MotorPollState` and
`MotorPollFault` values, with 255 meaning unavailable. `poll_stats` contains
lifetime uint32 counters for per-wheel query attempts, successful sends,
send-busy/send-error/encode-error outcomes, accepted replies, response
timeouts and decode errors, plus per-CAN-bus receive errors, FIFO overflow
events, drained frames and unmatched frames. Wheel arrays use X/Y/Z order; bus
arrays use physical bus indices 0/1/2. Older firmware may omit these fields.
Firmware may also report `bus_tx_error_count`, `bus_rx_error_count`,
`bus_error_status`, `bus_tx_fifo_status`, `bus_diagnostic_valid`, and
`bus_diagnostic_timestamp_us` in `poll_stats`. These are read-only snapshots
of MCP2518FD CiTREC and TX FIFO status registers, sampled at most every 250 ms.
The status values are raw driver register flags; timestamps are Cube monotonic
microseconds, or zero when no valid sample exists. Older firmware may omit them.

### 3.3c `MOTOR_FEEDBACK_TIMEOUT_STATUS` (device -> Ground Station)
Returned after `GET_MOTOR_FEEDBACK_TIMEOUT` or an accepted
`SET_MOTOR_FEEDBACK_TIMEOUT`:

| field | type | meaning |
|---|---|---|
| `timeout_ms` | integer | Current Cube-local maximum age for motor feedback |
| `minimum_ms`, `maximum_ms` | integer | Supported range advertised in `CAPABILITIES.limits.motor_feedback_timeout_ms` |
| `applied` | Boolean | `true` for a successful setting change; `false` for a readback |

The GS uses this readback value for motor telemetry LIVE/STALE labels,
RPM-plot gaps and its timed-run freshness checks. The Cube applies the same
value to per-wheel motor sample validity and the direct-RPM/sequential-check
STOP/inhibit watchdog. The separate one-shot motor-pulse profile is not changed
by this command. The timeout is volatile and resets to the firmware profile
default on reboot. The moteus controller watchdog and host command lease remain
independent.

`GET_MOTEUS_CONFIG` accepts exactly one parameter from this whitelist:
`servo.max_velocity`, `servo.max_velocity_derate`,
`servo.default_velocity_limit`, `servo.default_accel_limit`,
`servo.max_current_A`, `servo.default_timeout_s`, `servo.timeout_mode`, or
`servo.timeout_max_torque_Nm`. Values are returned as raw controller text;
the Ground Station and Cube do not infer units or treat a missing value as a
verified limit. The read-only transaction temporarily pauses the shared CAN
poller and resumes it with a new feedback epoch. Use it only with output
profiles disabled and re-establish fresh telemetry afterward.

### 3.4 `CONTROL_STATUS` and `CAMERA_DATA`, only after `SET_CONTROL_TELEMETRY enabled=true`
Each publication uses consecutive `seq` values. The `ATTITUDE_DATA` and
`ATTITUDE_3D_DATA` pair is emitted together when both projections are usable.
Raw sensor samples and optional image chunks are emitted when new data is
available; they do not depend on an attitude estimate.

`CONTROL_STATUS` data:

| field | type |
|---|---|
| `mode` | `EXTERNAL` (browser/idle), `HOLD`, `POINT`, `SEARCH`, `LOCKED`, `TURN`, `SPIN`, `RETURN`, `STOPPED` |
| `detail` | non-empty text, <= 80 chars |
| `search_pattern` | pattern while searching, else `NONE` |
| `point_visible`, `wheel_limited` | bool |
| `gains` | object with the six `SET_CONTROL_GAINS` fields (the values actually active) |
| `error_rad` | angle between the attitude and the control reference (>= 0) |
| `requested_motor_torque_nm` | 3 numbers |

`CAMERA_DATA` data: `width`, `height` (int), `hfov_deg`, `point` (`{"x_px","y_px"}` inside the frame, or **`null` = nothing
detected** - the only nullable value in the ICD). This is the detector result, not an image: the 1024-byte frame limit
rules out pixels in this message. The GS redraws the frame and labels its orientation grid as computed from the
attitude quaternion. `CAMERA_FRAME_CHUNK` below is an optional additive pixel stream.

`IMU_DATA` and `MAG_DATA` are additive raw-sensor diagnostics used by Ground
Station plots and three-face calibration. They are published only for a new,
valid hardware sample; missing/invalid samples are omitted, never sent as
zero-filled values. Sensor vectors remain in sensor axes so the GS can solve
the sensor-to-cube mounting rotation.

| message | fields |
|---|---|
| `IMU_DATA` | `timestamp_us` (uint64 monotonic acquisition time), `gyro_rad_s` (3 finite numbers), `specific_force_m_s2` (3 finite numbers) |
| `MAG_DATA` | `timestamp_us` (uint64 monotonic acquisition time), `field_T` (3 finite numbers) |
| `BATTERY_DATA` | At 10 Hz when D0 ADC is enabled: monotonic `timestamp_us`; `event` (0 accepted, 1 not configured, 2 ADC read error, 3 below range, 4 above reliable range, 5 implausible, 6 out of order); `available`; `voltage_V` and `raw_voltage_V` (nullable unless accepted); `adc_pin_mV` (nullable unless ADC read succeeded); `low_warning` (Cube-local recoverable 6S warning); `warning_threshold_V` (22.8 V pack = 3.8 V average/cell); `critical_shutdown` (active actuator-inhibit state); `critical_shutdown_threshold_V` (21.0 V pack = 3.5 V average/cell); `cell_count` (6); `average_cell_voltage_V` (nullable unless accepted, pack voltage divided by six); `cell_voltage_is_average_estimate` (always true because the Cube measures only pack voltage); `warning_debug` (assert debounce progress/count plus buzzer initialization, SOS element counts, GPIO pad readback, and GPIO API errors). GPIO readback is firmware-observed pad state, not acoustic confirmation. Warning asserts at or below 22.8 V continuously for 1 s and clears at or above 23.4 V continuously for 3 s. Critical activates on the first accepted sample at or below 21.0 V, stops/inhibits configured actuator paths, and keeps the Cube awake. It clears after fresh accepted samples remain continuously above 21.0 V for 1 s and the configured STOP path confirms its stop state; invalid samples and gaps over 250 ms restart the dwell. It does not enter ESP deep sleep or electrically disconnect power. Explicit STOP/abort and read-only queries remain available. The D0 divider values over 2750 mV at the ADC pin are flagged rather than extrapolated. |
| `SENSOR_STATUS` | Every 1 s: `imu`, `magnetometer`, and `battery` objects contain `init` (0 not configured, 1 ready, 2 invalid config, 3 bus/driver error, 4 wrong identity/address, 5 register readback mismatch), `last_read` (0 no sample yet, 1 sample, 2 no fresh sample, 3 bus/driver error, 4 invalid/range rejected), and saturating uint32 `samples`, `not_ready`, `bus_errors`, `invalid` counters. `imu_init_stage` identifies the MPU reset/identity/configuration step. `mpu_probe_68` and `_69` report `i2c_status` (0 ACK, 1 NACK, 2 timeout, 3 other error, 255 not probed) and WHO_AM_I byte (255 means unavailable). `mcp_spi` reports status (0 not probed, 1 reads completed, 2 SPI setup failed, 3 register read failed), raw `devid` (255 unavailable; 0 is normal for MCP2518FD), and raw OSC/CiCON registers. Optional RAM diagnostics include `ram_test_status` (0 not run, 1 pattern test and restoration passed, 2 initial read failed, 3 test write failed, 4 test read failed, 5 test mismatch, 6 restore write failed, 7 restore read failed, 8 restore mismatch), `ram_test_readback`, and `ram_restore_readback`. The runtime preserves the original scratch word and reports restoration separately. Successful SPI transfers with zero/all-ones OSC and CiCON remain ambiguous and do not claim controller presence. The probe sends no CAN frames. The additive `can` object reports `init_attempted`, configured `bus_count`, `bus_count_valid`, `spi_host_ready`, `bus_ready_mask`, `bus_init_stage` (one item per physical bus slot: 0 not attempted, 1 invalid bus count, 2 SPI host initialization failed, 3 chip-select registration failed, 4 MCP2518FD/CAN initialization failed, 5 ready), and `motor_poller_ready`. A ready bit means the firmware initialized that MCP2518FD, not that a moteus controller replied. |
| `LINK_STATUS` | Every 1 s on USB and Wi-Fi TMTC: `state` (0 Wi-Fi unavailable, 1 connecting/disconnected, 2 associated without IPv4, 3 connected with IPv4), nullable `rssi_dbm`, nullable `ipv4`, nullable `disconnect_reason` (last ESP-IDF/IEEE 802.11 disconnect reason code; cleared after association), nullable `startup_error` (1 NVS, 2 netif, 3 event loop, 4 station interface, 5 hostname, 6 Wi-Fi driver, 7 invalid build credentials, 8 missing saved profile, 9 incomplete saved profile, 10 storage mode, 11 Wi-Fi handler, 12 IP handler, 13 station mode, 14 profile apply, 15 Wi-Fi start), and `startup_attempted` (whether Wi-Fi initialization ran). It excludes SSID and credentials. |

Availability rules of ICD 0.2/0.3 apply (no data / stale after 500 ms of local receive age / disconnected).

### 3.5 `CAMERA_FRAME_CHUNK` (additive JPEG pixel transport)

The 1024-byte NDJSON frame limit cannot carry a JPEG image in one message.
Implementations that need actual pixels may publish bounded chunks as separate
`CAMERA_FRAME_CHUNK` downlinks. This message is additive: metadata-only devices
continue to use `CAMERA_DATA` and advertise no pixel stream.

| field | type / range | meaning |
|---|---|---|
| `frame_id` | uint32 | Frame sequence, unique among in-flight frames |
| `timestamp_us` | uint64 | Camera capture time on the device monotonic clock |
| `width`, `height` | integer, 2..640 | Original JPEG dimensions |
| `chunk_index` | integer, 0..`chunk_count`-1 | Zero-based fragment order |
| `chunk_count` | integer, 1..512 | Total fragments in this frame |
| `frame_bytes` | integer, 4..180000 | Exact reassembled JPEG size |
| `crc32` | uint32 | CRC-32 of the complete JPEG byte stream |
| `jpeg_b64` | base64 text, decoded chunk <=510 bytes | Fragment payload |

The Ground Station accepts at most three incomplete frames and expires them
after two seconds without a fragment. It rejects inconsistent metadata,
conflicting duplicate chunks, excess dimensions/size, invalid base64, wrong
length/checksum and non-JPEG start/end markers. Devices should send chunks in
order and abandon a frame if a newer capture makes it stale. `CAMERA_DATA`
remains the detector output and is not inferred from chunk receipt. This is a
Ground Station receiver contract; firmware production and physical Wi-Fi
acceptance remain separate work.

## 4. Motion behaviour

### 4.1 Emergency stop
`STOP` commands zero wheel torque every control tick and sets mode `STOPPED`. It does **not** brake: the body keeps its
angular velocity (momentum is conserved); `HOLD` is the braking command. `STOP` is accepted in every mode and is
idempotent. While `STOPPED` the device refuses `TURN_BY`, `SPIN`, `RETURN_TO_ZERO`, `POINT_AT`, `SEARCH_START` with
`COMMAND_REJECTED NOT_ALLOWED_NOW`. `SEARCH_STOP` is accepted as a no-op, `HOLD` clears the latch, `SET_CONTROL_*` and
`GET_CAPABILITIES` are always accepted. On the simulator a new webcam session on its page does not clear the latch (the
event is dropped); a simulator scene reset recreates the plant and does clear it.

### 4.2 Turn, spin, return
* Each is a reference-trajectory generator feeding the rate-limited PID controller; the integral term resets on every
  motion command. A new motion command replaces the running one.
* `TURN_BY` (mode `TURN`) and `RETURN_TO_ZERO` (mode `RETURN`) complete when the attitude error is below 2 degrees and
  the body rate below 0.02 rad/s, then the mode becomes `HOLD` ("Turn complete" / "Zero reached").
* `SPIN` (mode `SPIN`) advances the reference at the applied rate; `wheel_limited` shows a saturated wheel. If the
  wheels cannot deliver the rate, the reference stops advancing once it leads the body by 2 rad, so the body spins as
  fast as it can instead of swinging back and forth.
* Zero reference: the original magnetometer-only design assumed magnetic north for yaw and a device-level reference
  for roll/pitch. The integrated firmware also includes an IMU driver; the real calibrated reference is a separate
  commissioning requirement. The simulator's zero is the identity attitude (heading world +X, level).

### 4.3 Link loss
When the session closes (for example a Wi-Fi drop) while the device is in `TURN`, `SPIN`, `RETURN`, `SEARCH`, `POINT`
or `LOCKED`, it enters `HOLD` (`link_loss_action = HOLD`). `STOPPED`, `HOLD` and `EXTERNAL` stay as they are. A
reconnecting session starts with telemetry opt-in off and does not resume any motion.

Detection of a lost link: a clean TCP close is seen at once (the HOLD can follow up to 2 s later while the server drains
pending output). A half-open link, where Wi-Fi vanished without a TCP close, is only detected by TCP keepalive: the
simulator probes after 5 s idle, every 2 s, 3 misses, so the cube can keep moving for about 11 s. A firmware must
implement an equivalent bounded timeout; it is not specified by TCP alone.

## 5. Search and lock behaviour
* `YAW_CIRCLE`: camera axis circles the **vertical** axis at the commanded elevation.
* `PITCH_CIRCLE`: camera axis circles a **horizontal** axis through the zenith (vertical great circle at the heading it
  had when the search started).
* `COMBINED`: alternates one yaw circle and one pitch circle until stopped or locked.
* Each leg first slews to its start pose, then sweeps at `rate_deg_s`, never faster than 80 % of the reference slew
  limit.
* The cube locks (`mode = LOCKED`) the first time the camera detects the point and then tracks it through the camera. If
  the point is unseen for 1.5 s it resumes the search.
* Coverage: a yaw circle sees +-41 degrees around its elevation; a pitch circle sees +-50 degrees around its plane.
  `COMBINED` therefore finds points that either circle alone misses. With no point in view the search never locks.
* Integral term: accumulates only near the reference (< 0.5 rad), while the reference is not slew-limited and no wheel is
  at its limit; bounded to half the torque limit.

## 6. Compatibility
* Older Ground Stations ignore unknown downlink IDs (ICD 0.2) and never opt in, so nothing changes for them.
* This 0.5 text is an unadopted draft: removing `RESET_SIMULATION`, `PLACE_POINT`, `CLEAR_POINT` and `point_placed`, and
  extending the `CONTROL_STATUS` modes, needs no migration shim. A consumer built against the earlier draft must drop
  those fields.
* Simulator flags: `--tracking-ki` sets the initial integral gain (default 0); `--scene-point AZ,EL` places the dark
  point at start (simulator scene, not TMTC).

## 7. Relationship to ICD 0.4 and to the firmware (status of main at merge commit 78c4009)

* **ICD 0.4** (C6 operating-state reporting) is a different, already merged revision: it only extends the strings of
  `SYSTEM_STATUS.mode` (`STANDBY`, `WHEEL_SPEED`, `BODY_RATE`, `ATTITUDE`) and states that `GET_STATUS` stays the only
  wire command. This 0.5 draft builds on it and does not change it. The two "modes" are different things:
  `SYSTEM_STATUS.mode` is the effective operating mode of the control application (torque permission), while
  `CONTROL_STATUS.mode` (`HOLD`, `TURN`, `SPIN`, ...) is the state of this command layer. The Ground Station shows
  both and displays the `SYSTEM_STATUS.mode` string verbatim.
* **What the firmware does today:** the portable C++ session (C2) accepts `GET_STATUS` only. Compiling that session
  and sending every 0.5 command to it gives `ACK accepted=false` for each one and keeps the session open, so a Ground
  Station connected to the current firmware shows attitude and status, marks control as unavailable and cannot move
  the cube. This is the intended safe default until the points below are agreed.
* **Open points for the firmware owners** (C6/C8 documents: no approved remote arm command, torque only after an
  explicit Arm with a valid lease, hardware-origin configuration cannot be armed yet, strictly increasing reference
  sequence, "network command authorization ... must be coordinated in the transport delivery"):
  1. Authorization and arming over the network: which message arms, who may send it, how the Ground Station learns the
     arm state (today only through the effective mode).
  2. Reference lease: C6 stops and latches when a reference expires. `SPIN`, `HOLD` and search then need periodic
     renewal by the device or a defined lease length; `STOP` should map to disarm plus the latched-stop semantics.
  3. Mapping (proposal): `STOP` -> disarm / latched stop; `HOLD`, `TURN_BY`, `RETURN_TO_ZERO`, `POINT_AT` -> Attitude
     goal; `SPIN` -> BodyRate goal; `SEARCH_*` -> C9 visual control; `SET_CONTROL_GAINS` -> C4/C5 gains within the
     configured guards (the guards are never exceeded; out-of-range values get `COMMAND_REJECTED`).
  4. Replay and session semantics for commands (sequence handling across reconnects) and link-loss timeout (section 4.3).
