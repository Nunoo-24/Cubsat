# Cube-local +Ox stabilization implementation plan

**Goal:** implement, deploy, measure, and iterate a +Ox attitude-stabilization
test that runs entirely on the Cube. The Ground Station (GS) requests START or
STOP and displays status/measurements. It does not calculate attitude error,
PID output, or motor commands.

**Hardware scope:** all three reaction wheels are available to the Cube-local
controller. Each control cycle considers X, Y, and Z attitude/rate error and
commands a coordinated three-wheel RPM vector. The Ground Station only starts,
stops, and observes the Cube-local loop. This is different from the existing
manual one-wheel-at-a-time RPM check.

**Current implementation baseline:** portable S3 sensing/MEKF, C3 actuator
allocation/guards, C4 wheel-speed PI, C5 attitude/body-rate control, C6 guarded
control application, a `LocalAttitudeStabilizer` coordinator, TMTC request/status
types, a `StabilizationRuntime`, and a `MoteusStabilizationOutput` adapter
already exist. Host tests and simulator runs exist. The remaining work is to
close hardware evidence, verify or complete runtime integration, and safely
commission the path. Do not replace these modules with a second implementation
before auditing current source.

The historical [C10 readiness record](C10_READINESS.md) lists physical output,
calibration, timing, and hardware acceptance questions. The operator's current
direction is to proceed with the first implementation and supervised telemetry-
led iteration rather than require every historical evidence item to be closed
before building. Preserve actual fault stops, watchdogs and the agreed command
ceilings; record unresolved items and treat them as blockers only if they cause
an observed unsafe condition or prevent the candidate from operating safely.

## Operator direction: implementation and first live iteration — 2026-12-08

This section records the operator's latest direction and supersedes earlier
torque-loop assumptions and any wording that treats the requested ceilings as
a reason to stop software implementation:

- Develop in the isolated `_OX_progress` copy from the working three-motor
  manual-control snapshot. Reuse its firmware, board configuration, sensor and
  telemetry paths, and known RPM-to-moteus command path. Do not create a second
  firmware stack or patch a prebuilt binary.
- Add +OX as a Cube-local feature. The Cube reads calibrated IMU attitude/rate,
  computes attitude error and a three-axis PID result in RPM, then sends one
  coherent three-wheel RPM vector through the existing motor conversion/CAN
  path. Wheel speeds/diagnostics remain separate characterization telemetry;
  they do not enter the attitude PID equation. Any reported controller fault
  still stops the run. Manual single-wheel commands and stabilization remain
  mutually exclusive at the Cube command owner.
- Reuse the existing PID preset storage/selection workflow where practical,
  with stabilization gains interpreted only in RPM-domain units. Torque is
  not the PID output. Use the already available preset as the initial set of
  gain numbers; do not transfer their old torque units or add a new torque
  controller. The GS may inspect/select/edit/save a preset while the Cube is
  disarmed; Cube firmware owns the active gains and calculation. No GS gain
  streaming or per-cycle motor refresh is part of the loop. Run and analyze up
  to five iterations; if they do not make progress, provide a working GS
  preset editor/status path so the operator can tune and report a preset that
  works.
- Use the operator-confirmed virtual calibration and wheel mapping as the
  initial coordinate/sign map: physical Cube +X is to align with virtual
  reference +OX. Confirm signs from the first bounded telemetry run, but do
  not treat a new profile reconstruction exercise as a prerequisite.
- The earlier 6,000 RPM ceiling has been superseded by the user's latest
  instruction: set the advertised and enforced command limit to ±3,000 RPM so
  it matches the GS capability limit. Retain the accepted 0.05 N·m velocity
  command ceiling. This RPM value is a firmware command bound, not a verified
  controller-side speed clamp. Keep fault handling, watchdogs, and STOP active.
- When the first implementation is ready, make a clean firmware build from the
  progress copy, verify the Cube's live application state, prepare rollback,
  and flash the candidate over the application currently installed. The latest
  operator-provided USB probe advertises `SET_WHEEL_RPM`, which indicates the
  manual-control app was running when that probe was captured; older notes
  calling the diagnostic app current are stale unless a later flash occurred.
  Preserve the verified recovery image and NVS; “clean the Cube” means replace
  the installed app with the candidate, not erase calibration or NVS.
- Capture a Cube-side timestamped controller trace and Ground Station evidence.
  Record accepted START/first fresh attitude as `t0`; first run and log for up
  to one minute to understand behavior and begin PID tuning. Abort sooner on
  an actual fault, divergence, stale required input, or limit violation. Review
  response, overshoot, drift, wheel RPM, applied command, saturation, loop
  timing and stop behavior, then change one identified factor and repeat. The
  four-second requirement is the final performance goal, evaluated after the
  loop is behaving reliably; it is not the purpose or pass condition of the
  initial one-minute characterization run.
- Simulation, native checks and read-only probes support implementation and
  diagnosis; they are not prerequisites that must all pass before building the
  first version. Likewise, shadow mode is optional and is not a deployment
  gate. The intended progression is implement -> clean build -> flash -> run
  locally on Cube -> capture telemetry -> analyze -> iterate.

The calibrated Cube attitude mapped into the GS virtual reference defines the
initial +X-to-+OX target and lets the operator inspect the estimated motion.
Because that view is based on the Cube's own sensor/calibration stream, label
it as estimator/virtual-frame evidence, not independent attitude truth. The
first implementation and one-minute tuning run can proceed with that evidence;
record the limitation and use external truth only if it becomes available.
Keep supervised-test conditions, local watchdog and fault-stop behavior, and
the final project acceptance criteria visible in the run record.

### Motor command semantics clarified

Stabilization needs a speed-reference operation distinct from the manual UI's
operator STOP action. The PID output is the requested wheel RPM target; zero
RPM is a valid target and must not be interpreted as STOP or as a disabled
transport. The shared Cube motor-control layer should therefore distinguish
(a) setting a wheel RPM reference, including zero, from (b) explicitly
stopping/disabling outputs. Stabilization uses the existing working RPM
conversion and CAN sender through the RPM-reference operation; the manual UI
retains its explicit STOP behavior. This is the intended behavior; no separate
operator decision is needed on the zero-RPM meaning.

## Latest implementation/build evidence — 2026-12-08

The progress-copy implementation now follows the RPM-domain design described
above. The portable Cube controller is in
`Cube_Firmware/components/adcs_core/include/adcs/local_rpm_attitude_stabilizer.hpp`;
its runtime and adapter route all three references through the existing RPM
velocity sender. It captures the current calibrated attitude on START and
constructs the +X-to-+OX target from that orientation, so the intended target
is the relative +OX alignment while preserving the operator's initial roll.
The output PID is in RPM units; 0 RPM is a velocity target, while STOP is the
separate explicit all-wheel stop. Wheel feedback and diagnostics are checked
for each active loop, and invalid input/output/timing leads to a fault and
all-wheel stop request.

The Ground Station now edits/selects named RPM gain presets only while the Cube
is idle, displays the active preset, and presents Cube stabilization status.
The Cube stores/owns the selected preset and logs one-second `OX_PID` samples
with monotonic time, elapsed time, attitude error, body rate, measured RPM,
requested RPM and saturation. The default is seeded only when no valid preset
exists; the implementation does not erase NVS. A schema-1 preset's gain numbers
are mapped to the RPM-domain fields according to the operator's direction to
reuse the existing numbers as the initial values; they are not physically
equivalent torque gains.

ESP-IDF v6.1.1 build succeeded with the staged private profile and sdkconfig.
The final image is `chat_outputs/ox-rpm-candidate/build/cube_adcs.bin`,
1,207,024 bytes, SHA-256
`d85d5fff084e925acd70da1a6a97bbe3e32fa7cba2ea2d9f0b7257f995d529be`.
The final build also logs whether START was rejected by battery safety, runtime
configuration, lock contention, or controller preflight; three focused native
tests passed after adding those logs.
The first flashed build did not advertise stabilization because the staged
5-second stop-confirm timeout exceeded the existing adapter's 1-second limit.
The profile was corrected to 1 second, rebuilt, and the final candidate was
flashed app-only at `0x20000`; esptool verified the write and reset.
The staged profile sets 6,000 RPM and 0.05 N·m velocity-command ceilings and
configures the three-wheel candidate. This profile is a reconstruction from the
progress-copy hardware baseline and operator-confirmed mapping/calibration; it
is not an extracted image identity or a byte-identical proof of the profile
used to make the currently installed firmware. The code has not been flashed.

Private rollback material is staged and verified: full-flash SHA-256
`69a0ff3bfb2e590870557432486558317ee037363de6c22c565367d948b7cdad`; extracted
NVS slice SHA-256
`76e327043480d4366113932f03305898532fb51421fa658165c5614a7d1b14fc`. Files
are mode 0600. The deployment procedure remains application-only at `0x20000`
with NVS preserved.

Native build completed. The five focused tests for RPM stabilization,
runtime, motor RPM routing, moteus adapter and TMTC session pass. The full
native CTest suite passes 84/84 (85.34 s). The first run exposed a stale test
expectation that treated 3,000.1 RPM as malformed even though the command
schema permits up to 6,000 RPM and the handler enforces a lower profile limit
as `OUT_OF_RANGE`; the test was updated to reflect that distinction. This
software evidence does not demonstrate physical stabilization.

Elevated command access was needed because the default sandbox could not see
`/dev/ttyACM0`; elevated esptool then flashed only the app partition and
verified its data hash. The corrected image advertises `STABILIZATION_COMMAND`
and `GET_STABILIZATION_STATUS`. GET_PID_PRESETS confirms `BALANCED` active
with gains [0.08, 0.0, 0.06] and zero corrupt records. The firmware seeded
that default preset because the pre-goal NVS had no PID record. NVS was never
flashed or erased, but its final post-boot hash differs from the pre-goal hash
because the preset was added: `e3084a2d28daeb51a15999e9486073752290edfc40f20e65a14295d5e80bdf13`.
Postflash read-only telemetry shows CAN initialized on all three buses, battery 24.82 V without
critical shutdown, but 0/90 valid speed samples on every wheel and no motor
diagnostics (zero accepted poll replies in the captured sample). One +X-to-+OX
START request was rejected (`NOT_ALLOWED_NOW`); the response detail is generic
and stabilization stayed IDLE. No RPM/STOP motor target was sent, and no
one-minute run occurred. Preserve this distinction in reporting: the feature
is flashed and advertised, but the live control loop has not been started or
physically validated. Full record:
`chat_outputs/ox-rpm-candidate/live-commissioning-2026-12-08.txt`.

## Current implementation and hardware status — 2026-12-08

- The known working factory application is confirmed by readback: its exact
  1,198,720-byte image matches SHA-256
  `bccd4bf4c4279d857a525e49c003c75755b93fac7f669b9b9c77d3287db0ff7c` at
  offset `0x20000`. It advertises manual RPM only; it does not advertise
  stabilization START/STOP. The newer stabilization build remains unflashed.
- A historical 60 s read-only capture showed intermittent Z CAN feedback (170
  accepted of 371 queries; 198 timeouts); a later short probe returned valid
  samples for all wheels. The operator considers this a future improvement,
  not a reason to block first implementation or a supervised initial run.
  Record freshness during each run and stop if a required channel becomes
  stale or a real control fault occurs.
- The guarded stabilization branch contains a fail-closed current/thermal
  diagnostic gate. Its behavior must be reviewed in the progress copy so a
  missing/untrusted diagnostic field does not silently report a healthy motor;
  the operator has said the historical 0 °C temperature value is a future
  improvement, not a reason to stop progress. Keep explicit moteus faults,
  command bounds, watchdogs and stop handling active, and log the temperature
  signal during first runs. Do not invent a temperature measurement or hide a
  reported controller fault.
- The current requested RPM command ceiling is ±3,000 RPM, superseding the
  earlier 6,000 RPM decision so the Cube and GS agree. Keep the 0.05 N·m
  velocity-command ceiling. This software ceiling is not a verified independent
  hardware speed clamp.
- Fresh full-flash backup is private and owner-only; its NVS slice is preserved
  and has a different digest from older 2026-12-07 snapshots. Use the fresh
  backup as the current exact rollback baseline; do not erase or replace NVS.
- Measure wheel response, estimator behavior, output/stop behavior and loop
  timing as part of the planned first-run iteration. Use the operator-confirmed
  virtual calibration and wheel map as the starting configuration; use
  telemetry to detect a wrong sign, stale feedback, fault or unsafe behavior.
  Do not keep all outputs disabled solely because the older readiness list is
  incomplete.
- ESP-IDF v6.1.1 rebuilt the current guarded source against the reconstructed
  profile. The private unflashed candidate is 1,212,016 bytes, SHA-256
  `af521f0f08b1378c198463a4fd99cdd48a54a991498bbbb1747b21ad5fba3b78`; its
  image checksum and appended validation hash pass. The profile's stabilization
  and stabilization-output settings remain empty. This confirms firmware
  integration compiles, not that the candidate matches the assembled Cube or
  is ready to deploy.

## 1. Definition of success

The test is successful only when all of the following are true:

1. A GS START request selects the named +Ox test target and PID preset. The
   Cube validates readiness and reports asynchronous state transitions.
2. The Cube’s own fresh calibrated S3 attitude and body-rate estimate drive the
   local C5/C6 control calculation. Wheel RPM is observed separately and does
   not gate the IMU-to-RPM equation. No GS timing, computation, or command
   refresh is needed to keep the control loop running.
3. The Cube sends a coherent, bounded output request for all three wheels via
   the reviewed physical adapter. The motor map, signs, feedback channels and
   fault states are correct for this assembled board.
4. Cube calibrated attitude telemetry, interpreted in the operator-confirmed
   virtual reference frame, shows that the +Ox target and stability criteria
   are met for the agreed dwell time. The operator has no separate independent
   attitude-truth sensor; label this result estimator-based, not independently
   measured.
5. Normal stop, emergency/abort, loss or staleness of required IMU input,
   reported controller fault, battery critical, scheduling overrun, link loss,
   and actuator write failure each reach the agreed safe state. Missing wheel
   feedback is marked invalid in characterization data; it is not substituted
   with a zero reading. An accepted command or `STABILIZED` status alone is
   not proof of correct physical motion or stop.
6. Results are repeatable across runs and include raw data, source/profile
   versions, gains, measured timing, failures and explicit acceptance decision.

Before tuning begins, define the test frame and numeric acceptance limits. The
course roadmap lists attitude error `<2°` and drift `<2°/min` for Level 2, and a
45° step settling within `±1°` for Level 3. Treat these as course criteria to
confirm against the instructor/test setup, not as already accepted +Ox test
limits. For this test also specify settling band, rate band, dwell, overshoot,
initial condition, disturbance size, actuator bounds and stop criterion. Do not
invent a hardware threshold from simulator fixtures.

## 2. Current software and integration audit

Start by tracing the current code paths and recording what is already complete.

| Responsibility | Existing project code/document | Plan action |
|---|---|---|
| Sensor acquisition/calibration/attitude | S2/S3; `S3_CALIBRATION_AND_ESTIMATION.md` | Reuse the estimator; verify its input source, calibration application, body frame, age/uncertainty and hardware timing. |
| Wheel mounting and torque allocation | C3; `actuator.hpp`, `motor_mounting.hpp` and related controller code | Verify the physical `A` matrix, signs/scales and allocator mapping; retain single sign conversion. |
| Wheel velocity controller | C4; `wheel_speed_control.hpp` | Keep for wheel-speed characterization/manual mode. Do not assume it should sit inside the attitude loop. |
| Attitude and body-rate loop | C5; `body_control.hpp` | Reuse as the outer attitude/rate law and torque request, after code/config review. |
| Mode, target, limits and arming | C6; `control_application.hpp`, `local_attitude_stabilizer.hpp` | Reuse its Standby/arm/fault semantics; keep Hardware arming disabled until all physical gates pass. |
| Physical CAN-FD/moteus | C7; `MoteusStabilizationOutput` | Verify against actual board/controller and prove all-wheel write/stop/readback behavior. |
| Device runtime and command handling | C8; `StabilizationRuntime`, `esp_runtime.cpp` | Trace construction, owner task, locks, telemetry, link-loss and battery handling. Confirm that there is exactly one control owner. |
| GS request/status | `STABILIZATION_COMMAND`, `GET_STABILIZATION_STATUS`; GS `ground_station_controller.py` and `stabilization_controls.py` | Reuse where possible. Keep GS as start/stop/status and display only. Preserve capability gating. |
| Plant and control simulations | `Simulator/dynamics/three_axis.py`, `Simulator/pointing3d.py`, compiled C4/C5/C6 plant tests | Reproduce and extend with identified parameter ranges, disturbances, actuator limits, sampling and dropouts. Label it simulation. |

The TMTC ICD already defines `STABILIZATION_COMMAND` with a START request
(`face: "+X"`, `origin_axis: "+OX"`, `pid_preset`) and STOP, plus
`GET_STABILIZATION_STATUS`. ACK means queued/accepted work, not control start or
physical success. The GS currently has a face/axis picker and STABILIZE control;
its controller issues STOP when the same active target is selected again.
Check whether a separate explicit stop button and continuous status rendering
are needed for clear operation. Do not add a high-rate setpoint/control stream
from GS.

The firmware runtime docs say the handler can be polled by a serialized 100 Hz
device owner, while also stating no accepted physical profile currently
provides all required bus timing, mapping, limits or stop evidence. Keep control
local; use the existing owner only if timing measurement proves the network
workload cannot delay the control deadline. Otherwise move periodic control to
a dedicated high-priority firmware task and let TMTC enqueue typed actions into
its bounded mailbox. Never run the feedback law in the socket callback or GS.

## 3. Phase plan and gates

### Phase 0 — Freeze the test contract

**Work**

- Confirm exactly what “+Ox” means in the experiment: the Cube +X body face
  points along the selected origin/world +OX reference, with a stated roll
  policy. Confirm initial pose, allowable gimbal position, target reference,
  and whether this test starts from an existing alignment or includes a
  commanded attitude step.
- Agree acceptance numbers for angle error, angular rate, dwell, settling,
  overshoot, maximum run length, disturbance, and abort conditions. Keep the
  professor’s Level 2/3 values clearly mapped to the agreed experiment.
- Define the one-button GS interaction: START, STOP, status/error display,
  and whether any preset selection is permitted before starting. During an
  active run, lock source, calibration, target and gains.
- Define normal-stop vs emergency-stop behaviour. The current wire STOP asks
  for all-wheel mode 0; this is not a mechanical brake and may let the freely
  gimballed body coast. Choose whether normal termination first commands a
  bounded rate-to-zero/hold phase, while emergency/fault STOP immediately
  disables motor torque. Measure the physical result of both.

**Deliverable / gate**

Approved experiment contract and test sheet. Do not flash or energize motors
for stabilization before this contract and the hardware limits in Phase 1 are
reviewed.

### Phase 1 — Establish the actual hardware and safe operating envelope

This is the principal blocker. The public profile is intentionally inert, and
the physical baseline documents conflicting board/controller mappings across
historical images. Reconcile from the assembled Cube and current readbacks.

**Work**

- Identify board/module revision, MCU and flash/PSRAM, IMU and magnetometer
  identity, camera model, connector/pin routing and power/battery configuration.
- Identify each motor controller by bus and node; query firmware and current
  relevant configuration read-only. Confirm the MCP2518FD oscillator,
  transceiver, termination, SPI pins/CS/INT, bus timing and no duplicate node
  addresses. Resolve the one-MCP design baseline vs older three-bus local
  profile before enabling the CAN runtime.
- Verify which physical wheel is X/Y/Z, axis direction, motor polarity,
  controller direction, signed conversion from controller speed to relative
  wheel rad/s, and the wheel-axis matrix. Turn wheels manually or use other
  reviewed non-actuating checks; do not infer signs from channel names.
- Obtain the motor’s supported continuous current/thermal limit and each moteus
  configured current/torque limit. The manufacturer’s peak ratings are not
  continuous motor limits. Read back current controller configuration and
  verify the adapter uses the same assumptions. Resolve the historical
  third-wheel current threshold from logs/profile/readback; do not raise or
  remove it without evidence.
- Measure/confirm the Cube battery pack and safe voltage/current/temperature
  behaviour. Preserve critical-battery output inhibit and keep firmware awake
  and recoverable.
- Verify all-wheel stop: command mode 0, receive a correlated response from
  each expected node confirming mode 0 and no fault, then observe measured
  wheel coast-down. Test timeouts, missing nodes, stale queued responses and
  partial command writes. Record that zero torque is not a brake.
- Resolve the active image/profile and build reproducibility. Keep Wi-Fi
  credentials, NVS, board-private values, backups and generated images out of
  Git. Follow the project’s flash/backup/rollback procedure before any eventual
  flash.

**Deliverable / gate**

A reviewed, local-only hardware profile with per-wheel buses/nodes, signs,
calibration IDs, rates, maximum command age, controller watchdog, stop
confirmation timeout, and conservative per-wheel limits. All values have
source/evidence and a review owner. Missing motor continuous ratings or
unresolved third-wheel threshold keep hardware actuation disabled.

### Phase 2 — Qualify sensors, estimator, frame and timing

**Work**

- Record raw gyro/accelerometer/magnetometer data with motors off and Cube
  stationary, then during manually supervised gimbal rotations. Verify sensor
  axes and mounting transforms, sample timestamps, monotonic clock and no
  swapped signs.
- Complete accelerometer six-face calibration and full-orientation
  magnetometer calibration; estimate stationary gyro bias/noise. Compare
  magnetometer data with motor controllers powered and wheels spinning to
  quantify magnetic interference. If the magnetometer cannot be trusted while
  motors run, choose and validate an alternate heading reference before
  claiming three-axis attitude hold.
- Start S3 in a declared rest window. Check initialization/uncertainty,
  residual gyro bias, sample ages, gaps, reinitialization, innovation rejects,
  and response in the Cube's calibrated virtual-frame view. No independent
  optical/gimbal attitude-truth source is currently available; note this
  limitation rather than making it a prerequisite for the initial run.
- Validate +Ox reference construction from actual attitude and physical
  alignment. Confirm quaternion frame/convention and that the requested face
  maps to the correct Cube/world direction. Validate the roll policy because
  face alignment alone may not uniquely set the rotation about +X.
- Measure observed IMU/MAG update rates, control-task execution time and
  jitter, motor poll latency, CAN response distribution, task stack/heap and
  missed releases under sensor + CAN + Wi-Fi/TMTC load. Use measured `dt`; do
  not treat configured periodicity as a deadline result.
- Confirm all required S1 source/domain/epoch/timestamp metadata remain
  hardware-origin. Never use simulator truth as the controller estimate.

**Deliverable / gate**

Calibration record and estimator replay report with uncertainty, drift, timing
and virtual-frame response. Label results as estimator-based in the absence of
independent attitude truth. Require usable attitude and speed, mode and fault
data for all three wheels during a run; an observed stale required input,
unsafe estimator state or timing fault stops that run. Historical gaps alone
do not block the first implementation.

### Phase 3 — Review and close the portable controller path

**Work**

- Trace `STABILIZATION_COMMAND` through ICD validation, C2 session,
  `StabilizationRuntime::submit`, owner-task poll, `LocalAttitudeStabilizer`,
  C5 attitude loop, C3 allocator/limiter, C7 adapter, and status publication.
  Confirm the START payload can never enable a partial/unverified profile.
- Confirm the target: `face=+X`, `origin_axis=+OX`, selected quaternion, roll
  convention, and whether the target is captured once at START or follows any
  subsequent reference changes. Lock it while active.
- Confirm all three wheels feed the controller in every attitude-mode tick.
  The one-wheel-at-a-time manual gate must not silently be reused for
  stabilization. Missing/invalid feedback from any wheel must fail the whole
  output closed.
- Implement the agreed RPM-domain attitude PID: calibrated +X/+OX attitude
  error and body rate are inputs; per-axis PID gains produce bounded RPM
  targets. The torque-domain C5/C6 path and C7 torque adapter are not the
  selected stabilization output for this implementation. Reuse the working
  manual RPM conversion/CAN send path, after making its RPM-reference operation
  distinct from explicit STOP.
- Start from the existing stored preset's gain numbers, interpreted and
  labeled in RPM-domain units for this feature. Tune from the initial
  one-minute telemetry run and subsequent iterations; the four-second
  requirement is the final convergence goal, not a precondition to the first
  run.
- Define per-axis angle/rate bounds, torque/current limits, wheel speed and
  momentum guards, maximum sample age, maximum control step, command lease,
  watchdog, and stable dwell from accepted evidence. Keep conservative
  uncertainty bounds; do not copy simulation presets to physical motors.
- Confirm all fault paths: invalid/stale attitude, any stale motor, unknown
  fault, current/thermal/battery inhibit, target/preset rejection, nonfinite
  result, clock regression, overrun, partial torque write, lost bus/link,
  watchdog timeout, reset and recovery. Each must request all-wheel stop,
  publish a latched reason, and require deliberate recovery/re-arm.

**Deliverable / gate**

Reviewed controller/data-flow and failure-policy note. All host/native checks
cover the actual sources and fail-closed cases. The hardware actuator policy
still rejects unverified Hardware profiles.

### Phase 4 — Extend model simulation and tune offline

**Work**

- Reproduce existing C4/C5/C6 compiled-code plant runs. Record exact commit,
  parameters, seeds, scenario, estimator source and metrics. Keep the Python
  `webcam3d` truth-driven demo separate from compiled firmware-control
  simulation.
- Replace hypothetical plant parameters only when measurements support them:
  body inertia tensor, wheel inertias/axes, motor torque response/current
  conversion, gimbal/bearing friction, balance offset, cable torque and delay.
  Where parameters are uncertain, simulate bounded ranges and worst cases.
- Add realistic sensor bias/noise, asynchronous timestamps, CAN jitter/drop,
  wheel-speed saturation, torque/current saturation, motor lag, one-wheel
  failure, magnetic disturbance, gimbal friction, initial pose and external
  disturbances. Preserve the coupled quaternion plant and total-momentum
  checks.
- Tune the attitude/rate gains against identified parameter ranges. Inspect
  overshoot, settling, residual rate, wheel speeds, peak current/torque,
  saturation duration, estimator error, command age and recovery/stop. Check
  each axis and combined disturbances; do not tune only a single ideal +X case.
- Use Monte Carlo or parameter sweeps to choose conservative gains and bounds.
  Reject any tune whose success depends on ideal feedback, zero delay,
  unsaturated torque, oracle attitude or guessed limits.

**Deliverable / gate**

Versioned simulation report with candidate named preset, parameter intervals,
plots/metrics, limitations and selected hardware-safe test bounds. Simulation
selects candidates; it does not authorize outputs.

### Phase 5 — Integrate the firmware-owned runtime and GS command surface

**Cube firmware work**

- Instantiate S2/S3 sensing, C6/C5 control, the local stabilizer, C7 motor
  poller/adapter and status publisher using one reviewed profile. Keep the
  default profile unconfigured and disabled.
- Use one serialized local control owner and coherent immutable/latest-value
  snapshots. If a dedicated control task is required, use bounded mailboxes for
  TMTC actions and sensor/motor snapshots; no socket, logging, GUI, or dynamic
  allocation work may block the loop.
- Each control tick: read current monotonic time; acquire a fresh coherent
  calibrated attitude/body-rate sample; validate its source/domain/epoch/age;
  calculate quaternion target error and rate damping; apply the RPM ceiling;
  allocate across all three wheels; honor battery and output-profile gates;
  stop if a controller fault is reported or the complete write fails; record
  loop timing, output values, and per-wheel telemetry-valid masks. Missing
  wheel telemetry is logged as unavailable rather than converted to zero.
- START performs complete preflight and enters Running only in the firmware
  owner. STOP/fault immediately disables commands per the reviewed stop policy.
  `STABILIZED` means the agreed attitude/rate criteria persisted for dwell; it
  remains an active hold and must remain stoppable.
- On reboot, watchdog reset, or any unsafe profile mismatch, start Standby and
  advertise no stabilization capability. Do not automatically resume a prior
  target or arm based on stored preferences.
- Publish `STABILIZATION_STATUS`, `CONTROL_STATUS`, attitude/rate, measured
  RPM, mode/fault/current/temperature and per-axis validity/freshness. Keep
  target, measured, requested and applied values distinct. Preserve event logs
  for rejected starts, limit activation, stale data and stop confirmation.

**Ground Station work**

- Keep GS responsibilities to choose approved face/origin/preset while
  disarmed, send START once, show QUEUED/RUNNING/STABILIZED/STOPPED/FAULT,
  request status, send STOP, and display Cube-reported state and telemetry.
- Do not stream PID updates, calculate quaternion error, generate RPM/torque,
  refresh a control setpoint, or assume ACK means execution. GS disconnect
  must not be required for the local loop to execute; firmware must have its
  own watchdog/fault policy and defined link-loss action.
- Capability-gate controls; show an explicit reason when the device does not
  advertise stabilization. Lock estimator source, calibration, target and
  gains while queued/running/holding. Keep STOP available in every active
  state.
- Display data age/validity and axis gaps explicitly. Do not draw stale speed
  or attitude as zero or an unbroken trace.

**Deliverable / gate**

ESP-IDF 6.1.x build with selected local profile, image/configuration hashes,
runtime/capability trace, plus GS request/status integration. Before motor
outputs are enabled, a reviewer verifies the complete profile, rollback,
watchdog and stop path. Flash and board deployment occur only under the
project’s reviewed hardware procedure; preserve NVS and private credentials.

### Phase 6 — First firmware deployment and telemetry-led iteration

- Build the candidate cleanly from `_OX_progress`; record commit/source,
  profile/configuration and binary hashes. Preserve the verified recovery
  image and NVS/calibration. Read the Cube's live capabilities before flashing
  so the record accurately identifies the app being replaced.
- Flash the candidate application, then verify boot, Cube identity, GS
  connection, stabilization capability, START/STOP status, and that manual
  single-wheel control is unavailable while stabilization owns the motors.
- With the operator present, area clear and stop accessible, start the local
  loop. Record `t0`, attitude error/rate, all three measured and requested RPMs,
  diagnostics, faults, data age, saturation and control-loop timing. Continue
  the initial characterization run for up to one minute if it remains
  controlled and all guards hold. Stop early for a real fault, divergence,
  stale required input or limit violation.
- Review the logs and virtual-frame attitude display. The latter is based on
  the calibrated Cube IMU stream, so describe it as estimator/virtual-frame
  evidence rather than independent truth. Diagnose and change one factor at a
  time. After up to five iterations without progress, hand gain tuning to the
  operator and ensure the GS preset workflow is usable.
- Keep the four-second convergence requirement as the final goal. Once the
  one-minute characterization behavior is controlled, tune and repeat until
  the 45-degree initial error reaches the defined in-band dwell within four
  seconds. Report each run separately; do not claim success based only on ACK
  or simulated behavior.

**Deliverable**

Reproducible candidate build and run records, Cube-local controller traces,
GS evidence, analyzed one-minute characterization and successive iterations,
with the final four-second acceptance result clearly marked pass or fail.

### Phase 8 — Close the record and prepare later visual tracking

- Update the Kanban with separate entries for software implementation,
  simulated performance, firmware build, board execution, physical test and
  accepted result. Record unresolved causes without marking them complete.
- Save raw sensor/CAN/actuator/control logs, processed metrics, independent
  truth, PID preset, all limits, calibration, board profile revision/hash,
  source commit, binary hash, ESP-IDF version, test setup, operator, date and
  decision. Never commit credentials, private NVS or full-flash backups.
- Update the implementation/handoff docs and repeat the fresh-build/recovery
  procedure. Preserve simulator evidence separately from hardware evidence.
- Only after +Ox stabilization acceptance, begin the visual-pointing goal:
  onboard frame capture/detection, calibrated camera-to-body ray, capture-time
  attitude association, bounded local reference generation, and staged
  target loss/reacquisition tests. GS remains START/STOP/status/display only.

## 4. Control-cycle contract

Every active firmware opportunity should have this explicit order:

```text
monotonic now + measured dt
    -> coherent, fresh calibrated S3 attitude and body rate
    -> coherent, fresh X/Y/Z motor speed + mode + fault/current validity
    -> verify active run, target, preset, battery, source/domain/epoch and lease
    -> shortest quaternion error to +Ox target (plus defined roll policy)
    -> RPM-domain PID using the selected Cube-stored preset and measured dt
    -> convert the three-axis PID result to bounded wheel RPM references
    -> RPM/current/thermal guards and saturation reporting
    -> one coherent three-wheel RPM update through the existing manual RPM
       conversion and moteus CAN-FD transport
    -> timing, request/applied output, error and status snapshot
```

Use the current ±3,000 RPM profile limit consistently in the Cube and GS. The
0.05 N·m velocity-command ceiling remains in force. Do not claim that RPM PID
gains have torque-domain units or reuse torque gains without an explicit
conversion. Handle zero RPM as a valid speed reference (distinct from manual
STOP), and send all three axes as one serialized control update.

No step may substitute simulator truth for an estimate, stale telemetry for
fresh data, or command target for measurement. The Cube owns feedback and all
three wheel updates; GS only initiates the maneuver and observes Cube-reported
state. On an unsafe input or failed output transaction, use the firmware's
reviewed all-wheel stop/fault path.

## 5. Per-phase verification matrix

| Evidence class | Required evidence | What it establishes |
|---|---|---|
| Unit/native | Existing controller/runtime/adapter tests plus added regressions for target, timing, all three channels, saturation, anti-windup if used, faults and stop behavior | Correct portable logic under named test inputs only. |
| Plant simulation | Compiled firmware controller around coupled model, calibrated parameter ranges, noisy/stale sensors, motor lag, disturbances and saturation | Candidate performance/robustness under stated model assumptions. |
| Firmware build | ESP-IDF 6.1.x target build, map/resource report, binary hash | The selected code/profile compiles for the target; not proof it runs correctly on board. |
| Runtime/observational board | Device identity, S3 sensor data, CAN diagnostics, scheduling, memory and GS status with motor outputs disabled | Acquisition, transport and timing evidence without actuation. |
| Bounded physical motor checks | Reviewed current/torque limits, per-axis mapping, measured feedback, fault handling and all-wheel stop | Physical actuator path for the tested bounds and configuration. |
| PIL | Actual ESP32 code and timing with a defined plant/I/O mapping | Processor timing/logic evidence; not the real gimbal plant. |
| HIL/gimbal | Actual Cube, motors, sensors and gimbal against independent attitude truth, repeat trials and fault tests | Physical +Ox performance for the tested configuration and envelope. |

Do not collapse these into one “passed” label. The course’s later outcomes and
the rest of the Kanban remain separate objectives.

## 6. Immediate next actions

1. In this progress copy, trace the working manual RPM command from GS request
   through Cube validation, RPM-to-moteus conversion, CAN-FD transport and
   feedback. Identify the smallest safe integration point for a single
   serialized three-wheel command; preserve manual mode and its exclusion while
   stabilization is active.
2. Implement the Cube-local +OX RPM PID, preset selection/editing lifecycle,
   START/STOP ownership, bounded coherent XYZ output, run telemetry and local
   trace. Make PID units, measured `dt`, saturation, zero-RPM behavior and fault
   stops explicit in code and docs.
3. Configure the current 3,000 RPM / 0.05 N·m ceilings in the candidate
   profile/output guard. Confirm the final effective bounds and report them;
   do not stop implementation solely because an older reconstructed profile
   value is lower. Preserve any independently verified hardware protection.
4. Build a clean candidate from the progress copy and record source/profile,
   build-tool and binary identities. Keep the existing verified recovery image
   and preserve NVS/calibration. Replace the application currently reported
   by a fresh read-only capability probe after build and rollback preparation.
5. Start the Cube-local loop under the agreed operator-present/clear-area/stop
   conditions. Review live Cube status, attitude, rates, all three wheel RPMs,
   diagnostics and logs. Capture the controller-rate trace and a one-minute
   run if the behavior remains stable and all guards stay satisfied.
6. Analyze response using calibrated Cube estimator telemetry in the virtual
   frame (not independent truth) and the operator's 4-second/final criteria.
   Diagnose the limiting layer, change one
   factor, rebuild/flash as needed, and repeat. Keep every run, gain set,
   binary identity, stop result and acceptance decision in the commissioning
   record.

The main uncertainties to measure during implementation and live iteration are
the physical wheel direction map, estimator/feedback freshness, speed-command
response, scheduling, and stop behavior. Treat diagnostics and telemetry as
the evidence for each run; do not hide a fault or compensate blindly by
increasing gains.

## 7. Intake decisions and optional all-axis recovery — 2026-12-07

The operator confirmed the primary experiment target as Cube body `+X` aligned
with the Overview virtual Cube's reference `+OX`. Use the shortest attitude
correction from the current calibrated pose, which preserves the unconstrained
roll as closely as possible. If (and only if) the Cube is out of control, the
recovery attitude aligns body `+Y` with reference `+OZ`; after that recovery
attitude is held, recalculate the shortest correction back to `+X/+OX`.

The optional controller path now expresses “out of control” explicitly: every
component of the body-frame attitude-error rotation vector and every component
of calibrated body rate must exceed configured absolute thresholds at the same
time, on all three axes, for a configured persistence dwell. It can run only
for the `+X/+OX` request. It performs one recovery sequence per run; if the
same all-axis condition recurs while returning to the primary target, it
requests a latched all-wheel stop. The recovery thresholds default to zero and
the policy defaults off. No board profile or active firmware enables it.

### Threshold evidence and candidate for review

A read-only 30 s Wi-Fi/TCP capture on 2026-12-07 sent only `GET_STATUS` and
`GET_CAPABILITIES`. It received 295 IMU messages (~9.83/s), 295 MAG messages,
295 motor-speed and diagnostics messages, 286 battery messages, and 667 camera
chunks. The raw sensor-frame gyro absolute p99 values were 0.020784, 0.018386,
and 0.020251 rad/s; each axis also had a large nonzero mean (0.018889,
0.016524, and -0.018073 rad/s). These are raw sensor-frame values, not the
calibrated body rates required by the fallback. The capture did not contain a
calibrated attitude quaternion or a known unstable-motion interval, so it
cannot validate a numeric recovery boundary. No capture file was written.

For review only, a conservative candidate is: all three absolute attitude-error
rotation-vector components at least 30 degrees, all three calibrated body-rate
components at least 0.3 rad/s, simultaneously for 0.5 s. The angle candidate is
well outside the project Level 2 `<2 degree` pointing criterion; the rate
candidate is over 14 times the largest raw gyro p99 measured in this idle
window. Those comparisons justify discussion only. The raw gyro has a large
offset, and neither threshold is validated against calibrated unstable-motion
data. Keep the fallback disabled until the candidate is reviewed against
calibrated Cube telemetry and the test operator approves it.

The live capability response identified a Cube in `STANDBY`, manual wheel RPM
command range `-3000..+3000`, wheel indices 1/2/3, and no Cube stabilization
command in its advertised command list. The Ground Station already has
stabilization controls in the Overview tab, including its start/stop action;
the UI code is in `Ground_Station/ground_station/ui/features/stabilization_controls.py`
and is composed by `ui/tabs/overview.py`. Its command path is capability-gated,
so the visible GS control cannot start Cube-local feedback until the firmware
advertises and implements the command. The implementation task is on the Cube:
consume the calibrated IMU attitude/rates, compute the +X/+OX target, and drive
all three wheel torque outputs locally. GS should only start/stop the run and
show Cube status.

The snapshot's latest all-axis firmware record says app image SHA-256
`8c09c103a117da16a8408ea8422179fb41f3eec7b60ea8f782c722f1279d03c2`, flashed
at `0x20000`; it was derived from the prior Z-only profile by changing the
commandable wheel mask to all three axes. The snapshot also records a boot
recovery and subsequent live all-axis telemetry. Its private board profile and
exact source file are excluded from the snapshot; no profile hash is recorded
for that all-axis image. An earlier handoff hash (`bccd4bf4...`) identifies an
older image and is not the latest all-axis record. The current live Cube did
not provide its app hash through TMTC, so `8c09…` is the latest documented
snapshot image identity, not a fresh binary readback from this session.

The checked-in sensor-capture profile is explicitly sensor-only and leaves
calibration invalid; do not use it as the assembled Cube profile. The user's
selected `6000 RPM` / `0.05 N m` command ceilings remain requested upper bounds,
while continuous motor ratings, controller readback, physical map, and
stop/rollback evidence must still be verified.

The operator selected the firmware's existing safe preset and fail-closed stop
behavior as the start point. A live read-only `GET_PID_PRESETS` query returned
`status=OK` with an empty preset list, however. The Cube did not advertise a
currently active stabilization preset. For simulation only, the harness uses
the Ground Station's documented built-in `BALANCED` preset; this is not a
Cube-active profile. The virtual Cube remains the operator's chosen attitude
reference, so results based on it are not independent attitude-truth
validation.

### +Ox project acceptance criteria (operator decision, 2026-12-07)

- Hold criterion: body `+X` alignment error at or below 2 degrees, with
  estimated drift at or below 2 degrees/minute (the documented Level 2
  criteria).
- **45-degree step requirement:** start with a measured +X/+OX alignment error
  of 45 degrees. The controller must enter the 1-degree alignment band and the
  2 degrees/minute body-rate band, then remain inside both bands continuously
  for 2 seconds. `t0` is recorded on the Cube when it accepts START and captures
  the first fresh calibrated attitude; the initial measured +X/+OX error must
  be 45 degrees at that instant. The controller must complete the entire
  in-band sequence no later than `t0 + 4 s`. Any excursion outside either band
  resets the 2-second dwell; the 4-second clock never pauses or restarts. A run
  that completes the dwell after the deadline fails this project requirement.
- The operator chose to retain this 4-second limit as a **project acceptance
  requirement**. It is an added project target, not a time limit stated by the
  professor. The documented Level 3 outcome supplies the 45-degree initial
  error and 1-degree final bound but specifies no settling deadline. The
  4-second value was proposed from prior C5 compiled simulation cases
  (2.08–2.15 s) with a margin; that earlier simulation is motivation, not proof
  that the current controller or physical Cube will pass.
- Record peak error and overshoot for every run. No separate numeric overshoot
  cap has been set. The 2-degree/minute drift/rate value is the documented
  Level 2 limit; validate the corresponding estimator-rate measurement against
  calibrated estimator noise before using it as a physical hold threshold.

These are proposed software acceptance values only. They are not instructor
sign-off, independent optical truth, motor limits, or permission to energize
the physical Cube.

### Compiled local-stabilizer plant simulation

The compiled `LocalAttitudeStabilizer` was run around a deterministic,
three-axis reaction-wheel model with 10 ms control ticks, diagonal body inertia
0.02 kg m², wheel inertia 0.001 kg m², identity wheel axes, and the documented
`BALANCED` software preset (`Kp=0.08`, `Ki=0`, `Kd=0.06`, 0.01 N m preset
torque cap, 30 degree/s reference-rate cap, 40 rad/s wheel-rate cap). The
operator's 0.05 N m test ceiling remained the outer simulated actuator guard;
the preset narrowed the actual simulated request to 0.01 N m. The plant used
ideal noise-free attitude/rate feedback, no IMU estimator, no gyro/magnetic
disturbance, no motor lag, no gimbal friction, and no cross-axis gyroscopic
terms. These are control-logic/model results, not measured Cube behavior.

| Scenario | Result |
|---|---|
| 45 degree initial +X-to-+OX step | First entered 1 degree at 2.45 s. First observed sample inside both the 1 degree and 2 degree/minute rate bands was 3.16 s; later excursions reset the continuous dwell. `STABILIZED` followed at 7.31 s including the required 2 s continuous dwell. Final error 0.0001 degree; final rate 0.003658 degree/s; peak error 44.999 degrees (no overshoot in this run). |
| Simultaneous all-axis recovery | Injected initial attitude-error vector `(1,1,1)` rad and body rate `(0.8,0.8,0.8)` rad/s after START. All-axis thresholds triggered the +Y/+OZ target at 0.51 s (0.50 s persistence after first qualifying sample). The target then held, returned to +X/+OX, and reached `STABILIZED` at 17.44 s. Final error 0.0001 degree and rate 0.003675 degree/s. |

The recovery transition, axis mapping, return target, output torque cap and
eventual hold passed. The **4-second project requirement failed** for this
`BALANCED` model: the controller first reached the 1-degree band at 2.45 s,
first entered both the angle and rate bands at 3.16 s, and did not remain inside
both continuously for the required 2-second dwell until 7.31 s. Keep this
failure visible; do not increase gains or relax the acceptance window merely
to make this run pass. This is a simulation result under the stated idealized
model, not a verdict on physical hardware.

The regression `control.stabilizer_recovery_plant` passes because it confirms
that the compiled loop respects its configured output bound, completes the
recovery/return sequence, and reaches the configured hold state within the
model's 30-second horizon. Its console reports `candidate_4s=FAIL` separately
from test-execution status. Existing per-axis tests also confirm that a
single-axis event does not trigger this all-axis recovery.

#### Separate 4-second simulation candidate — 2026-12-07

The original `BALANCED` preset remains unchanged and still fails the 4-second
criterion in the idealized case above (7.31 s including the dwell). A separate
`MODEL_4S` test-only preset was added so the project criterion is also asserted
against an explicit candidate, without silently replacing the selected preset
or enabling a physical profile. Its values are `Kp=0.80 N m/rad`,
`Ki=0`, `Kd=0.25 N m s/rad`, `0.05 N m` maximum torque, `90 deg/s` maximum
reference rate, and `40 rad/s` relative wheel-speed guard.

In the same ideal 45-degree model, `MODEL_4S` reached `STABILIZED` at 3.63 s,
including the full 2-second continuous dwell. Peak applied torque reached the
entire 0.05 N m test ceiling; peak relative wheel speed was 27.892 rad/s; final
error and body rate were effectively zero in this deterministic run. The
candidate therefore demonstrates that the compiled controller can satisfy the
software timing criterion for this one assumed plant. It has only 0.37 s of
simulated timing margin and no torque margin.

This is **not a hardware preset or a completed PID study**. The sweep used one
hypothetical diagonal body inertia (0.02 kg m²), one hypothetical wheel inertia
(0.001 kg m²), ideal instantaneous torque, ideal noise-free state feedback and
no cross-axis gyroscopic coupling, gimbal friction, calibration uncertainty,
CAN delay, or motor lag. Before considering these gains for a physical trial,
extend the compiled simulation across measured or explicitly bounded inertia,
actuator-response, timing and estimator-error ranges. Keep `MODEL_4S` out of the
board profile, NVS and Ground Station preset list until that review and the
hardware gates pass.

#### Illustrative plant variation and gain-search results — 2026-12-07

The compiled plant test now includes first-order motor torque lag and per-axis
inertia values. This was used for an **exploratory** robustness check, not as a
claim about Cube parameters: body and wheel inertia were varied by ±25% around
the hypothetical baseline, and actuator time constants of 10 and 20 ms were
tried. With `MODEL_4S`, wheel-inertia-only cases remained at 3.63 s; the body
inertia cases took 4.38 s, 10 ms lag took 4.09 s, 20 ms lag took 4.32 s, and
the combined +25% body/wheel inertia plus 20 ms lag case took 4.51 s. All
settled within the 10-second model horizon and remained below 0.05 N m and
40 rad/s, but these five cases **missed** the required 4-second criterion.

A small search around the torque-domain gains and reference-rate cap was run
against that combined slow-plant case. The best tested setting was
`Kp=0.90`, `Kd=0.25`, 50 deg/s, which reached the 2-second-dwell hold at 4.19 s;
it still failed. Raising the rate cap above 60 deg/s did not improve this case.
Do not treat this search as a selected preset: it is coarse, uses assumed plant
values, and has not modeled measurement noise, delayed estimator samples, CAN
jitter, friction, saturation heating, motor current limits, or measured
cross-axis parameters.

To exercise coordinated axes, the model includes an anisotropic-body Euler
gyroscopic coupling term, 10 ms torque lag, initial attitude rotation vector
`(0.35, 0.65, -0.25)` rad, and initial body rate `(0.4, -0.3, 0.35)` rad/s.
The initial version omitted gyroscopic reaction from spinning wheel momentum;
that term is included in the later coupled-disturbance cases. With both terms
active, `MODEL_4S` reached hold at 3.87 s with peak simulated torque 0.05 N m
and peak relative wheel-rate norm 21.333 rad/s. This only shows that the
controller completes that chosen synthetic case. It does not establish a
physical robustness envelope or overcome the 4-second failures.

The current offline conclusion is that the nominal candidate is too close to
the deadline to be called robust. Keep the 4-second criterion; obtain measured
inertia/actuator response and timing data before selecting a physical preset.

#### Explicit external-torque disturbance case — 2026-12-07

The compiled anisotropic three-axis plant now applies a deterministic external
body-torque pulse from 1.000 s through 1.150 s: `(0.002, -0.0015, 0.001)` N m.
It is combined with the existing hypothetical inertias, 10 ms first-order
motor lag, gyroscopic coupling, and all-axis initial attitude/rate error. The
`MODEL_4S` controller reached its configured `STABILIZED` state at 3.87 s from
START; peak commanded wheel torque was 0.05 N m and peak relative wheel-rate
norm was 21.333 rad/s. The dedicated native regression passed.

This pulse is an explicit software-model disturbance, not a measured gimbal
disturbance bound. It only demonstrates convergence for this one selected
model, pulse magnitude and timing; measured disturbance torque and repeatable
hardware truth are still required before describing disturbance rejection as
qualified.

A ten-case sensitivity sweep scaled the pulse vector by `0`, `0.5`, `1`, `2`,
and `4`, with durations of 150 and 300 ms. The resulting stable times were:

| Pulse scale | 150 ms | 300 ms |
|---:|---:|---:|
| 0× | 3.74 s | 3.74 s |
| 0.5× | 3.78 s | 3.94 s |
| 1× | 3.87 s | 4.08 s |
| 2× | 4.00 s | 4.22 s |
| 4× | 4.14 s | 4.36 s |

All ten cases reached the configured stable state by 4.36 s and remained under
the simulated 0.05 N m torque and 40 rad/s wheel-rate limits. Seven met the
4-second timing criterion. The 1×/150 ms pulse took 3.87 s; doubling its
magnitude took exactly 4.00 s, while extending the 1× pulse to 300 ms took
4.08 s. The largest two pulse cases missed. These pulse magnitudes are
arbitrary sensitivity points, not identified disturbance bounds. The sweep
does not establish a hardware-ready PID preset.

#### Expanded simulation-only gain search — 2026-12-07

To avoid tuning only for the coupled scenario, a 294-combination grid searched
`Kp={0.60, 0.80, 1.00, 1.20, 1.40, 1.60}`, `Kd={0.10, 0.15, 0.20, 0.25,
0.30, 0.40, 0.50}`, and reference-rate caps `{30, 45, 60, 75, 90, 120, 150}`
deg/s. `Ki` and the 0.05 N m torque / 40 rad/s wheel-rate ceilings were held
fixed. Each candidate was evaluated against the nominal 45-degree step plus
nine coupled-plant cases: no pulse and the eight pulse magnitude/duration
combinations above. The score was the worst STABILIZED time across the ten
cases, including the configured two-second dwell.

The best grid point was `Kp=1.00`, `Ki=0`, `Kd=0.25`, 75 deg/s. Its worst case
was 4.10 s; the nominal 45-degree case took 4.06 s. Eight of ten pulse cases
met 4 s; the 2x/300 ms case took 4.04 s and 4x/300 ms took 4.10 s. Peak
simulated torque reached 0.05 N m and peak relative wheel-rate norm was
27.090 rad/s. None of the 294 tested combinations met 4 s in every modeled
case. By comparison, the original `MODEL_4S` values
(`Kp=0.80`, `Kd=0.25`, 90 deg/s) reach the nominal ideal case at 3.63 s but
take up to 4.36 s in the pulse sweep. The expanded search trades nominal
margin for improved worst-case response, but neither result satisfies the
four-second criterion across the modeled cases.

This finite grid is not a global optimization, and its plant/pulse values are
synthetic. The searched gains remain a **simulation-only candidate**, not a
selected hardware preset. The nominal miss is especially important: do not
promote this point merely because most coupled pulse cases pass.

The compiled test was extended with synthetic estimator/scheduler effects.
With 10 ms measurement age, sinusoidal attitude noise of 0.02 degree, rate-noise
amplitude 0.00005 rad/s per axis, and a repeating 7–10 ms control period, the
candidate reached hold at 3.665 s; the final independent model truth was within
0.0003 degree and 0.01746 degree/s. Raising synthetic noise to 0.10 degree and
0.0002 rad/s per axis caused the controller to remain RUNNING after 1,500
jittered ticks (about 13.25 s); independent body rate was 0.08545 degree/s and
it did not falsely report STABILIZED. These are sensitivity probes only, not
measured IMU/estimator noise. A sample aged 30 ms against the configured 20 ms
freshness limit requested the fail-closed fault/stop path.

This establishes two additional software behaviors in the chosen synthetic
cases: small noise plus one-tick age/jitter can still meet the nominal timing,
while larger noise prevents the tight rate-band completion; over-age attitude
data is rejected. Injecting a fault bit for wheel 1, 2, or 3 independently
after START also caused the combined controller run to request STOP and enter
FAULT in each software case. This confirms core fault propagation only; it is
not physical proof that all three moteus controllers report faults correctly
or receive the stop frame.

A fixed 2-degree synthetic cross-axis sensor alignment bias provides a further
acceptance check: the controller reported its estimator-referenced hold at
3.99 s, while independent model truth showed the physical +X pointing error
remained 2.00 degrees. Thus `STABILIZED` by itself cannot establish physical
alignment; the independent attitude reference and calibrated frame mapping in
the commissioning plan are required.

A synthetic combined wheel-feedback sample older than the configured 20 ms
limit also caused STOP/FAULT. A control tick 1 ms beyond the configured 10 ms
maximum likewise caused STOP/FAULT before another control output was applied.
These are core fail-closed regressions; physical poll timing, independently
fresh per-wheel channels and correlated stop delivery remain commissioning
gates.

The transport-level `FeedbackBank` regression refreshed X and Y while leaving
Z at its earlier reply. It retained each wheel's individual sample timestamp,
marked the combined three-wheel sample invalid, and set `faults_known=false`.
Refreshing Z returned the combined sample to valid. This verifies the software
aggregation rule for one stale channel; it does not prove that the installed
hardware mapping actually labels the physical wheel replies X, Y, and Z.

Before using these results for a physical preset, measure actual estimator
latency/noise and task jitter, and extend the model with those recorded
distributions. Hardware-specific evidence continues to gate deployment.

Portable verification for this implementation: GCC 15.2 host build succeeded;
CTest passed 83/83, including the compiled controller plant tests. The focused
target-attitude and local-stabilizer tests passed 2/2. ESP-IDF v6.1.1 was
installed under ignored `chat_outputs/toolchains/` and the ESP32-S3 runtime
compiled successfully with the tracked inert example profile
(`ADCS_ENABLE_RUNTIME=ON`). The generated `cube_adcs.bin` is 0x124cc0 bytes
(54% app partition remaining), SHA-256
`25776537108ae8d93355073053809b6adcd04d0d7ee9c4b65891730cd96f21f5`. This is
compile evidence only: the example profile has no Cube-specific hardware
configuration and must not be flashed to the assembled Cube. No firmware was
flashed, and no motor command was sent.

#### Runtime scheduling separation — 2026-12-07

The stabilization runtime had been polled from the TCP `network_task` at
100 Hz, while that task also serviced socket serialization at 1 ms cadence.
Although the controller calculations already ran on the Cube and continued
without an active client, this coupled control-loop scheduling to network-task
load. The runtime now has a dedicated `adcs_stabilize` FreeRTOS task, using the
existing `StabilizationRuntime` at 100 Hz. Its priority is 4, below the
observation owner task (5) and above TCP/USB network tasks (3). The network path
continues to deliver START/STOP/status and link-loss stop requests; it no longer
polls or refreshes the feedback loop. The task records maximum duration,
lateness, skipped periods, overruns and stack high-water mark locally.
Its five-second serial diagnostic now also reports cumulative starts and the
scheduler clock-fault flag. These counters are not part of TMTC/GS telemetry;
commissioning must capture the Cube serial log alongside status and
sensor/motor data. Any clock fault or scheduler overrun fails timing
qualification.

In this source snapshot, `Observation` is configured for a nominal 1 ms poll;
its owner task publishes the latest sensor/motor snapshot for the 100 Hz
controller task. The reconstructed profile requests a 100 ms motor poll period
and 500 ms feedback freshness timeout, but its stabilization profile is empty
and its hardware mapping is unverified. Those poll/freshness values therefore
describe only the candidate configuration. Before enabling stabilization,
verify actual per-wheel reply cadence and freshness against measured task/CAN
timing; the faster controller cadence does not imply a new wheel sample on
every tick.

ESP-IDF v6.1.1 successfully built this runtime against the reconstructed
all-axis profile, including the serial timing report and all-wheel measured
speed/dwell stop confirmation serialized with MotorPoller. The app is
1,210,784 bytes (0x1279a0), leaving 54% of the 0x280000 app partition; SHA-256
is `2ff8a32cd96f3bfd41e6c4eb3eb018d2c887ca85597bd69c59921cbb4a09f0c3`. A
durable, unflashed copy and manifest are under
`Cube_ADCS_Persistent/All_Axis_Profile_Reconstruction_2026-12-07/`. The profile
still has hardware-verification gates disabled, so this is compile evidence
only. Real control-task jitter/duration and scheduler contention require
read-only or supervised Cube observation after reconnection.

#### All-wheel stop confirmation — source-level closure, hardware still open

The torque adapter now requires all three stop replies to show mode 0, no
controller fault, and measured output speed inside each wheel's configured
near-zero band for a continuous dwell. Speed is converted from moteus output
turns/s using the per-wheel radians-per-output-turn scale. Missing, stale
window, out-of-band, non-finite, faulted, or non-mode-0 replies leave stop
confirmation false. After a partial torque write, it still attempts all three
stop frames and the same confirmation.

The stop query/dwell operation holds the shared `MotorPoller` ownership lock so
the observation receive path cannot take or interleave the confirmation
replies. Each wheel has a bounded confirmation timeout and receive-frame cap.
Native fake-CAN tests cover dwell completion, nonzero speed rejection, timeout,
fault/mode rejection, transaction-lock failure, and partial-write stop frames.
This closes the adapter's software evidence gap; it does not prove that the
physical moteus reply cadence, calibrated speed scale, coast-down time, or
three-wheel stop behavior is correct. The reconstructed board profile still
leaves this stabilization output disabled, and the hardware stop limit/dwell
must be populated from reviewed wheel data before the capability can configure.

#### Plant model refinement — 2026-12-08

The compiled three-axis plant's wheel-spin gyroscopic term now uses each
rotor's absolute axial angular rate: wheel-relative rate plus the corresponding
body-rate component. The earlier synthetic term included only relative wheel
rate. The fixture still assumes orthogonal wheel axes and axial-only wheel
inertia, with body inertia represented separately; it is not an identified
Cube model. The compiled recovery-plant test passes after this correction.
Its 294-point gain search still finds no candidate meeting the four-second
criterion across all nominal and synthetic pulse cases (best worst-case 4.10 s);
the 2.0×/300 ms and 4.0×/300 ms tuned cases remain above four seconds. This is
model-only tuning evidence, not a reason to copy gains into the hardware preset.
An additional deterministic 64-corner sweep independently varied each of the
three body and wheel axial inertias by ±25%, with 20 ms actuator lag, rigid-body
and wheel-spin coupling, and the same bounded three-axis 300 ms pulse. All 64
cases reached the simulated hold state; 6/64 did so within four seconds. The
worst case took 4.25 s (corner mask 47), with peak commanded torque 0.05 N m
and peak individual-wheel rate 24.672 rad/s. The reported wheel-rate metric is
the maximum absolute X/Y/Z component, matching the per-wheel guard; earlier
draft results compared the vector norm to the per-wheel limit and are
superseded. These arbitrary uncertainty corners are exploratory, not Cube
parameter bounds or a probability-based robustness claim. They reinforce that
the four-second result is not yet robust even in this simplified model.

The expanded 336-point grid (`Kp` 0.40/0.60/0.80/1.00/1.20/1.60/2.00, `Kd`
0.05/0.10/0.15/0.20/0.25/0.30/0.40/0.50, reference-rate cap 30/45/60/75/90/120
deg/s) against the same 64 corners yielded 165 complete candidates within the
simulated 0.05 N m and 40 rad/s per-wheel bounds. None met four seconds across
all corners. The best complete grid point was `Kp=1.00`, `Kd=0.25`, 45 deg/s,
with a 4.010 s worst case. This is only the best point in that explicitly
limited grid; it does not show that no better gain exists outside it and is
not a hardware preset. The focused recovery-plant test and full native suite
passed after this search (CTest 83/83); `git diff --check` passed.

#### PD response to sustained bias — synthetic sensitivity only

The persisted PID-to-attitude adapter rejects nonzero `Ki`; the existing
Cube-local attitude law is PD, and the implementation plan keeps it that way
unless repeatable measured disturbance leaves unacceptable steady error and a
bounded anti-windup/reset design is justified. To characterize the model, the
plant test applies a constant synthetic three-axis torque
`(b, -0.75b, 0.5b)` for 30 s from a 45° target step, with the simulation's
0.05 N m command ceiling and 40 rad/s per-wheel guard. At `b=0.001 N m`, the
PD controller reaches its hold state at 4.00 s and finishes at 0.0964° true
error and zero body rate. At `b=0.005, 0.010, 0.020 N m`, the wheels reach or
slightly exceed the 40 rad/s modeled guard, and the run ends outside hold
(running, with large body rates). These synthetic values do not identify Cube
cable torque, motor authority, or momentum capacity. They do show that a
sustained disturbance can become a wheel-momentum/saturation problem; adding
integral action alone cannot be assumed to solve it. Keep `Ki=0` until a
repeatable hardware bias is measured and wheel momentum management is addressed.
The focused plant test passes with assertions for the low-bias hold and the
higher-bias loss-of-hold cases; full native CTest passed 83/83 after adding
this sensitivity scenario.

#### Ground Station/control boundary audit — 2026-12-07

The Ground Station stabilization preview previously duplicated target
quaternion and attitude-error math and required a Ground Station attitude
sample before sending START. That conflicted with the contract that the Cube
captures fresh local attitude and computes its target/control error. The
preview now reports only the selected face/origin and Cube-reported state;
START sends face, origin, active preset and intent without relying on a host
attitude sample. The unused Ground Station stabilization math module and its
duplicate tests were removed. The Cube target/control implementation and tests
remain authoritative. Two display-free controller tests pass: START payload
and preview behavior.

#### Snapshot-path comparison and current app probe — 2026-12-08 21:11 UTC

The latest candidate app (`289cc4e41aa6311e13f485763243f627120147121bbe072784d83491ed43c4f9`)
was flashed only to the factory app partition at `0x20000`; esptool verified
the write. NVS, bootloader, partition table, and OTA data were not written.
The read-only USB probe reports monotonic uptime, battery 24.76 V with
`motion_safe=true` and no pending critical-shutdown request, three initialized
CAN buses, advertised stabilization START/status commands, and stabilization
state IDLE. No motor command was issued.

To check whether stabilization replaced the proven motor stack, the progress
copy was compared directly with the working snapshot. The low-level Moteus RPM
conversion, MCP bus driver, and `MotorPoller` task sources are byte-identical.
The saved manual-RPM profile input and candidate use the same SPI pins/mode,
CAN CS routing, controller clock/bitrates, wheel bus/node mapping, and poll
period. The added runtime method writes a coordinated RPM vector through the
existing `MoteusMotorCheckOutput`; it does not introduce another CAN stack.
Changes in the shared RPM adapter implement the approved 6,000 RPM ceiling and
send an explicit 0 RPM velocity reference with a positive one-RPM trajectory
envelope, leaving STOP as the separate mode-0 operation.

The current candidate nevertheless reports zero valid wheel samples (0/85 per
axis), zero accepted CAN replies, and no controller diagnostic sample. This
conflicts with the earlier working-snapshot probe (26/26 valid samples per
axis and 9/9 accepted replies per controller). That mismatch remains a
firmware/runtime integration discrepancy to isolate; it does not establish a
motor hardware fault. The known snapshot CAN settings remain fixed pending
that comparison. No stabilization START was accepted, no characterization
run occurred, and no physical stabilization performance is claimed.

#### First accepted START and immediate actuator fault — 2026-12-08

The commissioning script now loads the existing Ground Station calibration
file, sends `APPLY_SENSOR_CALIBRATION`, and waits for fresh Cube attitude
telemetry before START. This matches the GS handoff and estimator initialization
sequence: calibration reconfiguration resets estimator history, and the
configured stationary initialization interval is 2 s. The first direct START
had bypassed this sequence and was rejected; after fixing the sequence, the
Cube accepted +X-to-+OX START using the active `BALANCED` preset.

The accepted run reached RUNNING for approximately 0.23 s, then Cube status
changed to FAULT with `Coordinated RPM write failed; all-wheel stop requested`.
The explicit stabilization STOP could not confirm the output stop, and the
separate `STOP_WHEELS` fallback was rejected. The shared RPM adapter's vector
failure branch attempts a best-effort `send_stop_all()`, but the telemetry has
no valid wheel replies, so physical stop is unverified. No one-minute run was
completed; there is no stabilization-performance result. The preserved raw
TMTC record is `chat_outputs/ox-rpm-candidate/ox-characterization-2026-12-08.jsonl`.

To make the rejection cause visible, the TMTC session now publishes the
controller's `REJECTED` status detail together with ACK/COMMAND_REJECTED. This
confirmed that the first rejection was `Fresh calibrated hardware attitude
unavailable`, caused by issuing START before the 2 s estimator initialization
had completed. The next accepted START then exposed the separate actuator
write/stop issue.

The immediate next work is software diagnosis without further motor commands:
propagate the exact per-wheel `MoteusMotorCheckOutput::last_output_detail()`
through the Cube status/trace, route stabilization STOP through the same
existing RPM output adapter, and inspect the captured CAN/driver status. Do
not energize another trial until the stop path and physical stopped state are
confirmed. User intervention needed for any later live attempt: confirm the
motors are physically stopped and the operator/stop method remain present.

#### 3,000 RPM contract revision — 2026-12-08

The operator superseded the previous 6,000 RPM limit and requested a
3,000 RPM limit. The current progress-copy profile, stabilization clamp,
direct-RPM parser, measured-speed guard, and shared Python command schema now
use ±3,000 RPM. This matches the Ground Station motor-panel capability check.
The accepted 0.05 N·m velocity-command ceiling is unchanged. The RPM ceiling
is a software request bound, not a verified controller-side physical clamp.

The initial 3,000 RPM candidate built successfully at
`chat_outputs/ox-rpm-candidate/build/cube_adcs.bin` (1,207,872 bytes; SHA-256
`c9b2183ec979fd2cc1847e80e8b1fd5847fe9a1a538416af89eb34daf1ab6a54`). It has
not been flashed. The Cube still runs the prior 6,000 RPM candidate.

## 2026-12-08 — per-wheel output diagnostics and shared RPM STOP

The Cube's coordinated RPM writer now records a specific failure reason,
including wheel index, profile/range validation, lock timeout, conflicting
owner/busy state, or the CAN/frame sender's error. Stabilization status and the
`OX_PID` fault log retain the first failed output cause across the best-effort
STOP attempt. The shared RPM adapter preserves the first wheel-specific
STOP-frame failure when sending all-wheel STOP.

Stabilization STOP now uses the shared RPM output adapter's explicit mode-0
stop operation; it no longer falls back to the legacy torque adapter. This is
distinct from a 0 RPM velocity reference. A successful callback means that
mode-0 frames were sent; it is not proof that all wheels physically stopped.
Stop confirmation still requires fresh feedback and/or operator observation.

Rebuilt candidate: 1,207,280 bytes, SHA-256
`4db235e22c005969b7766db82f26fdfd5c1b74d31eeb614d10ed90cace1baa8c`. ESP-IDF
build succeeded, the image fits the app partition, and `git diff --check`
passes. Tests were not run. The candidate has not been flashed; no motor
commands were sent. The running image and physical stop state have not been
reverified since the previous trial. Before any energized trial, get the
operator's confirmation that all wheels are stopped, then make a fresh
read-only probe and check the new status/STOP behavior under supervision.


## 2026-12-08 — 3,000 RPM deployment and CAN transmit fault

After the operator confirmed the wheels were physically stopped, captured a
read-only preflash probe and flashed the 1,207,280-byte app at factory offset
`0x20000`. esptool verified the flashed hash
`4db235e22c005969b7766db82f26fdfd5c1b74d31eeb614d10ed90cace1baa8c`; NVS,
OTA metadata, bootloader, and partition table were not written. The postflash
probe confirmed the factory app booted, advertised ±3,000 RPM, and reported
24.73 V with `motion_safe=true`. The GS range predicate accepts this live
capability, but its manual command preflight still requires fresh wheel
feedback.

The supervised +X-to-+OX characterization accepted START but entered FAULT
after about 0.25 s. The newly added detail identifies the first velocity
output failure as `wheel=1 CAN_TX_FIFO_FULL`. The follow-up shared mode-0 STOP
also failed to transmit; the manual `STOP_WHEELS` fallback was rejected. The
run therefore does not count as a one-minute characterization, and no
stabilization or physical stop success is claimed.

The trace shows all three MCP2518FD controllers initialized, but each had
zero accepted motor replies. Before START, each bus recorded 19 query attempts,
4 sent, 15 busy returns, and 4 timeouts. During the failure, each bus reported
transmit error count 128, `bus_error_status=16` (TX error-passive), and
`tx_fifo_status=32` (TX transmission error), with zero RX errors. `mcp_bus.cpp`
and `motor_poll.cpp` match the working manual snapshot. This makes CAN
transmission/acknowledgement the immediate fault layer; this evidence does not
establish a motor defect or distinguish wrong bus timing, physical CAN wiring
or termination, transceiver state, and controller routing.

A further source change preserves the first actuator failure detail when an
explicit STOP also fails. The new candidate is 1,207,408 bytes, SHA-256
`37088d06f81b48eb99bad7e85ca89153e76bc0998b1d188bb5babe8695c5560a`. It
builds and fits the app partition, but has not been flashed. No tests were run.
No further motor commands were sent after the failed run. Obtain a fresh
operator confirmation that the physical wheels are stopped before any further
hardware write or motor command, then diagnose the CAN TX error/no-ACK cause
before repeating +OX.

## 2026-12-08 — CAN timing comparison, diagnostic trial, and restored app

The operator reconfirmed that all wheels are physically stopped. A source
comparison against the working three-motor snapshot found the vendored
`MCP251XFD.c` timing implementation and `mcp_bus.cpp` are byte-for-byte
identical. The candidate board profile uses the same reconstructed 40 MHz
controller clock and 1/5 Mbit/s nominal/data rates. For these values, the
current driver's calculated sample point is 75% in both phases (40 nominal
time quanta and 8 data time quanta). Moteus integration guidance calls for
66.6%; however, that difference is not established as the cause because the
known working snapshot used the same driver and profile values. No sample-point
or bitrate change has been made.

The fresh serial probe showed STANDBY, stabilization commands, ±3,000 RPM,
24.66 V with `motion_safe=true`, 0/90 fresh speed samples per wheel, and all
three buses reaching TEC 128 / TX error-passive with zero RX errors. To classify
the failures, a diagnostic build added read-only CiBDIAG0/1 registers. The first
build (SHA-256 `3ab43ebbd723a65310dfaaeed603fc1fb1136f67187e7b55cdffa9edb0733056`)
and a second aligned-word variant (SHA-256
`7ad9338387aff8fb1bde912e0241ca4796e37571e72cee34c3ba1382045771b3`) both
entered a repeated software-reset loop before TMTC became available. No motor
commands were sent by either image. The failed aligned-word image is preserved
privately at `chat_outputs/ox-rpm-candidate/can-diagnostic-reset-loop-2026-12-08.bin`.

Both failed diagnostic images were replaced app-only at `0x20000` with the
preserved 1,207,408-byte candidate, SHA-256
`37088d06f81b48eb99bad7e85ca89153e76bc0998b1d188bb5babe8695c5560a`. esptool
verified the write. A subsequent read-only probe confirmed stable uptime,
STANDBY, stabilization commands, ±3,000 RPM, and 24.61 V with
`motion_safe=true`; CAN feedback remains 0/90 per wheel and all three buses
again reach TEC 128 / TX error-passive with zero RX errors. The active source
has been returned to match this restored candidate; the register-read
experiment was removed. NVS, OTA metadata, bootloader, and partition table
were untouched. Next, diagnose the reset-loop trigger offline and use a
non-invasive CAN capture or dedicated read-only diagnostic build before another
CAN or stabilization experiment. No one-minute characterization or final
four-second stabilization result has passed.

## 2026-12-08 — resume probe exposes CAN initialization regression

The operator supplied the attached `/dev/ttyACM0` status. The latest saved
probe before this continuation showed ICD 0.5 and CAN bus initialization
failure, despite earlier post-restore probes showing ICD 0.7. Restored the
preserved `candidate-before-can-error-detail.bin` app at factory offset
`0x20000` and read back exactly 1,207,408 bytes. Both image and readback SHA-256
are `37088d06f81b48eb99bad7e85ca89153e76bc0998b1d188bb5babe8695c5560a`.
No NVS or other partition was written.

The fresh read-only probe is saved as
`chat_outputs/ox-rpm-candidate/post-resume-restore-readonly-2026-12-08.txt`.
It reports STANDBY, battery 24.65 V (`motion_safe=true`), capability ICD 0.5,
no RPM/stabilization commands, `bus_init_stage=[4,0,0]` (MCP controller init
failed on bus 0), `bus_ready_mask=0`, poller not ready, and 0/130 valid wheel
speed samples per wheel. No motor commands were sent.

The image hash and boot segment match the earlier 37088 app readback/probes
that reported ICD 0.7 and CAN stages `[5,5,5]`. Since capabilities are gated
on `can_ready`, this new ICD 0.5 report follows failed controller
initialization; the current evidence does not establish a different firmware
image as the cause. Treat startup/controller initialization as intermittent
and diagnose before another energized trial. Next, inspect the raw MCP2518FD
initialization failure path and compare repeated **read-only** startup
diagnostics with the prior successful `[5,5,5]` state. Keep output disabled
until all three buses initialize and fresh replies are observed. The one-minute
and four-second acceptance runs remain unachieved.

## 2026-12-09 — serial unavailable in this continuation

A read-only probe was attempted after the operator asked how to restore motor
operation and complete wheel sampling. This tool session does not expose
`/dev/ttyACM0`, so the probe could not run. No device request, flash, reset, or
motor command was sent. The latest measured state remains the 2026-12-08 probe
with `ControllerInitFailed` on CAN bus 0 (`bus_init_stage=[4,0,0]`), no ready
buses, and 0/130 valid wheel samples for every axis.

The private reconstructed profile schedules each wheel poll every 100 ms
(10 Hz), waits up to 50 ms for a reply, retries after 100 ms, and treats a
sample as fresh for 500 ms. Those are configured rates, not demonstrated
telemetry rates. First expose serial and identify why MCP2518FD initialization
fails; once ready mask 7 is stable, take a read-only 60-second sample window and
compare attempts, accepted replies, timeouts, TX/RX errors, and sample ages per
wheel. Only then proceed to supervised, bounded motor tests. No stabilization
run has passed.

## 2026-12-09 10:26 UTC — CAN ready, but motor replies absent

The operator reattached USB (`/dev/ttyACM0`). The fresh read-only probe
`chat_outputs/ox-rpm-candidate/read-only-2026-12-09-attached.txt` reports
STANDBY, 24.60 V (`motion_safe=true`), ICD 0.7, ±3,000 RPM, all three CAN buses
initialized (`bus_init_stage=[5,5,5]`, ready mask 7), and motor poller ready.
Thus the earlier bus-0 controller-init failure is not present on this boot.

A read-only 60.068 s capture is saved at
`chat_outputs/ox-rpm-candidate/motor-feedback-read-only-60s-2026-12-09.jsonl`,
SHA-256 `f8706f59b28f9b0e0142bccda11e83372b5234c3deba77551c30eb8c98807884`.
No motor commands were sent. It contains 90 `MOTOR_SPEEDS` frames per wheel,
all invalid; these frames span only the first ~9.07 s of the capture (host
elapsed 1.94–11.01 s), after which the poller no longer reports speed frames.
At ~10.05 s each bus reports 79 query attempts, 4 sent, 75 busy, 4 timeouts,
zero accepted replies, TX error count 128, error-passive status 16, TX FIFO
error status 32, and zero RX errors. This indicates CAN transmission is
reaching a no-ACK/error-passive condition, so no complete 60-second motor
sample stream exists despite the 60-second capture duration.

Sensor diagnostics during the same capture report 11,652 successful IMU
samples, 4,487 magnetometer samples, and 577 battery samples. The observation
task is configured for a 1 ms period, but reported 27,255 starts, 20,657
overruns, 30,985 skipped starts, and 5,982 us maximum lateness. Treat these
counts as measured diagnostics, not proof of a steady 1 kHz cadence. Battery
and raw IMU/magnetometer telemetry are active; wheel feedback is not. Sample
counter deltas over the 58.13 s interval between the first and last status
records give approximately 200.1 IMU samples/s, 77.0 magnetometer samples/s,
and 9.9 battery samples/s.

## CAN investigation order

The operator has already confirmed all three MCP2518FD Click modules have
JP1-JP2 Right (40 MHz clock) and JP4 Right (ATA6563 transceiver ON), recorded
in `Docs/integration/PHYSICAL_HARDWARE_BASELINE.md`; do not ask them to repeat
that inspection. Firmware uses that 40 MHz clock and nominal/data rates 1/5
Mbit/s. The vendored driver currently calculates 75% sample points; Moteus
integration guidance specifies 66.6% and large valid SJW/DSJW. Moteus r4.11
supports CAN-FD up to 5 Mbit/s, but that does not verify this Cube's actual bit
timing. The three independent buses fail in the same way, so check the common
CANH/CANL wiring scheme, continuity/polarity, controller supply and ground,
termination, node IDs, and measured bitrate/sample point. The current evidence
does not identify one root cause. Since the oscillator and transceiver mode
are now confirmed, an evidence-based next firmware experiment can target only
the sample-point configuration (or try read-only BRS-disabled polling as a
separate diagnostic). At 40 MHz and 5 Mbit/s, the data phase has 8 time
quanta, so 66.6% is not exactly representable; derive the closest legal
register segments and SJW, rather than copying the percentage blindly.
Review/build and preserve rollback before flashing; then repeat read-only
feedback capture and require sustained replies on every wheel before any
actuator trial.

Sources consulted: [MikroElektronika MCP2518FD Click product page](https://www.mikroe.com/mcp2518fd-click), [Moteus CAN-FD timing guidance](https://mjbots.github.io/moteus/integration/can-fd/), and [Moteus electrical setup](https://mjbots.github.io/moteus/guides/electrical-setup/).

## 2026-12-09 — manual reference comparison

The saved pre-station manual-reference app was flashed app-only for a
read-only comparison, then sampled for 60.161 s. Its raw capture is
`chat_outputs/ox-rpm-candidate/manual-reference-feedback-60s-2026-12-09.jsonl`.
It produced 576/576 valid speed frames on X and 576/576 on Y, with 62/576 on
Z. Poll totals were X 548 replies / 561 queries, Y 571 / 571, and Z 13 / 155.
This establishes that at least two CAN routes and the Cube's read-only motor
feedback path can work on that image. It also reproduces a substantial Z-axis
problem.

The normal progress candidate and its read-only BRS-disabled query variant
both produced 0/90 valid speed frames per wheel, then reached TX error-passive
with TX FIFO errors and no accepted replies. The BRS-off experiment therefore
does not explain or repair the regression. It changed only the query frame's
BRS setting; it did not alter actuator output behavior.

The leading task is now a source/build comparison against the exact manual
reference image: recover its build identity or source revision, then compare
effective MCP2518FD timing registers, SPI device/CS mapping, initialization
sequence and query frame bytes. Do not infer the original image's settings from
the reconstructed profile. Once read-only feedback is restored, record
per-axis reply rate, freshness, latency, and errors over a full window. Treat
the current ~200.1 Hz IMU, ~77.0 Hz magnetometer, and ~9.9 Hz battery results
as separate sensor paths; the observation scheduler reports substantial
overruns. The candidate's motor data is not usable while all wheel samples are
invalid.

The operator supplied attached USBIPD and `/dev/ttyACM0` output from WSL, but
the current agent command environment still reports no `/dev/ttyACM0`. No
probe or device operation occurred in this session. The last saved comparison
remains read-only and no actuator commands were sent. Before any next energized
trial, obtain the required fresh confirmation that all wheels are physically
stopped.

## 2026-12-09 — latest manual-reference feedback capture

The operator supplied a 60.013 s read-only capture at
`chat_outputs/ox-rpm-candidate/manual-feedback-latest.jsonl`, SHA-256
`eb3471b3e2a5514136c0ee54f50025cdb7fbf999a5f1a833e9e6cab15eb934a4`. Its
capabilities identify the currently sampled image as the manual-reference
firmware: it exposes `SET_WHEEL_RPM`, `STOP_WHEELS`, and ±3,000 RPM, but no
stabilization START/status commands. It therefore cannot run the +OX feature.

The 575 received motor-speed frames show X=575/575 valid and Y=575/575 valid.
Z=28/575 valid; poll totals are X 551 replies / 562 sent, Y 570 / 570, and Z
6 / 115 with 109 timeouts. This is a material Z feedback gap, worse than the
previous reference capture (62/576 Z). The last Z sample arrived near the end
of the window, but that does not make the samples continuous or fresh.

This evidence refines, but does not overturn, the plan: manual RPM actuation
and three-axis feedback are separate claims; this was a read-only test and
proves no motor moved. The existing +OX controller structure can reuse the
manual RPM conversion/CAN sender, but its built candidate has not reproduced
the reference feedback behavior and its earlier first output faulted with a
CAN TX FIFO error. Next compare the effective reference and candidate CAN
configuration and repair the weak Z path; only then validate the candidate's
CAN output/stop path under the required supervised conditions and continue to
one-minute characterization.

## 2026-12-09 — profile and build provenance comparison

The progress copy already has a working ESP-IDF 6.1.1 / ESP32-S3 build
configuration and a compiled candidate; a missing profile file is not a
compile blocker. The selected progress header is
`chat_outputs/ox-rpm-candidate/board_profile.hpp`. Compared with the earlier
all-axis manual-RPM reconstruction header in the original snapshot, its sensor,
SPI, CAN, wheel routing, direct-RPM limits, and motor-check fields are
identical. The only functional additions in the profile are the +OX controller
and its stabilization-output settings. Header hashes are `b0edafce…f56bd23`
for the manual reconstruction and `9acf9ab8…d311677` for the progress profile.

That comparison does **not** prove the reconstructed profile exactly matches
the binary captured from the working Cube. The saved manual app hash
`bccd4bf4…7db0ff7c` has no matching ELF/map/CMakeCache in the retained build
folders; available build artifacts produce different application hashes. So
the missing item is exact provenance for the image's build inputs, not enough
information to compile. It can be recovered by finding a matching archived
source/build, or narrowed through firmware instrumentation and read-only
comparison of effective CAN initialization/query behavior.

Source inspection also confirms that the current transport changes are small:
the CAN bus source adds a diagnostic-register read, the poller adds counters,
and the diagnostic query experiment disables BRS. The BRS-disabled candidate
already failed to recover replies. No root cause has been established. The
next step is to compare the candidate runtime's CAN initialization and query
behavior against the reference evidence, rather than request another profile
from the operator. No motor command was sent in this forensic pass.
