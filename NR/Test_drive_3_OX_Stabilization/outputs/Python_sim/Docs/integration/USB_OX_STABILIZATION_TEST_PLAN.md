# +Ox Cube-local attitude stabilization test plan

Status: preparation only. This plan is not evidence that the physical
stabilization path is configured or safe to run. The colleague's Wi-Fi demo
motor test and the local USB firmware are separate systems.

## Purpose and target definition

The requested first attitude target is to align the Cube's body `+X` face with
world/origin `+OX`. In the current API this is
`STABILIZATION_COMMAND {"intent":"START","face":"+X","origin_axis":"+OX","pid_preset":"<active preset>"}`.
The Cube computes the shortest rotation from the current `body_to_world`
attitude that aligns the selected signed body face with the selected signed
world axis. It does not specify a heading about the aligned axis. Confirm that
this is the intended meaning of “+Ox stabilization” before a physical run.

The implementation is Cube-local: TMTC queues the request, the firmware
requires an applied calibration, fresh attitude, fresh motor feedback, a
verified output profile and the named active PID preset, then its stabilization
runtime runs at the firmware task rate. The request ACK means accepted; it does
not mean the Cube began moving or reached the target. An explicit STOP and
Cube status/telemetry are required to establish outcome. USB Ground Station
commands must not own the loop timing.

## Current evidence and blockers

- The protocol parser, readiness checks, local attitude controller and
  runtime stop-on-input-loss, link-loss and critical-battery paths are present
  and host tested.
- The stabilizer's output adapter is enabled only by explicitly verified torque
  writer, feedback path, stop behavior and controller output profile. The
  default example profile does not satisfy those physical gates.
- A local wheel-speed PI controller exists; a D term has now been added as an
  optional per-wheel derivative on measured speed. Its `kd` defaults to zero.
  The local direct RPM command path does not use this controller, and the
  attitude controller's body gains are a separate loop. No physical gains are
  approved or tuned by these code changes.
- Only logical Wheel X / physical X was identified during the colleague
  firmware Wi-Fi test. Y and Z mappings/signs remain unverified for the local
  Cube firmware.
- The immediate post-STOP telemetry/visual discrepancy remains open. Initial
  readings were 3,374–5,570 RPM for about 0.79 s after STOP, while a later
  sample window was near zero and the operator reported the rotor looked
  stopped. Do not start closed-loop testing until synchronized RPM, mode,
  current, fault and command evidence resolves this.
- The required physical RPM ceiling is 3,000 RPM. No local USB physical test has
  shown that the local command path can enforce the ceiling through overshoot
  and coast-down.
- The 6S pack monitor currently measures pack total only. 3.8 V/cell-equivalent
  (22.8 V total) is warning only. 3.5 V/cell-equivalent (21.0 V total) is the
  critical inhibit/stop threshold. Critical handling must keep the Cube awake
  and publishing telemetry; ESP deep sleep is prohibited. No software power-off
  is implemented. Critical behavior must be verified without discharging the
  real battery.
- The local `LowBatteryBuzzer` SOS task was audibly verified on GPIO44 on
  2026-12-04 using a one-shot boot request in a motor-disabled test profile.
  The normal warning transition to this task still needs physical telemetry
  confirmation. The drawing assigns GPIO2, so the profile pin is scoped to the
  currently tested assembly and the drawing mismatch remains.

## Required gates (all must pass before physical stabilization)

1. **Identity and backup:** identify the Cube currently attached, running image,
   board revision and exact candidate image/profile. Take and verify a fresh
   full 8 MB flash backup immediately before any flash. Record SHA-256, flash
   offsets and rollback command. Never use blanket erase.
2. **Board and actuator profile:** establish all three physical wheel-to-slot,
   CAN bus/node, direction/sign, oscillator and bus timing relationships from
   inspected source/config plus read-only evidence. Enable only the verified
   profile. Confirm controller mode, command units, maximum torque/speed and
   motor/bus voltage constraints; do not infer them from another firmware.
3. **Independent motor feedback:** obtain valid, fresh measured speed/current,
   controller mode and fault telemetry for all three wheels using the single
   CAN receive owner. Confirm the GS labels measured values independently of
   targets. Exercise stale data, dropped link, controller fault and stop paths
   in host/simulated tests.
4. **RPM and stop protection:** enforce 3,000 RPM in the Cube. Demonstrate that
   command ramp, update cadence, feedback latency, overshoot, STOP, and
   coast-down remain below it. Agree measured near-zero tolerance, dwell and
   timeout from actual sensor resolution and captured stop data. Stop is
   confirmed only after fresh speed stays within that tolerance for the dwell;
   missing feedback or timeout means stop-unconfirmed and output inhibit.
5. **Attitude inputs:** verify sensor axes/handedness, calibration application,
   attitude frame, world/origin definition and timestamp freshness. Confirm
   `+X` face-to-`+OX` target with an offline quaternion test using the current
   calibration conventions. Check heading ambiguity is acceptable.
6. **Controller configuration:** choose and persist a named PID preset only
   after validating its complete configuration and mapping. Verify active
   preset name/generation from Cube. Begin with conservative, documented
   gains; no gains in this document are tuned values. Keep wheel speed and body
   attitude controllers distinct. Ensure output ownership is exclusive: RPM
   mode, motor check and stabilization cannot command simultaneously.
7. **Battery and buzzer:** verify warning-only behavior at 22.8 V pack average,
   critical output stop/inhibit at 21.0 V, hysteresis/debounce and SOS pattern
   using injected host tests or a safe ADC test seam. Verify audible SOS on the
   local board and verify behavior with USB/GS/network closed. Do not fake the
   production ADC scale or discharge the pack. Confirm hardware power-off
   capability separately; verify critical handling keeps telemetry active and
   never enters ESP deep sleep.
8. **Operator/environment:** user is physically present, Cube is secured on a
   non-slip test fixture with all wheels clear and nobody touching rotors,
   battery is in a known safe state, emergency power disconnect is reachable,
   and operator explicitly confirms readiness for that specific trial.

Any failed, unknown, stale, conflicting or unrepeatable gate means no physical
stabilization. A test countdown cannot substitute for a passed gate.

## Staged procedure

### Stage A — offline and no-output

1. Run the host test suite and the simulator with motor output replaced by a
   recording stub. Test `+X` to `+OX` from identity, small positive and negative
   rotations, a 180-degree edge case, invalid/stale attitude, invalid preset,
   stale/faulted wheel feedback, critical battery, STOP and link loss.
2. Check the target quaternion by rotating body `+X` into world coordinates;
   assert alignment with world `+OX` within numerical tolerance. Separately
   report the unconstrained heading around `+OX`.
3. Plot/log target attitude, estimated attitude, attitude error, body rates,
   target and measured RPM per wheel, torque requests and limited torque,
   feedback ages, faults, mode, battery state and lifecycle/status events.
4. Verify no actuator callback runs when the profile is unverified and that
   each injected fault issues all-wheel STOP and latches output inhibit.

### Stage B — read-only physical readiness

1. Connect the Ground Station over USB and verify image identity, protocol
   capabilities, IMU/calibration state, all-three motor telemetry, battery
   reading, faults and timestamps. Do not start a motion command.
2. Capture a stationary baseline long enough to determine noise, sample period
   and feedback age. Check no stale sample is refreshed as if new.
3. Confirm local physical wheel mapping by staged three-axis motor checks
   first, independently, never simultaneously. Before each permitted movement,
   show an explicit countdown titled with axis, target RPM, duration and
   purpose, and confirm the operator remains ready. Enforce the absolute
   measured ceiling of 3,000 RPM. Abort if measured RPM disagrees with visual
   observation.
4. Capture each STOP through measured rest and resolve the historic discrepancy
   before proceeding. Review and record the chosen stop tolerance, dwell and
   timeout with the measured evidence.

### Stage C — staged closed-loop +Ox trials

Start only after every gate and the separate motor-check acceptance pass.

1. Place the secured Cube at a known, modest initial attitude offset that can
   be recovered with the approved torque/speed limits. Never hand-rotate or
   touch a powered wheel.
2. Verify named PID preset, calibration-applied state, battery-safe state,
   freshness, all wheel modes/faults and exclusive output owner. Show a
   countdown naming `+X` to `+OX`, the selected preset, permitted RPM ceiling,
   initial attitude, and trial duration; obtain operator readiness.
3. Send START once. Record ACK as acceptance only. Observe Cube status and
   telemetry without sending repeated STARTs. Stop immediately for RPM limit,
   wrong-direction response, rising error, stale telemetry, fault, unexpected
   motion, link loss, battery critical state, or operator request.
4. Send explicit STOP and verify every controller receives stop. Continue
   collecting feedback through confirmed rest under the reviewed tolerance and
   dwell. Do not start another trial until output ownership is released and
   stop is confirmed.
5. Repeat only after reviewing the prior log. Increase initial offset or
   duration in controlled steps only if preregistered acceptance limits remain
   satisfied. No gain, torque or speed change may be made live during a run.

## Per-trial record and acceptance

Record UTC timestamp, Cube/build/profile hashes, calibration and preset
generation, initial/target/final quaternion, face/origin interpretation,
attitude error and body rate traces, per-wheel target/measured RPM/current/mode/
fault/age, torque request/limit, battery voltage and state, command sequence and
ACK, operator countdown/readiness, STOP and measured rest times, alarms,
abort reason, and raw capture paths. Label every measured value with its source.

Numerical limits for allowable attitude error, settle time, overshoot, maximum
trial duration, near-zero RPM tolerance and stop dwell are intentionally
unspecified here. Derive and agree them before hardware testing from project
requirements, measured sensor precision and hardware behavior; never invent
them during the run. A successful trial must stay under 3,000 measured RPM,
remain fault-free, reach the agreed attitude/rate bounds for the agreed dwell,
and confirm safe stop. Otherwise record failure and keep output inhibited.

## Resume checklist

- Re-read the current goal handoff and progress log.
- Check USB/Wi-Fi attachment and running image anew; do not rely on old state.
- Resolve all required gates above and log evidence before flashing or motion.
- Start with Stage A. Physical stabilization remains explicitly unapproved by
  readiness evidence until all separate prerequisites pass.
