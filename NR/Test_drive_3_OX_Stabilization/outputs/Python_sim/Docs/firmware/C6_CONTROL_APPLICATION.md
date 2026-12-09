# C6: operating modes, references and guarded activation

6 November 2026. C6 composes the actual C4 wheel PI and C5 quaternion/body-rate
controllers in `adcs::ControlApplication`. It consumes canonical S1 estimated
attitude and motor feedback; no device, network, clock or plant truth is read.
The same registered `control_application.cpp` is compiled for host and ESP32-S3.

## State and actions

The canonical enum now defines Standby, WheelSpeed, BodyRate and Attitude in
[shared contract 0.3](SHARED_CONTRACT_v0.3.md). A selected goal is separate from
the effective mode: selection alone leaves Standby. Only an explicit Arm action
with a valid lease and required feedback grants simulated torque permission.
Hardware-origin configuration cannot be armed by this delivery.

| Event | Result |
|---|---|
| Select a different mode | Disarm, select the new goal, clear wheel integrals; Arm is required again. |
| Change the goal in the same active mode | Apply atomically and clear wheel integrals. |
| Renew an identical goal with a newer sequence | Keep integrals; renew from its supplied timestamp. q and -q are equivalent. |
| Invalid or replayed reference | Reject without replacing the previous healthy goal or renewing its lease. |
| Disarm / select Standby | Disable torque, clear goal and integrals. Old sequence history is retained. |
| Bad required data, device fault, expired active reference | Stop, clear goal/integrals and latch the reason. Healthy data alone cannot restart. |
| ClearFault with healthy required data | Clear a data/device/lease fault and remain unarmed. A new goal and Arm are required. |
| Broken control timing | Stop with a timing latch; ClearFault cannot bypass it. Reset with a greater epoch is required. |

One typed action is processed per serialized opportunity. Before an action, the
application checks the previous active mode and lease; a late renewal or a mode
change cannot hide an existing failure. Selection/arming/recovery are local
application operations, **not new telecommands** or a network authorization scheme.

Configuration supplies source, domain/epoch, mounting, C4/C5 gains, wheel torque
and speed guards, maximum step and reference timeout. Defaults cannot arm.
References validate mode, finite representation, quaternion norm, mode-specific
speed bounds and S1 metadata. Sequence must increase strictly for each accepted
reference, including renewals. There is no hidden increment/wrap; exhaustion
requires an explicit new run. Rejected submissions do not consume a sequence.

WheelSpeed requires usable relative wheel speeds and known fault status;
BodyRate/Attitude additionally require usable estimated attitude. All required
sources must match the configuration. Existing S1 precedence, epoch/domain and
future/age checks are retained. No battery, current or thermal thresholds are
invented: these need the physical acceptance specification before hardware use.

The final request contains guarded wheel torques. An enabled zero command is
distinct from Disabled. Saturation remains active with a limited-channel mask;
the application does not fabricate a brake, measured motor response or momentum
unloading. C4 anti-windup remains effective. C5 supplies its existing short-arc
quaternion and rate-limit behavior without a second controller implementation.

## Timing, reset and snapshot

The owner supplies the start of `[now_us, now_us+dt_us)` and applies the returned
torque over precisely that interval. The next start must equal the previous end,
duration must be positive/bounded and addition must not overflow. Variable
durations within the configured maximum are supported. This discrete contract is
not evidence of processor deadlines or physical scheduling; C8 must validate those.

Age equal to a limit remains usable under S1. Disable occurs at the first
control opportunity where a required age exceeds the bound. Commands are held
between opportunities, so this does not guarantee a continuous cutoff deadline.
The stored reference timestamp is never rewritten by a control tick. Only a new
accepted reference renews its lease; the controller receives a fresh local demand
only after that lease has been checked.

Reset accepts a strictly greater epoch and clears time, reference sequence,
faults and PI state. Old-epoch samples cannot arm the new run. Source/domain
configuration changes require a new application instance. Firmware/native code
does not read a wall clock or reset Sensing implicitly; the owner resets the
producer in the same epoch.

Every output uses the existing S1 snapshot builder, preserving supplied attitude,
wheel metadata and independent uptime. Its mode is the effective active mode,
or Standby when disabled. GET_STATUS now uses the explicit
[ICD 0.4 mode mapping](../TMTC_ICD_v0.4.md); unknown enum storage is rejected
before ACK. Existing message IDs/envelope/payload fields remain intact. External
GS mode presentation has not been tested by this delivery.

## Native integration and reproduction

`Native_Bridge/include/adcs_application_bridge.h` adds a host operation to ABI
v1, without changing earlier layouts. `Simulator/native_application.py` declares
every signature and checks config/input/output sizes (320/296/120 bytes).
Sample stamps are versioned-boundary mappings into canonical S1, not alternative
core data types. The binding is simulation-only and has explicit metadata,
goals/actions and resource ownership. On any nonzero ABI result, the owner must
stop using prior torque. Validly represented runtime faults instead return an
explicit disabled/latched result; a timing fault requires epoch reset.

Use [BUILDING](BUILDING.md) with a **new** `ADCS_OUTPUT_ROOT` under `chat_outputs`,
for example `chat_outputs/desenvolvimento_Cube_Firmware/C6/reproduction`. No new
external dependency is required. With GCC/Clang and Python, CTest registers 65
entries. C6 adds `control.application` and `control.application_plant`, extends
the C17 header check, and exercises C2 GET_STATUS from actual application outputs.

The application test checks selection/arm/disarm, all modes, reference update vs
renewal, PI reset, lease equality/expiry, replay, malformed/provenance/clock/epoch
data, device faults, no automatic recovery, timing/overflow, hardware denial and
canonical telemetry. The plant test runs the compiled C6/C4/C5 application with
the separate compiled S2/S3 path (`NativeAttitude` in estimator-only operation).
Python generates noisy sensor readings and advances the independent coupled
plant once per opportunity; plant attitude never enters `NativeApplication`.

Recorded fixture: seed 601, hypothetical orthogonal inertias/mounting, ideal
encoders, 10 ms control / 1 ms plant substeps, wheel torque limit 0.05 N m, speed
guards 400 rad/s, reference timeout 100 ms renewed explicitly every 50 ms,
C4 kp=0.025/ki=0.25/integral bound 0.2 N m, C5 angle gain 1.5 s^-1, rate gains
(0.12,0.15,0.18) N m s, rate bounds 0.8 rad/s, data-age limits 20 ms and internal
wheel viscosity 1e-5 N m/(rad/s). Sensor bias/noise and world magnetic reference
match the declared [C5 fixture](C5_BODY_CONTROL.md).

Across 1337 opportunities, it selects/arms WheelSpeed (10,-8,6 rad/s), changes to
zero BodyRate, then Attitude (45-degree world yaw). The final wheel-stage maximum
speed error is below 1e-10 rad/s, the body-rate-stage norm is 0.000112 rad/s and
the attitude-stage error is below 0.028 degrees. There are 51 limited
opportunities. Invalid-reference, device-fault, wrong-source, stale-IMU and expired
lease cases stop/reject as specified, with explicit recovery and separate
instance/epoch tests. Raw metrics/events and the per-opportunity CSV are written
to `application_metrics.json/.csv` inside the host build directory.

These are results of this particular compiled-code simulation, not calibrated
hardware performance, global stability, SIL acceptance of every module, PIL/HIL
or the final demonstrations. The ESP32 application continues to start in Standby
without application device/network initialization. C7 (physical adapter), C8
(transport/runtime), C9 (visual control) and C10 (robustness/final demonstrations)
remain separate unfinished features.
