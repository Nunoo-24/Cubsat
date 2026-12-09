# Cube ADCS — adopted decision baseline v1.0

**Historical one-axis scope:** [baseline 1.1](DECISIONS_BASELINE_v1.1.md) supersedes
the complete-system one-wheel assumption after the user's three-wheel
confirmation. DYN1 remains a scalar regression; inherited rules and dated
evidence below are preserved.

Date: 22 October 2026. **Status: adopted planning baseline under the user's explicit delegation of technical choices.**

## Authority, scope and precedence

The user instructed this planning chat to decide the best choices for the project. This record adopts the choices below; they are no longer recommendations waiting for another approval in this chat. It does not claim that teammates have individually reviewed them or that any implementation or physical test has been completed.

This baseline supersedes the earlier local planning recommendations for the listed decisions. The [shared S1 data contract v0.1](../firmware/SHARED_CONTRACT_v0.1.md) remains the source-level contract; these decisions do not create replacement S1 types or prematurely add future modes. The adopted wire specification is [TMTC ICD revision 0.2](../TMTC_ICD_v0.2.md).

This publication versions the decision baseline, source-level contract and ICD documentation. It does not implement the Python protocol changes, firmware, endpoints or System Explorer update. The relevant owners propagate the decisions through the normal development/review workflow before claiming compatibility. A concrete implementation conflict or new physical evidence may justify a recorded revision; repeating general approval of the chosen architecture is not an extra prerequisite.

## Decisions and remaining evidence

| ID | Adopted decision | Decision status | Remaining delivery/evidence |
|---|---|---|---|
| D-C2-01 | `mode` means application operating mode; initial value `STANDBY`. | Decided. | ICD, fixtures, GS, Simulator and firmware mapping. |
| D-C2-02 | Publish usable attitude only; GS explicitly displays absence and staleness. | Decided. | Publisher/GS implementation and timing tests. |
| D-C2-03 | Exact empty GET_STATUS payload; negative ACK for invalid command payload. | Decided. | Application validation and shared examples. |
| D-C2-04 | Strict JSON integers in [0, 2^53−1] for sequence/time fields. | Decided. | Python/C++ validators and boundary checks. |
| D-BRIDGE | Native C++ library with versioned C ABI; Python uses ctypes. | Decided. | J1 implementation, reset/isolation and parity evidence. |
| D-PLANT | Aligned Yaw model, explicit motor/body torque signs and fixed-step test baseline. | Architecture decided; parameter identification open. | Inertias, friction, actuator limits/response and numerical convergence. |
| D-HARDWARE | Device-independent interfaces plus explicit hardware acceptance procedure. | Interfaces/procedure decided; device confirmation open. | Delivered devices, wiring, scales, calibration and operational limits. |
| D-VISION | Timestamped visual target direction feeds the existing Yaw control chain. | Decided. | Image processing, latency handling, control tuning and pointing tests. |
| D-TRANSPORT | TCP/NDJSON over Wi-Fi; cube server, GS client. | Decided. | Network adapters and separate target execution evidence. |

For the current System Explorer schema, seven records can become `resolved` with this resolution evidence. D-PLANT and D-HARDWARE remain `open` with their resolved architectural scope recorded and their questions narrowed to the missing evidence. Do not represent unmeasured hardware as verified. Resolved decisions do not mark dependent tasks implemented or tests passed.

## 1. Initial wire contract — D-C2-01 to D-C2-04

### Modes and messages

- Map S1 `OperatingMode::Standby` to `SYSTEM_STATUS.data.mode = "STANDBY"`.
- Use the same operating-mode meaning for Simulator and ESP32. Replace the preliminary `SIMULATION` mode example during the coordinated endpoint/documentation update. Endpoint selection identifies simulation versus device context; it is not proof of authenticity.
- Keep the four initial message IDs and existing payload fields. Do not add source, validity, errors, images or future motor/mode commands in this change.
- A valid GET_STATUS produces ACK accepted=true followed by SYSTEM_STATUS. Attitude availability does not prevent a status response. ACK means acceptance, not physical completion.
- Keep per-sender output sequence management; ref_seq is the received command sequence. Both directions may legitimately have the same numeric sequence value.

### Attitude availability and time

- Publish ATTITUDE_DATA only when the existing S1 validation returns Usable. Use rad/rad/s and map body_yaw_rate_rad_s to wire yaw_rate_rad_s; wheel rate is a different quantity.
- No zero substitute, NaN or invalid-data packet. Zero remains a legitimate physical measurement.
- GS displays “no attitude data” until the first valid packet in the current connection, “stale attitude” when local elapsed time since the last packet is **at least 500 ms**, and “disconnected” when the connection closes. Previously received values may remain visibly labelled history.
- A new connection starts with no currently available attitude. Use the GS monotonic receive clock for its timeout; never subtract clocks on different devices.
- Initial telemetry profile: publish at **10 Hz when data is usable**; caller-supplied S1 maximum sample age is **250000 us**. These are configurable test defaults, not universal sensor/control limits or measured network guarantees. The C2 harness tests publication mapping without requiring a periodic network service.
- Sender t_ms, application uptime_ms and acquisition/estimate timestamps remain distinct. Suppression of attitude packets does not provide immediate remote invalidity notification; the GS timeout defines that initial limitation.

### Command validation and errors

| Input to the cube command endpoint | Required behavior |
|---|---|
| Valid envelope, GET_STATUS, exactly data={} | Positive ACK, then SYSTEM_STATUS. |
| Valid envelope, GET_STATUS, any non-empty object data | Negative ACK, no SYSTEM_STATUS; keep connection. |
| Valid envelope, unknown command identifier | Negative ACK; keep connection. |
| ACK, SYSTEM_STATUS or ATTITUDE_DATA sent in the command direction | Log and close without replying; avoid ACK loops. |
| Invalid representation, UTF-8, framing, size or common envelope | Log and close; do not manufacture a response/reference from an untrusted envelope. |

Non-object data is a common-envelope failure. Keep the 1024-byte JSON limit excluding LF and UTF-8 NDJSON framing. Stop processing subsequent frames after a fatal protocol error in the same session. Preserve complete-message order when input arrives fragmented or batched.

### Integer profile

- `seq`, `ref_seq`, `t_ms` and `uptime_ms`: **0 to 9007199254740991 inclusive**.
- `version`: exactly integer 1. Reject booleans, fractional values and float-style representations such as 1.0/1e0 for integer fields; the C++ codec must enforce the same distinctions as Python.
- Store values in an adequate integer type. Do not validate by first converting to floating point. Check range before encoding an internal value.
- Output sequence starts at zero per process and increments per emitted message; reconnect alone does not reset it. On exhaustion, do not wrap silently: stop the session and require explicit process reinitialization. A reboot establishes a new epoch, without global uniqueness claims.
- S1 uint64_t storage remains unchanged. The wire bound is an interface profile, not a replacement internal type.

The selected range supports exact integer interchange with binary64-based consumers. [RFC 8259, section 6](https://www.rfc-editor.org/rfc/rfc8259#section-6).

Migration: advance the ICD document revision to **0.2**, retaining envelope `version=1`. The application behavior was preliminary/unimplemented; nevertheless, document the narrowed integer range and changed SIMULATION example explicitly and update all relevant consumers together. Existing Python code does not yet enforce the new upper bound. Do not call it compliant until updated/tested.

## 2. Native simulation bridge — D-BRIDGE

Choose a native library built from the same portable C++17 algorithm sources used by ESP-IDF, with a small **C ABI** called from Python through **ctypes**. Host and ESP32 have different binaries; shared sources and declared behavior are the reuse target.

The ABI adapter translates to/from canonical S1 C++ types. It does not introduce competing firmware data definitions. Expose versioned operations for instance creation/destruction, reset and synchronous step as the corresponding features become available. Use fixed-width fields, declared layout/version/size, explicit calling convention, checked argtypes/restype, return codes and unambiguous buffer ownership. Keep C++ exceptions, STL objects and hidden allocation ownership out of the ABI.

Python owns simulation time and scheduling. Core calls do not sleep or read wall-clock. Each instance has its own algorithm state; reset clears history, integrals, availability and epoch-dependent data. Noise seeds and scenario parameters are recorded.

Step convention: now_us is the start of the interval and dt_us is finite in its converted duration, positive and representable without timestamp overflow. Deliver timestamped measurements, update the implemented algorithms, compute the command, then advance the plant over that interval. Next time is now_us+dt_us. No hidden extra advance in the binding. Plant truth is retained separately from noisy/modelled measurements for validation.

The initial scheduler is single-threaded. HTTP from the AE prototype may remain a local exploratory adapter but is not the canonical SIL bridge. Binding capability and argument/return declarations are documented in [Python 3.14 ctypes](https://docs.python.org/3.14/library/ctypes.html).

Required delivery evidence: direct native and Python-driven calls agree, two instances are independent, reset reproduces a scenario and clocks do not depend on real-time execution. This is separate from embedded timing measurements.

## 3. Plant convention and test configuration — D-PLANT

Initial physical scope: **one aligned reaction wheel controlling Yaw**. Logical right-handed axes remain X forward, Y left, Z up; positive Yaw follows the right-hand rule. Publish Yaw in [-pi, pi); retain continuous angle privately if useful.

Define omega_b as body Yaw rate and omega_rel as wheel rate relative to body. Absolute wheel rate is omega_b+omega_rel. J_b excludes the free axial spin inertia of rotor/wheel; J_w includes the wheel/rotor parts that spin together. Account explicitly for fixed components and mounting offsets without double counting.

Plant input tau_m is motor torque **on the wheel**. The attitude controller requests body reaction torque; convert sign once in Motor Command & Status. With signed internal resisting torque tau_f and external body torque tau_ext, the ideal aligned model is:

```text
J_b * d(omega_b)/dt = tau_ext - tau_m + tau_f
J_w * d(omega_b + omega_rel)/dt = tau_m - tau_f
H = (J_b + J_w) * omega_b + J_w * omega_rel
dH/dt = tau_ext
```

This is the selected ideal-model derivation, not a calibrated hardware result. Gimbal friction is external; wheel/motor bearing friction is internal. Distinguish requested from applied torque and implement configured actuator response/limits before plant input. Zero torque and Disabled remain distinct.

Initial **software test profile**, adjustable with recorded evidence:

| Operation | Initial period |
|---|---|
| Continuous plant integration, fixed-step RK4 | 1 ms |
| Acquisition/estimation/control update | 10 ms (100 Hz) |
| Simulated camera frames | 50 ms (20 Hz) |
| Telemetry publication | 100 ms (10 Hz), subject to usable data |

These periods do not establish controller stability or ESP32 capacity. Treat discontinuities such as stiction/impacts explicitly; do not assume a smooth RK4 update handles them. Check convergence by reducing the integration step before accepting performance results.

Dynamics owns a parameter registry: name, definition, SI unit, value, source, uncertainty where known and revision. Hypothetical fixtures are allowed only as labelled software scenarios. Actual J_b/J_w, friction, torque/current/speed limits and actuator response remain identification work. Hardware cannot be enabled using arbitrary simulator numbers.

Required evidence: conservation of total angular momentum when external torque is zero, correct body/wheel reaction signs, convergence and parameter provenance. Architecture is decided; numerical identification remains the open scope of D-PLANT.

## 4. Device interfaces and acceptance — D-HARDWARE

Use the guide as the expected bill of materials; actual device identity, wiring and calibration require inspection. Do not select a camera driver solely from the two guide references.

Adopt normalized SI/body-frame sensor outputs, explicit calibration ownership and separate Disabled/MotorTorque/RelativeWheelSpeed requests when implemented. Wheel feedback means relative-to-body speed. Supply sensor/motor/battery validity and available fault information without pretending unavailable feedback exists.

Initial simulated detector input is **GRAY8, 320×240**, with configurable dimensions. Image metadata includes capture timestamp, dimensions, stride, format and buffer length/ownership. Conversion/decompression belongs in an adapter; the physical camera need not natively produce that format. A borrowed view lasts only for the processing call; asynchronous use requires explicitly owned/transferred storage. Do not create these future types during S1 simply because this interface choice exists.

Before physical operation, each owner records device/reference/revision, applicable documentation, wiring/power review, addresses/pins, scale/sign/offset and a communication/readout test. Additional evidence:

- Motor: operational limits, watchdog/expiry, Disabled behavior and faults before actuation.
- Camera: memory/PSRAM configuration, orientation, intrinsics, capture latency and frame lifetime.
- Battery: actual divider/ADC conversion and justified operational thresholds.

Actuation remains disabled by default. The interface and acceptance process are decided; the original hardware confirmation question stays open until its evidence exists.

## 5. Visual/inertial pointing — D-VISION

Select **timestamped visual reference updates feeding the existing Yaw control chain**. Camera processing produces target availability and signed angular bearing; IMU/estimation tracks body motion between frames. The GS supervises/logs and does not close the pointing loop.

Convert pixels using calibrated intrinsics and explicit image/body sign mapping. Do not assume pixel-right equals positive Yaw. A missing target is distinct from zero angular error.

Use the estimate/history at capture time: target direction is the wrapped sum of estimated Yaw at capture plus measured target bearing. Hold/update this direction as the reference and compensate body rotation up to the current control instant. Reuse the Yaw/body-rate loops and motor interface. The initial between-frame approximation does not assume the moving-target test is already solved.

This is visual feedback for pointing, not a claim that a moving visual target uniquely identifies absolute heading or gyro bias. No mandatory EKF is introduced at this stage.

On image loss, retain the last target direction and continue inertial hold while the estimate and actuator limits remain usable. Support the required 2 s occlusion test; if the absence lasts longer, remain explicitly in visual-degraded hold rather than initiating an unvalidated search or inventing zero error. Reacquisition updates the reference through the configured limiter. An unusable inertial estimate removes permission for active control and requests the defined disabled/fault transition. Hardware behavior of that transition must pass the motor acceptance procedure.

Loss of GS connectivity alone does not cancel autonomous pointing. Future mode implementation must expose its local degraded state appropriately through an agreed telemetry extension; no new mode string or payload is introduced now. Rate/acceleration limits, gains and recovery transitions are configured and tested in C6/C9 before their demonstration, using the chosen architecture.

## 6. First physical transport — D-TRANSPORT

Choose **TCP over Wi-Fi**, retaining UTF-8 NDJSON v1 and the 1024-byte JSON limit excluding LF. Cube Simulator and ESP32 are servers; GS is a client with selectable endpoint. The codec remains independent of sockets/network setup.

Initial network profile: ESP32 station mode and GS on the same local test network/hotspot, configurable hostname/IP and port, default TCP port **5000**, one active GS connection per endpoint, manual reconnect in the initial version. Credentials remain local. Internet access is not required. No default BLE or second Wi-Fi mode implementation is added.

ESP-IDF provides TCP/IP sockets support through lwIP; this baseline uses that capability. [ESP-IDF 6.1 lwIP](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s3/api-guides/lwip.html).

C2 remains a byte-fed service/harness; the physical network adapter belongs to C8. Camera frames do not enter the current TMTC envelope; any image channel needs its own contract. The first profile is local laboratory operation, not a public unauthenticated network service.

## Propagation and development order

1. GS/Simulator owners update ICD 0.2 and Python validation/fixtures for the four C2 decisions. Apply the application payload and display rules in their endpoints. Record this decision baseline as authority; report concrete incompatibilities rather than assuming separate historic approvals.
2. Sensing completes S1 under its canonical contract. Control reviews/registers the actual files and verifies joint C1/S1. These decisions do not replace the missing S1 delivery.
3. Control implements C2 in its separate development chat using this baseline and the integrated S1 API. Retain host execution, ESP32 compilation and physical execution as distinct evidence.
4. Simulator and firmware implement J1 through the chosen ABI; Dynamics supplies the parameter registry and the selected model conventions before C3/C4 closed-loop tests.
5. Sensing/Control apply the selected visual architecture when S6–S8/C9 are implemented. Hardware owners complete identification before physical activation; Control/GS apply the selected physical transport in C8.
6. In the System Explorer update, resolve seven choices with this record as evidence. Keep D-PLANT and D-HARDWARE narrowed to the listed evidence gaps; preserve human notes and leave task/test status unchanged unless independent delivery evidence supports a change.

The machine-readable companion `DECISIONS_BASELINE_v1.0.json` is a planning handoff, not an automatically applicable planner patch. Implementation and the official planner update are separately tracked; publication of this record does not establish those deliveries.
