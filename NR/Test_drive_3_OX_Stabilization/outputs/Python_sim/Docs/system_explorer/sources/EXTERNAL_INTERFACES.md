# External interfaces and coordination gates

## 1. Ground Station and Cube Simulator: TMTC

Human-confirmed starting behavior:

| Message | Direction | Payload |
|---|---|---|
| GET_STATUS | GS -> cube endpoint | {} |
| ACK | endpoint -> GS | ref_seq, accepted |
| SYSTEM_STATUS | endpoint -> GS | mode, uptime_ms |
| ATTITUDE_DATA | endpoint -> GS | yaw_rad, yaw_rate_rad_s |

Common envelope: version=1, non-negative integer seq and t_ms, non-empty msg_id, object data. UTF-8 NDJSON, one LF delimiter, maximum 1024 JSON bytes excluding LF. Sequence numbers are per sender; t_ms is the sender's local monotonic timestamp, not synchronized across devices and not necessarily uptime.

GET_STATUS receives its ACK and SYSTEM_STATUS. The initial simulator publishes fictitious ATTITUDE_DATA at 10 Hz. ref_seq links the ACK to the command. A valid but unsupported command receives accepted=false. Malformed-message behavior for the initial version is error logging and controlled connection closure. GS detects disconnect and allows a new connection.

The copied ICD/source implement only part of this agreement. GS/Simulator owners must align payload validation, state values, command behavior and documentation. Do not represent that update as already merged.

Before the C2 endpoint integration, agree the meaning of mode and the policy for unavailable embedded attitude data. Keep internal source/validity metadata internal unless the wire contract is explicitly extended. Acknowledged/accepted does not mean a motion command has physically completed.

Do not add motor, camera or estimator commands/payload fields unilaterally. Bring the need and required semantics to GS/Simulator owners before a consumer depends on them. A camera image is not assumed to fit the current 1024-byte envelope.

## 2. Cube Simulator: algorithm boundary

The simulator supplies measurement streams and time to the same compiled portable algorithm code that will be integrated on ESP32. Logical per-step semantics:

- Inputs: one run/epoch, current simulation instant, positive dt, available sensor/visual/actuator status and active application references.
- Core output: estimated state, control demand/actuator request, validity and internal diagnostics appropriate to implemented features.
- Plant advance: consume the explicitly defined actuator request, update physics and generate the next samples.
- Reset: clear algorithm history and stale sample availability for a new run.
- Evaluation: retain ground truth separately from estimator inputs.

Before J1, select native library/C ABI wrapper or another concrete coupling with Cube Simulator. This package fixes source-level data meaning, not binary layout, ctypes/pybind details, threading or network transport for this internal boundary.

Non-real-time deterministic runs are useful on a PC; they do not establish embedded timing. When real time is measured, distinguish algorithm time, sampling time, transport delay and wall-clock timing.

## 3. Dynamics Model: physical meaning

Before C3/C4, coordinate:

- Body and wheel axes/signs, initial yaw and angle wrapping.
- Wheel rate relative to body versus inertial rate; rate feedback used by each control mode.
- Whether input torque is motor torque on the wheel or desired reaction torque on the cube.
- Inertia definitions, friction/disturbance assumptions, actuator limits and parameter provenance.
- Integration timestep, sensor-model timing and reset behavior.

The handoff's logical frame/sign convention may be implemented as a transform at the adapter if the plant uses another convention. Do not silently change shared firmware field meanings to match a private model.

The plant owner provides physics and true state. The Control developer owns the reusable controller implementation with plant-owner support; Sensing owns the estimator. A model-only controller used for exploration must not be presented as the shared embedded algorithm unless it actually is that code.

## 4. Hardware and communication transport

Before physical work, confirm delivered parts, wiring, reference frames, scales and usable device feedback. Pinout references in the guide are starting references, not bench-validated wiring.

Choose one initial embedded communication transport with the endpoint owners before C8. TCP over Wi-Fi is a candidate consistent with the Level 0 TCP prototype; BLE would need its own transport/framing definition. No simultaneous dual-transport implementation is required now.

The motor adapter must preserve logical command meaning while mapping to actual moteus capabilities/scales. Zero torque and disabled drive are different operations. Operational limits, watchdog/expiration behavior and physical-test procedures must be specified before enabling actuation, not guessed in C1/S1.

## 5. Coordination notes ready for humans to use

These are discussion agendas, not messages sent to anyone.

**For GS/Simulator owners:** confirm the four initial payloads, runtime mode values, validity/availability publication policy, GET_STATUS transaction and reconnect/error behavior; identify the official ICD changes needed.

**For Dynamics owner:** review the abstract software frame, body/wheel speed distinction and torque direction; provide the first plant input/output definition and labeled parameter estimates.

**For Cube Simulator owner:** agree a deterministic step/reset contract using the source-level data fields, then choose the concrete compiled-core coupling before SIL integration.

These coordination gates do not block the independent C1/S1 foundation tasks. They do block the later integration that relies on the corresponding decision.
