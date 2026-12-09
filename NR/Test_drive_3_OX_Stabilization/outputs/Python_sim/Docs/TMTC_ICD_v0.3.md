# Cube ADCS — TMTC ICD revision 0.3

23 October 2026. Envelope version **1**, TCP UTF-8 NDJSON, maximum **1024 JSON
bytes excluding LF**. This additive specification inherits every framing,
integer, sequence, GET_STATUS/ACK/status and availability rule from
[ICD 0.2](TMTC_ICD_v0.2.md), except the explicitly extended reserved response set
and the optional 3D profile below. It follows the user's confirmed three-wheel
scope and [baseline 1.1](decisions/DECISIONS_BASELINE_v1.1.md).

## Additive full-attitude profile

`ATTITUDE_3D_DATA`: endpoint -> Ground Station, with exactly:

| Field | Shape / unit | Meaning |
|---|---|---|
| quaternion_wxyz | 4 finite numbers, unitless | Hamilton scalar-first body-to-world rotation. Norm within 1e-6 of one; q and -q represent the same attitude. |
| body_rate_rad_s | 3 finite numbers, rad/s | Physical/estimated body angular velocity about body X/Y/Z, respectively. Not Euler derivatives. |
| wheel_speed_relative_rad_s | 3 finite numbers, rad/s | W1/W2/W3 spin rates relative to body, positive about each declared mounting axis. |

Booleans, wrong lengths, non-finite values, non-unit quaternions and extra/missing
payload keys are invalid. Zero rates and the identity quaternion are usable.
Wheel ordering and axes come from the selected experiment/contract; numbers
alone do not identify mounting or prove hardware provenance. The nominal
fixture uses W1:+X, W2:+Y, W3:+Z, but real geometry remains unverified.

Example (explicitly fictitious):

```json
{"version":1,"seq":43,"msg_id":"ATTITUDE_3D_DATA","t_ms":5400,"data":{"quaternion_wxyz":[1,0,0,0],"body_rate_rad_s":[0,0,0],"wheel_speed_relative_rad_s":[0,0,0]}}
```

No new command, mode, timestamp field or image channel is introduced. Incoming
`ATTITUDE_3D_DATA` at a command endpoint is a **reserved wrong direction**: close
without ACK, preserving only previously accepted frames. GET_STATUS still
produces ACK followed by SYSTEM_STATUS; attitude messages are independent
periodic publication, not required query responses.

## Projection, timing and compatibility

The `webcam3d` host endpoint publishes at the existing configurable 100 ms
opportunities. It validates the full payload independently of legacy projection
availability. It emits usable `ATTITUDE_DATA` first and `ATTITUDE_3D_DATA` next,
with different monotonically increasing sequence numbers, reserving the whole
pair atomically. At sequence exhaustion do not emit half a publication pair.
If the legacy projection is unavailable, publish the usable 3D message alone.

Legacy Yaw is `Rz(yaw) Ry(pitch) Rx(roll)` Euler yaw in [-pi,pi); its rate is the
derivative of this projection, `(q*sin(roll)+r*cos(roll))/cos(pitch)` for body rates
`(p,q,r)`. It reduces exactly to body-Z yaw rate in DYN1. At
`abs(cos(pitch)) <= 1e-4` this host profile suppresses the ill-conditioned legacy
packet. This is an explicit projection rule, not relabelling roll/pitch/body-Z
as yaw rate. Full quaternion/body-rate telemetry stays valid there.

Legacy profiles retain their exact scalar payloads and cadence; no 3D packet is
fabricated for them. An older GS consumer must explicitly tolerate the new
identifier or select a legacy endpoint profile. The common envelope codec alone
does not establish 3D application support. No GS UI or firmware 3D implementation
is implied by this host feature.

For an estimated-state producer, canonical source validity, capture clock/epoch
and age checks remain mandatory before publication. The current host producer
is explicitly **simulated physical truth** at the current integrated instant;
it is not S1 estimation. A missing/invalid source must suppress its message,
never replace values with zero, null or NaN on the wire. GS full-attitude UI
must distinguish no data, stale (initial receive-age threshold >=500 ms) and
disconnection independently of historical/legacy packets. Local scene input and
camera diagnostics are not added to this wire protocol.

## Implementation boundary

`validate_attitude_3d` is a separate shared Python application-payload validator;
`validate_message` remains the common-envelope check. The Simulator reserves the
new response direction and implements coherent physical publication. Embedded
types, C++ validator, GS presentation and native bridge remain coordinated
deliveries under [shared contract 0.2](firmware/SHARED_CONTRACT_v0.2.md).
