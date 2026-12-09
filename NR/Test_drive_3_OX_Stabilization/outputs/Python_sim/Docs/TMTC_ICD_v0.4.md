# TMTC ICD 0.4: C6 operating-state reporting

5 November 2026. Additive successor to [0.3](TMTC_ICD_v0.3.md), keeping envelope
version 1, UTF-8 NDJSON, byte/integer limits and all existing message payloads.
C6 implements the internal application modes in shared contract 0.3 and maps
them to the existing `SYSTEM_STATUS.data.mode` string:

| Canonical mode | Wire value | Meaning |
|---|---|---|
| Standby | STANDBY | No permission for active motor torque. |
| WheelSpeed | WHEEL_SPEED | Armed wheel-relative speed control. |
| BodyRate | BODY_RATE | Armed body angular-rate control. |
| Attitude | ATTITUDE | Armed quaternion attitude control. |

The snapshot reports the **effective** mode. Selecting a reference alone leaves
STANDBY; disarm or a latched stop reports STANDBY. Rejected references preserve
the previous accepted goal, lease and effective mode. Enabled zero torque
is distinct from Standby. Mode does not identify data provenance or prove motor
response. `uptime_ms` and GET_STATUS -> ACK -> SYSTEM_STATUS ordering are unchanged.

No arming/mode/reference telecommand is introduced: GET_STATUS remains the only
accepted wire command. C6 actions are typed application/native-test operations.
Future network command authorization, replay/session semantics, status detail and
GS controls must be coordinated in the transport delivery before exposing them.
The existing Python simulator endpoint keeps STANDBY because it does not host C6.
Common Python envelope decoding accepts these strings; adoption by a separate
GS application's mode presentation is not established by that codec check.

Older consumers assuming a closed set containing only STANDBY must adopt this
revision before querying an active C6 application. No field is silently reused
to carry fault/arming diagnostics and no physical endpoint is enabled by C6.
