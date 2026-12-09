# Cube ADCS — TMTC Interface Control Document

**Retained scalar baseline:** [ICD 0.3](TMTC_ICD_v0.3.md) is the additive
three-wheel successor. This revision's framing and legacy message rules remain
inherited; it does not describe the full three-wheel payload.

**Document revision:** 0.2, 22 October 2026 <br>
**Envelope protocol version:** 1 <br>
**Status:** adopted interface baseline; application/network implementation pending

This revision supersedes [revision 0.1](TMTC_ICD_v0.1.md). It records the
[adopted decision baseline](decisions/DECISIONS_BASELINE_v1.0.md), including the
initial application behavior. Adoption does not establish implementation
conformance. At adoption, the Python module implemented only the preliminary
envelope/framing profile. The host implementation described in the
[simulator guide](simulator/LEVEL0.md) now provides the Level 0 endpoint and
updates shared-codec validation; GS/Cube_Firmware/native integration is separate work.

## 1. Roles and framing

- Ground Station (GS): TCP client; operator supervision, presentation and logs.
- Cube Simulator and later ESP32: alternative TCP server endpoints.
- Initial ESP32 transport: Wi-Fi station mode on the same local network as GS.
- Endpoint/port configurable; initial TCP port 5000 and one active GS connection.
- Initial reconnect is explicitly initiated by the operator.
- UTF-8 JSON, one complete JSON object followed by LF (`\n`): NDJSON.
- Maximum JSON representation: **1024 bytes excluding the LF delimiter**.
- Receiver handles partial messages and multiple messages in one received block.
- Reassembly storage must remain bounded; exceeding the limit before LF is fatal.

Simulator/GS can run on the host before any ESP32 network adapter exists. Images
are not part of this envelope; an image channel requires a separate agreement.

## 2. Common envelope

| Field | Required type/value | Meaning |
|---|---|---|
| version | Integer 1 | Envelope protocol version; distinct from this document revision. |
| seq | Integer, 0..9007199254740991 | Sender-managed sequence number. |
| msg_id | Non-empty, non-whitespace string | Exact, case-sensitive message identifier. |
| t_ms | Integer, 0..9007199254740991 | Sender-local monotonic milliseconds. |
| data | JSON object | Message-specific payload. |

The common envelope retains its existing allowance for additional fields; they
are not automatically commands or approved extensions. Required fields retain
their defined types. Integer fields reject booleans, negative/out-of-range
values, fractional numbers and float-style forms such as 1.0 or 1e0. Duplicate
key policy and broader JSON canonicalization are not newly specified here;
producers emit unambiguous objects and codec conformance must not be inferred
from syntax parsing alone.

Finite numeric values are required for attitude payloads. NaN and infinities,
including results of numeric overflow, are not valid attitude values. Parsing
JSON does not replace application validation.

The integer range is selected for exact interchange with binary64-based
consumers. See [RFC 8259, section 6](https://www.rfc-editor.org/rfc/rfc8259#section-6).
Internal S1 timestamps may remain uint64_t; encoding must check wire range rather
than truncate or convert an integer through floating point.

Output seq starts at zero per process and increases for every emitted message.
It is independent of the peer's seq and is not reset by reconnect alone. At
exhaustion, terminate the session and require explicit process reinitialization;
do not silently wrap. Reboot is a new epoch; no global sequence uniqueness is
claimed. ref_seq refers to the request, not the response's own seq.

Sender t_ms is not a synchronized global clock and is not necessarily uptime.
Do not subtract clocks from different endpoints to estimate packet age.

## 3. Initial application messages

| Message | Direction | Required payload |
|---|---|---|
| GET_STATUS | GS → cube endpoint | Exactly `{}`. |
| ACK | Cube endpoint → GS | ref_seq: integer in the common range; accepted: Boolean. |
| SYSTEM_STATUS | Cube endpoint → GS | mode: initial string `STANDBY`; uptime_ms: integer in the common range. |
| ATTITUDE_DATA | Cube endpoint → GS | yaw_rad: finite number in [-pi, pi); yaw_rate_rad_s: finite number. |

Producers emit only these payload fields in this initial profile. Unexpected
payload keys do not authorize new semantics. GET_STATUS rejects every additional
payload key; receiver policy for extra telemetry keys must be coordinated before
an extension relies on it.

mode describes the application operating mode. Internal OperatingMode::Standby
maps to **STANDBY** in both simulated and device endpoints. The old SIMULATION
example is superseded; simulation/device selection is connection context, not an
operating-mode value or a proof of origin. Future modes need their own behavior
and contract update before being transmitted.

uptime_ms is application time since startup, explicitly supplied by the runtime.
yaw_rate_rad_s means **body Yaw rate**, mapped from internal
body_yaw_rate_rad_s; it is not reaction-wheel speed. Internal angles/rates are
rad/rad/s; GS may display degrees.

## 4. Command transaction and errors

| Input to cube command endpoint | Required behavior |
|---|---|
| Valid GET_STATUS with exactly empty data | Send ACK accepted=true, then SYSTEM_STATUS. |
| Valid envelope, GET_STATUS with non-empty object data | Send ACK accepted=false; no SYSTEM_STATUS; keep connection. |
| Valid envelope, unknown command identifier | Send ACK accepted=false; keep connection. |
| Reserved ACK/SYSTEM_STATUS/ATTITUDE_DATA in command direction | Log and close without response; avoid ACK loops. |
| Invalid UTF-8, JSON, framing, size or common envelope | Log and close without manufacturing a ref_seq/response. |

ACK confirms command acceptance only. It is not proof of motion, completion or
reference acquisition. GET_STATUS does not change mode or activate hardware and
does not require ATTITUDE_DATA as a third response.

Non-object data is a common-envelope error. Preserve message order and do not
execute later messages from a session after a fatal error. Valid earlier frames
are processed in order; stream APIs must not silently lose already accepted
commands when a later frame in the same input block fails. Report both completed
work and the fatal receive outcome through the chosen application API.

No reason/error_code field or extra error message is introduced. Automatic
retries/duplicate suppression for effectful commands require a later design;
this first query has no physical side effects.

## 5. Attitude availability and timing

ATTITUDE_DATA is emitted only when the S1 boundary check reports Usable. The
publisher does not turn unavailable/invalid samples into valid-looking zeros or
encode null/NaN/new validity fields instead. A legitimate zero remains usable.

Initial configurable software telemetry profile:

- Publication opportunity every 100 ms (10 Hz), when data is usable.
- S1 max sample age for this publisher: 250000 us, supplied by its caller.
- GS staleness threshold: local receive age **at least 500 ms**.

These are initial test settings, not universal control validity limits, measured
network latency or proved target capacity. Sample time and now must share the
S1 clock domain and epoch. Simulator fixtures must be labelled as test/simulated
sources internally, not misrepresented as physical estimates.

GS shows no attitude data until its first valid packet in the current connection.
It shows stale attitude after the threshold, may retain clearly labelled history,
and shows disconnected when the session closes. A new connection clears current
availability. Its timer uses GS-local monotonic receive time. Packet suppression
does not instantly signal remote invalidity; the timeout is the initial limit.
SYSTEM_STATUS remains available irrespective of attitude availability.

Telemetry period does not define plant, acquisition, estimator or controller dt.

## 6. Conformance and implementation gaps

The shared tmtc_protocol.py provides creation, JSON encoding/decoding, common
validation and bounded incremental reconstruction. Its Level 0 migration:

- decode_message does not itself validate all envelope fields; validate_message
  or a validated stream/application path is required.
- Enforces the 2^53−1 upper bound and strict integer types for seq/t_ms, and
  rejects non-finite JSON numbers including numeric overflow.
- Exposes feed_result with both complete prefix messages and a fatal outcome;
  a session stops at the first fatal frame without losing its valid prefix.
  Legacy feed raises a ValueError subclass carrying completed messages.
- Leaves application behavior to the endpoint. The simulator implements the
  initial command transaction, process sequence state, TCP server and fixture
  availability checks. GS availability UI and embedded/native integration are
  not supplied by the codec or this host endpoint.

The simulator's Python fixture adapter follows the documented S1 validity/time
rules for explicitly fictitious data. It does not implement or replace canonical
S1 C++ types or claim calls through the future native checker/binding.

Required migration checks cover common integer boundaries/types, GET_STATUS
acceptance/rejection, ref_seq, response order, reserved directions, invalid
representation/envelope, fragmented/batched input, fatal-error behavior and
attitude absence/staleness/reconnect. Python and the future C++ adapter use the
same examples. Host execution, ESP32 compilation, network operation and physical
execution are separate evidence dimensions.

The earlier 17 Python protocol test passes are historical evidence for their
covered preliminary behavior, not evidence that this revision is implemented.
Run the appropriate suite after implementation changes and report its actual
result. No new Cube_Firmware/network conformance result is claimed by this document.

## 7. Revision and responsibilities

GS and Simulator owners propagate this adopted interface into their shared
protocol and endpoints. Control owns firmware TMTC/dispatch/encoding; Sensing
owns canonical state/validity/snapshots. The portable algorithm core stays free
of JSON, sockets and ESP-IDF dependencies.

Revision 0.2 retains envelope version 1 but narrows integer range and specifies
the previously preliminary payload/error/availability behavior and initial mode.
Update fixtures/consumers together; older unlimited integers and the SIMULATION
mode example are not compliant with this profile. Adoption records the selected
contract; implementation remains separately tracked.
