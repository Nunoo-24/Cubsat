# C2: portable TMTC session

C8 update: the optional [observational runtime](C8_RUNTIME.md) now supplies actual
nonblocking TCP sockets and onboard Wi-Fi STA task preparation. C2 remains the
same codec; board execution/PIL and physical endpoint acceptance are still open.

C6 update: [ICD 0.4](../TMTC_ICD_v0.4.md) extends the effective mode strings
reported by GET_STATUS. The bounded session and accepted command set remain as
defined here; mode/arming actions belong to the typed [C6 application](C6_CONTROL_APPLICATION.md).

C2 implements the command endpoint of [ICD 0.2](../TMTC_ICD_v0.2.md) and the
optional publication profile of [ICD 0.3](../TMTC_ICD_v0.3.md), consuming the
canonical S1 `TelemetrySnapshot`. It is transport-independent; no Wi-Fi, socket,
device initialization or motor command is introduced here.

## Files and ownership

| Location | Responsibility |
|---|---|
| `adcs_core/include/adcs/command_dispatch.hpp` | Pure typed command decision; no JSON, heap, clock or I/O. |
| `adcs_tmtc/include/adcs_tmtc/session.hpp` | Bounded receive/session state and synchronous output callback. |
| `adcs_tmtc/src/session.cpp` | JSON adapter, envelope validation, response encoding and sample publication checks. |
| `adcs_tmtc/third_party` | Pinned MIT runtime parser source and license; see its provenance record. |
| `Tests/firmware/tmtc` | Native boundary tests, byte-stream harness and Python interoperability. |

The ESP-IDF `main` requires the component, so its source really is cross-compiled.
The current startup loop does not yet create a transport or invoke the session.

## Application contract

The owner serializes calls on one `Session`, provides a coherent S1 snapshot,
sender monotonic milliseconds, and an `OutputSink` that copies/consumes bytes
before returning. Return `false` on output failure; the session becomes fatal.
There are no background tasks or global session state.

- `GET_STATUS` with `{}` emits accepted ACK, then SYSTEM_STATUS (STANDBY/uptime).
  Unavailable attitude does not prevent this transaction.
- A valid unsupported command or nonempty GET_STATUS data emits negative ACK.
- Malformed input, invalid envelope, wrong-direction reserved response, output
  failure or sequence exhaustion stops processing; no later request executes.
  Previously completed output remains delivered, including a valid prefix.
- At most 1024 JSON bytes are buffered, excluding LF. CR in CRLF counts toward
  the bound. No LF means no dispatch. Raw NUL, BOM, invalid UTF-8, non-finite
  numbers and non-integer envelope numbers are rejected. Duplicate members
  follow the existing Python last-value policy.
- The parser's finite numeric representation is double/int64/uint64. Extremely
  large numeric literals in ignored extra members can be rejected by the library
  even when Python's arbitrary-precision integer accepts them. This limitation
  does not affect any specified envelope or application field. Lone Unicode
  surrogate escapes are also rejected as invalid Unicode.
- `reconnect()` clears partial bytes and fatal state, preserving the process
  sender sequence. Do not reconstruct the session on every TCP reconnect.
- Integers preserve the ICD range 0..2^53-1. Sequence slots for a response or
  publication pair are checked together before its first output. A transport
  failure can still interrupt actual delivery after the first packet; the
  application closes the connection and does not retry effects automatically.

`publish_attitude` is an opportunity supplied by the owner, not a scheduler. It
checks S1 validity, representation, domain, epoch, timestamp and caller-provided
age. No usable attitude means no packet. Legacy Yaw follows the canonical Euler
projection and is omitted at its singularity. 3D publication additionally needs
usable wheel feedback from the same source; the wire carries no validity/source
fields, so unavailable wheel values cannot be replaced with zeros. This source
check does not claim simultaneous capture; the caller owns snapshot coherence.
When both packets are usable, legacy comes first. No Sensing estimate is modified.

## Reproduction and evidence

Use the host and ESP32-S3 recipes in [BUILDING](BUILDING.md), with a **new**
`ADCS_OUTPUT_ROOT` under `chat_outputs`, for example
`chat_outputs/desenvolvimento_Cube_Firmware/C2/reproduction`.
No additional installation is needed for JSON. With Python enabled the suite
registers 54 tests; C2 adds `control.tmtc_session` and
`control.tmtc_python_interop`. The latter executes the real C++ harness, feeding
the existing Python codec's corpus at chunk sizes 1, 7 and 2048, compares decoded
responses, then validates emitted 3D telemetry with `validate_attitude_3d`.

Examples can also be piped into `adcs_tmtc_cli` in the host build directory;
the harness uses explicitly fictitious values (uptime 1234 ms, sender 17 ms).
It is an executable test adapter, not a board endpoint or a sensor simulation.

Native execution, Python interoperability and target compilation are distinct
evidence. Neither the byte-stream harness nor a successful cross-build is TCP,
PIL, a flash/run on hardware, or a completed Level 0 demonstration with the GS.
The next features add actuator/control contracts and, separately, transport.
