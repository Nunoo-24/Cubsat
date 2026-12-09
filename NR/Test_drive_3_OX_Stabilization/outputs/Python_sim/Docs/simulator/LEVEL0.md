# Cube Simulator Level 0

## Purpose and scope

The host simulator implements the [TMTC ICD 0.2](../TMTC_ICD_v0.2.md) TCP server.
It is inspired by the AE prototype's explicit environment state, snapshots and
scenario control, but imports no AE code, controller, Ground Station or firmware.

This delivery closes the host endpoint implementation scope. Its attitude comes
from labelled deterministic **fixtures**, not a calibrated dynamics model or
an estimator. The later opt-in
[`dynamics` profile](../dynamics/SIMULATOR_INTEGRATION.md) adds the ideal physical
plant as an explicitly labelled ground-truth demonstration; this document's
fixture descriptions apply to sine/static/unavailable profiles. Neither path by itself complete a group Level 0 demonstration with
the real Ground Station, SIL, PIL or any hardware qualification.

## Run from the repository root

Python 3.10 or later; standard library only. No new third-party dependency.

```powershell
python -m Simulator
```

Defaults: IPv4 loopback 127.0.0.1, TCP port 5000, one active GS, STANDBY,
20-degree sine attitude fixture with an 8-second period, publication opportunities
every 100 ms. Stop with Ctrl+C. Startup/socket errors are reported locally.

```powershell
# Constant zero is a valid sample, not an unavailable-data substitute.
python -m Simulator --profile static --yaw-deg 0

# Status remains available while all attitude packets are suppressed.
python -m Simulator --profile unavailable

# Exercise receiver staleness and later recovery without changing the wire schema.
python -m Simulator --dropout-start-s 3 --dropout-duration-s 2

# Use a configured local-network address when testing a separate GS machine.
python -m Simulator --host 0.0.0.0 --port 5000
```

`--help` lists the fixture and publication settings. These are local startup
settings, not additional telecommands. `--yaw-deg` configures the static profile;
`--amplitude-deg` and `--period-s` configure the sine profile. Sine rate is the
analytic derivative in rad/s. Numeric inputs are validated before listening.
The simulator has no motor command or image-transfer endpoint. Its optional
read-only diagnostic HTTP view is described below; it is not the TMTC service.

## Optional graphical view

```powershell
python -m Simulator --gui
```

The browser opens a local page at http://127.0.0.1:8000. Use `--gui-port` for
another port and `--no-browser` to print the URL without opening a browser.
The view is always bound to loopback, independently of the configured TMTC host.
No third-party package, CDN or internet connection is required.

The page displays:

- An illustrative cube rotating in Yaw about logical +Z, with reference axes
  and the +X body/camera-forward direction. Its geometry is not measured hardware.
- Current Yaw and body Yaw rate in degrees and rad/rad/s.
- Simulation time, uptime, sample availability, GS connection and next wire seq.
- A bounded 20-second Yaw/rate history with gaps for unusable samples.
- The active fixture profile and configured dropout information.

Unavailable or invalid samples are shown as missing values. A retained last
usable pose is visibly marked as history and dimmed; a valid zero remains zero.
The initial no-data cube is illustrative and explicitly labelled unavailable.
Loss of the diagnostic HTTP connection is labelled separately from GS status.

Drag/scroll the cube to orbit/zoom and use Reset view to restore the camera.
Yaw/Rate select the graph quantity; Pause chart freezes only the plot. These
actions do not change the scenario, model time or TMTC commands/publication.

The interface is local simulator instrumentation, not a replacement GS or the
native algorithm bridge. Only GET of fixed assets and `/api/state` is supported;
write requests are rejected. An HTTP worker serves immutable serialized
snapshots captured by the one simulator scheduler every 100 ms. Browser reads
never call step/reset, consume sender sequence or occupy the active GS slot.

## Transaction example

The GS opens one TCP connection and sends the following **on a single line,
followed by LF**:

```json
{"version":1,"seq":0,"msg_id":"GET_STATUS","t_ms":0,"data":{}}
```

The server emits ACK accepted=true, then SYSTEM_STATUS with mode STANDBY and
application uptime. Output seq begins at zero and increments for every emitted
message, including periodic ATTITUDE_DATA. ACK ref_seq points to the request;
the response uses the server's independent seq. The exact server seq depends on
whether any periodic telemetry has already been sent.

GET_STATUS with non-empty data and unknown command IDs receive a negative ACK
and leave the connection usable. ACK/SYSTEM_STATUS/ATTITUDE_DATA in the command
direction close the session without a reply. Invalid framing, representation
or envelope is logged and closes the session. A valid prefix preceding a fatal
frame is dispatched and its replies are drained; later frames are discarded.

GET_STATUS has no actuation side effects and does not force an attitude packet.
SYSTEM_STATUS remains available when attitude is absent, invalid or stale.
There is no source, validity, image, reason or error-code extension to payloads.

## Internal boundaries

| Module | Responsibility |
|---|---|
| Simulator/fixtures.py | Local analytic scenarios, explicit microsecond steps, immutable snapshots, epoch/reset and fixture checks. |
| Simulator/endpoint.py | Clock-explicit command handling, process-wide output sequence and attitude publication decisions. |
| Simulator/server.py | One selector/scheduler, TCP I/O, process clock/uptime, bounded queues and shutdown. |
| Simulator/dashboard.py, Simulator/web/ | Optional read-only local diagnostics and browser rendering; no simulation/control decisions. |
| tmtc_protocol.py | Shared envelope validation, encoding, strict finite JSON parsing and bounded stream reassembly. |

No socket or hidden wall clock belongs to the pure scenario or endpoint.
Reading a fixture does not produce another sample or change the state.
Reset reproduces numeric samples at a new internal epoch; old-epoch samples
are unusable. Two scenarios have independent state.

These Python fixture records are **not** canonical S1 C++ types, a new firmware
contract or an implemented native binding. `check_fixture` applies the documented
S1 v0.1 order for these local test samples: unavailable, invalid numbers/range,
clock/epoch mismatch, future timestamp, stale, usable. Equality at max age is
usable and timestamp zero is valid. The actual native S1 checker must be used
by the future C ABI/ctypes adapter when that delivery exists; no duplicate
firmware definitions or placeholder C++ APIs have been added here.

The server evaluates its analytic fixture on 10 ms simulation-time boundaries.
After a host delay it evaluates the latest boundary instead of running an
unbounded backlog. That is valid for these analytic fixtures; it is **not** the
adopted RK4 physical plant implementation and must not be reused as its
integration policy. The opt-in dynamics profile now integrates the DYN1 plant
on a 1 ms target grid with retained, bounded catch-up work; see the linked
integration guide. Camera sampling, sensor models and shared-core execution
remain future S1/J1 work.

## Time and availability

- Sample timestamp and fixture time: Simulation domain, microseconds, same epoch.
- Wire t_ms: sender-local monotonic milliseconds.
- uptime_ms: elapsed process runtime, independent of model time.
- seq: per process, not reset by reconnect. Exhaustion closes the session and
  stops the server; explicit process restart is required. It never wraps.
- Initial publication opportunities: 100 ms; no catch-up packet burst.
- Initial maximum fixture sample age: 250000 us.
- No usable attitude means no ATTITUDE_DATA, not zero/null/NaN.
- GS staleness at local receive age at least 500 ms is a **GS responsibility**;
  the dropout scenario permits its future integration test.

Disconnect closes the session; the server listens for a new operator-initiated
connection. A second GS is refused while one connection is active. A new session
gets a fresh receive buffer and publication timer, while process seq and uptime
continue. No peer clock is subtracted from the server clock.

## Bounded transport and protocol migration

A receive chunk is at most 4096 bytes. Reassembly retains at most 1024 bytes
excluding LF, even when a larger chunk contains many small messages. Output is
capped at 65536 bytes and reading pauses at a high-water mark; a slow reader
cannot cause an unbounded response backlog. Protocol-error closure drains prior
responses for up to two seconds before releasing the connection.

The shared codec now enforces strict integer 1 for version and [0, 2^53-1] for
seq/t_ms, rejects booleans/float-style integer forms, and rejects NaN, infinities
and overflowed JSON numbers. Additional common-envelope fields remain allowed.

`decode_message` intentionally remains syntax-only; use envelope validation
before dispatch. New applications should call `NDJSONStreamDecoder.feed_result`:
the result contains complete prefix messages and an optional fatal error.
Dispatch the prefix in order, then close on error. Legacy `feed` still returns
a list on success; its ValueError subclass now exposes `.messages` on failure
so that callers can recover the accepted prefix. Neither API may be reused
after a fatal error.

The simulator supplies its own application validation and exact output payloads.
It does not implement the GS UI, command retries for effectful commands,
firmware transport or unauthorised modes.

## Tests

Run the normal offline suite from the repository root:

```powershell
python -B -m unittest discover -s Tests -p "test_*.py" -v
```

The real TCP checks are explicit opt-in so that a restricted environment cannot
be mistaken for a network pass:

```powershell
$env:ADCS_NETWORK_TESTS = "1"
python -B -m unittest discover -s Tests -p "test_*.py" -v
Remove-Item Env:ADCS_NETWORK_TESTS
```

With ADCS_NETWORK_TESTS=1, socket permission failures are test failures.
Without it, the network tests are reported as skipped, not passed.

Coverage includes integer/size boundaries, finite values and numeric overflow,
fragmentation and valid/fatal batches, exact ACK/status order, negative ACK,
reserved directions, sequence exhaustion/reconnect, fixtures/reset/time/age,
absence, dropout/recovery, one GS, bounded batches, EOF handling, and the real
module entry point in a subprocess. Tests use only loopback, ephemeral ports
and bounded lifetimes; server threads/child processes are stopped.

The diagnostic tests also check strict null representation of unusable data,
immutable snapshot reads, static assets, rejection of writes/unlisted paths,
and simultaneous diagnostic access and the independent GS connection.

Host tests do not claim ESP32 compilation, target timing, real GS integration,
physical execution or calibrated plant fidelity. Keep local logs/reports under
ignored chat_outputs; no generated output belongs in the source directories.

## Provenance and remaining work

The AE snapshot reviewed under chat_outputs supplied the ideas of separate
environment state, timed scenarios and inspectable snapshots. Its HTTP fields,
UTC command timestamps, noncanonical axes, virtual pitch/roll authority and
camera channel are not imported into this Level 0 implementation.

Future integrations must follow the versioned [decision baseline](../decisions/DECISIONS_BASELINE_v1.0.md):
one aligned Yaw model with explicit wheel-relative speed and torque semantics;
parameter provenance and numerical convergence; single-threaded scheduling;
and the same portable algorithm sources compiled for a host library with
versioned C ABI/ctypes and for ESP-IDF. No native parity claim is made here.
