# C2 — TMTC service and command dispatch preparation

Date: 21 October 2026. Status: **proposal for discussion, without implementation**.

English translation of the local C2 preparation record. Original path and original SHA-256 are recorded in manifest.json. This document follows C1 closure and distinguishes agreed behaviour from proposals requiring confirmation. It does not update the official ICD or the historical English handoff.

## Objective and expected result

Allow firmware to receive test messages, recognize GET_STATUS and return ACK followed by SYSTEM_STATUS using an S1 snapshot. Verify the path on the computer and compile for ESP32-S3.

Example: GET_STATUS arrives with seq=12; firmware responds with ACK containing ref_seq=12 and accepted=true, then SYSTEM_STATUS containing snapshot mode and uptime. Each response has its own outgoing seq. The response does not activate the motor.

Test input represents bytes a transport would deliver. This is not a real TCP connection, SIL/PIL, physical execution or a complete Level 0 demonstration.

## Available baseline

- C1 integrated into main through PR #7: Standby startup, C++17 core, native tests and ESP32-S3 compilation.
- S1 in development according to the latest user report. Actual signatures and integration are not yet available in main.
- Docs/TMTC_ICD_v0.1.md and tmtc_protocol.py: Python envelope and encoding implementation, without a server, client or command execution.
- Historical EXTERNAL_INTERFACES.md: initial four payloads and agreed behaviours, not yet fully reflected in official ICD/code.
- Historical SHARED_CONTRACT_v0.1.md: internal S1 contract including mode, clocks, source and attitude validity.

Main is the implementation reference. The English handoff is a historical record of starting decisions.

## Proposed scope and ownership

| Part | Owner | C2 delivery |
|---|---|---|
| TMTC reconstruction and encoding | Control | C++ adapter converting NDJSON bytes into validated messages and responses into bytes. |
| Command dispatch | Control | Portable GET_STATUS logic and unsupported-command rejection. |
| Queryable state | Sensing through S1 | Common types and coherent snapshot; C2 consumes the delivered API. |
| Response construction | Control | Explicit snapshot mapping to approved payloads without recomputing estimates. |
| External contract | GS and Cube Simulator owners with firmware | Confirm open decisions and update the ICD before relying on them. |
| Verification | C2 author; Sensing reviews S1 consumption | Boundary and Python/C++ compatibility tests plus ESP32-S3 compilation. |

The JSON codec remains outside adcs_core. Portable logic receives interpreted requests and typed snapshots, without sockets, JSON, FreeRTOS or devices. Select the JSON library and adapter paths during development after checking host/ESP-IDF support. Do not write a custom JSON parser.

Python simulator server, GS client, physical ESP32 transport, controllers, motor, sensors and images remain in their roadmap stages. C2 does not need a new plant-bridge protocol.

## Flow and logical interfaces

1. **Transport/test → TMTC service:** byte chunks, potentially fragmented or containing multiple messages. Reception state must be bounded; maximum JSON size is 1024 bytes excluding LF.
2. **Codec → dispatcher:** validated envelope and interpreted request. Invalid JSON and an unknown command are different outcomes.
3. **Application/S1 → dispatcher:** coherent snapshot and explicit time context. Use actual S1 types without creating second definitions of mode, attitude or snapshot.
4. **Dispatcher → response construction:** acceptance result and required typed data. GET_STATUS produces ACK before SYSTEM_STATUS.
5. **Codec → transport/test:** UTF-8 JSON responses ending in LF; request closure when required by protocol errors. Tests record that action; a socket is closed only once a network adapter exists.

These are responsibilities, not approved C++ signatures. Keep signatures small and compatible with delivered S1. A complete thread/queue architecture is not required at this point.

## Already agreed behaviour

| Case | Behaviour |
|---|---|
| GET_STATUS, data={} | ACK accepted=true, then SYSTEM_STATUS. |
| Valid but unsupported command | ACK accepted=false, referencing received seq. |
| Malformed message | Local error logging and controlled connection closure in the initial version. |
| Sequences | Independent sender counters; ref_seq references the received command. |
| ACK | Confirms acceptance, not physical completion. |
| ATTITUDE_DATA | yaw_rad and yaw_rate_rad_s; the latter maps to internal body_yaw_rate_rad_s. |
| Clocks | t_ms is sender monotonic time; uptime_ms is time since application startup. Neither is the sample timestamp, and synchronization is not assumed. |

GET_STATUS remains useful without available attitude. ATTITUDE_DATA is not a required third response. Fictitious 10 Hz publication belongs to the initial Cube Simulator prototype; it does not require fictitious firmware estimation.

## Proposals to close before corresponding integration

### D-C2-01 — internal and transmitted mode

**Facts:** S1 starts with OperatingMode::Standby. C1 displays Standby locally. The simulator wire example uses SIMULATION. Firmware mode meaning and values are not yet agreed.

**Proposal:** define mode as operational mode and use an agreed Standby value for either waiting endpoint. Simulation/physical execution is a separate dimension from operational mode. Wire spelling and changes to the SIMULATION example need GS/Simulator agreement; do not silently introduce a source field.

**Closure required:** GS/Simulator and firmware document meaning, values and mapping. Until then, Standby is confirmed only as an internal/local state.

### D-C2-02 — unavailable or unusable attitude

**Proposal:** keep SYSTEM_STATUS available and omit ATTITUDE_DATA while S1 evaluation is not Usable. Zero is a valid physical value and must not represent absence. Do not send NaN or add validity/source/null to the current payload without agreement.

If attitude publication is included, use S1 evaluation with application-supplied now, clock domain and max_age. C2 does not choose a universal age threshold. Consumers must distinguish initially missing data from lost updates without displaying stale data as current. Agree the GS indication mechanism/timing with its owner; this proposal does not promise an instantaneous warning when publication stops.

**Closure required:** confirm omission and GS presentation with GS/Simulator. C2 may verify mapping with explicitly labelled fixtures without creating periodic acquisition/publication tasks or claiming real estimation.

### D-C2-03 — incorrect payload for a known command

**Unspecified case:** valid envelope, msg_id=GET_STATUS, but data differs from {}. The general malformed-message rule does not settle this application boundary.

**Proposal:** reject with ACK accepted=false and no SYSTEM_STATUS; reserve closure for representation/envelope/framing errors. Confirm whether extra GET_STATUS payload fields are rejected. Do not invent reason/error_code fields or new error messages.

**Closure required:** common rule and ICD examples confirmed with GS/Simulator.

### D-C2-04 — integer representation in the C++ codec

Python accepts integers without a 64-bit limit; JSON and the current ICD do not specify that limit. Check exact reading/writing of seq, ref_seq, t_ms and uptime_ms when choosing a codec. A library converting all numbers to double may lose precision for large integers.

**Proposal:** agree a common supported range before claiming full compatibility; do not unilaterally impose a protocol ceiling. Test agreed boundaries. The internal S1 uint64_t choice does not itself authorize a wire change.

This is an implementation compatibility check, not a physical-control decision. Automatic retries/duplicate detection remain outside the initial query with no actuation effects; specify them before commands with effects.

## Proposed work sequence

| Step | Work | Exit condition |
|---|---|---|
| C2.0 | Close scope/external decisions; receive/review S1 and integrate C1/S1. | Explicit application contract and actual compilable snapshot. Specification and interoperability examples can proceed while S1 is in development. |
| C2.1 | Portable dispatcher and snapshot query. | GET_STATUS/ACK/SYSTEM_STATUS and rejections checked against actual S1. |
| C2.2 | Codec/adapter and bounded incremental reception. | Python/C++ accept or reject identical fixtures according to agreed rules. |
| C2.3 | Complete input/output byte test with S1 fixtures. | Fragmentation, multiple requests, response ordering and observable errors. |
| C2.4 | ESP32-S3 compilation, documentation and PR review. | Actual C2 components included in the build; differences and limits recorded. |

Start development after dependencies are closed, referencing this plan and S1 delivery. Internal organization may change while preserving contracts and ownership. The original planning record created no official implementation sources, branches, commits or PRs.

## Proportionate C2 completion evidence

- Complete native test: GET_STATUS bytes produce two Python-decodable responses with correct references, order and outgoing seq ownership distinct from the command sender, though numeric values need not differ.
- Preserve known snapshot uptime without conflating the three times.
- Handle unknown commands and invalid payloads according to closed decisions; ACK/telemetry received on the command path must not create ACK loops.
- Check fragmented messages, multiple messages per chunk, byte-size boundaries, invalid UTF-8/JSON and invalid envelopes. An error ends the logical session; do not execute later commands from that session.
- Unavailable attitude must not become valid-looking zeros. A valid example preserves rad/rad/s and body-rate meaning. If attitude mapping is included, use S1 validity results and explicit time parameters.
- Native and ESP32-S3 builds of new modules; C1/S1 and Python-protocol regression. Distinguish host execution from target compilation.
- Report delivered API, registered sources, reproducible examples/results. Separate human external-decision approval from test results.

This evidence closes a service prepared for transport. GS–Simulator demonstration and physical ESP32 communication retain their own roadmap acceptance criteria.
