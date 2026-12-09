# Cube ADCS — TMTC Interface Control Document

> Historical revision. The adopted specification is [TMTC ICD revision 0.2](TMTC_ICD_v0.2.md). This file preserves the preliminary implementation record; it does not override the new decision baseline.


**Version:** 0.1
**Status:** Preliminary — Level 0
**Project:** Cube ADCS — Avionics and Spacionics 2026/27

## 1. Purpose

This document defines the preliminary Telemetry and Telecommand (TMTC) protocol used for communication between the Cube Simulator and the Ground Station.

The protocol aims to provide a common message format, enabling independent development and future integration of the system's software components.

## 2. Communication Architecture

The preliminary communication architecture uses:

- **Transport:** TCP
- **Message encoding:** JSON
- **Message framing:** NDJSON (newline-delimited JSON)
- **Character encoding:** UTF-8
- **Protocol version:** 1
- **Maximum JSON payload size:** 1024 bytes, excluding the newline delimiter

During Level 0, both the Cube Simulator and the Ground Station will run as Python applications.

The TCP connection and application-level command handling have not yet been implemented.

## 3. Message Structure

Each TMTC message contains five mandatory fields:

| Field | Type | Description |
|---|---|---|
| `version` | Integer | Protocol version; currently 1 |
| `seq` | Non-negative integer | Message sequence number |
| `msg_id` | Non-empty string | Message identifier |
| `t_ms` | Non-negative integer | Sender's monotonic timestamp, in milliseconds |
| `data` | JSON object | Message-specific payload |

The sequence number is supplied by the sending application. Sequence-number management is not implemented in the protocol module.

The timestamp uses the sender's monotonic clock. Timestamps from different devices must not be assumed to share a synchronized time reference.

## 4. Message Encoding and Decoding

A message is serialized into JSON, encoded using UTF-8 and terminated by a newline character (`\n`).

The receiving application identifies complete messages using the newline delimiter.

The protocol supports reconstruction of messages that arrive in multiple TCP fragments and processing of multiple messages received together.

The following non-standard JSON constants are rejected:

- `NaN`
- `Infinity`
- `-Infinity`

Messages exceeding the maximum permitted size are rejected.

## 5. Python Protocol Module

The shared protocol implementation is located in `tmtc_protocol.py`.

| Component | Responsibility |
|---|---|
| `create_message()` | Construct the common message structure |
| `encode_message()` | Validate and serialize a message into NDJSON bytes |
| `decode_message()` | Decode one complete NDJSON message |
| `validate_message()` | Validate the common message fields |
| `NDJSONStreamDecoder` | Reconstruct and validate messages received from a byte stream |

`decode_message()` verifies the JSON representation and requires a dictionary, but does not independently validate all mandatory envelope fields. Full envelope validation is performed by `validate_message()` and used internally by `NDJSONStreamDecoder`.

The protocol module does not establish TCP connections or implement operational commands.

## 6. Planned Level 0 Messages

The initial communication prototype is expected to support the following message types:

| Message ID | Direction | Purpose |
|---|---|---|
| `GET_STATUS` | Ground Station → Cube Simulator | Request system status |
| `ACK` | Cube Simulator → Ground Station | Acknowledge or reject a command |
| `SYSTEM_STATUS` | Cube Simulator → Ground Station | Report operating status |
| `ATTITUDE_DATA` | Cube Simulator → Ground Station | Transmit simulated Yaw and angular velocity |

These messages are planned for the next implementation phase. Their application-specific payloads and behavior are not yet implemented.

## 7. Validation and Testing

Automated tests are located in `Tests/test_tmtc_protocol.py`.

Tests can be executed from the repository root using:

`python -m unittest discover -s Tests -p "test_*.py" -v`

**Current validation status:** 17 automated tests passed.

The tests cover message creation, encoding, decoding, common field validation, message fragmentation, multiple messages per received chunk, invalid JSON constants and message size limits.

## 8. Known Limitations and Future Work

The following items remain outside the current implementation:

- TCP server and client implementation.
- Application-specific validation of command and telemetry payloads.
- Command acknowledgement and execution.
- Sequence-number management and duplicate detection.
- Communication timeouts, reconnection and error recovery.
- Full integration with the Ground Station and Cube Simulator.
- Integration with the ESP32-S3 firmware.

Malformed messages currently cause exceptions. The receiving application must define how these exceptions are handled.

## 9. Version Control

The protocol was initially developed in the branch:

`feature/level0-tmtc-protocol`

Changes shall be tested and reviewed before integration into `main`, following the repository's `CONTRIBUTING.md` guidelines.

Future changes affecting message fields, identifiers or compatibility shall be reflected in this document.

---

**Document status:** Preliminary interface specification for Level 0 development.
