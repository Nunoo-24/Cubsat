# Cube ADCS — Design Description Report

**Snapshot:** `Snapshot_2.12.26`
**Report revision:** 1.0, 2 December 2026
**Status:** implementation description; physical acceptance remains limited to
the evidence recorded in the commissioning documents.

## Abstract

Cube ADCS is a three-axis attitude determination and control project for a Cube
platform using inertial and magnetic sensing, a camera and three reaction
wheels. Its software is divided into a Ground Station, a Cube firmware
application, a shared telemetry/telecommand contract, and a deterministic host
simulator. Portable C++ models and validation tests support development before
hardware integration. The Ground Station displays telemetry and issues only
commands that a device advertises as supported.

This report describes the current source organization and interfaces. It does
not assert that every source feature is enabled in the flashed image or
accepted on physical hardware. The current commissioning state is maintained in
[`integration/CURRENT_STATUS.md`](integration/CURRENT_STATUS.md), and confirmed
hardware facts and unresolved connections are maintained in
[`integration/PHYSICAL_HARDWARE_BASELINE.md`](integration/PHYSICAL_HARDWARE_BASELINE.md).

## 1. Purpose and system boundary

The system is intended to acquire sensor and camera measurements, estimate the
Cube attitude, present state and diagnostics to an operator, and eventually
control three reaction wheels locally on the Cube. The Ground Station is the
operator interface and visualization client; it is not the real-time control
loop. The Simulator supplies repeatable host-side protocol and dynamics
scenarios. The `Native_Bridge` exposes selected portable C++ models to the
Python simulator.

The system boundary includes the ESP32-S3 application and board profile, the
Cube's sensors and camera, the motor transport adapter, the Ground Station, the
simulator, and the shared TMTC messages. Hotspot routing is not required for
the direct USB serial transport. Wi-Fi/TCP remains a separate transport.

## 2. Requirements and design principles

- Represent attitude and three wheel channels using shared, timestamped types.
- Validate sensor samples and command payloads before they affect displayed or
  controlled state.
- Keep estimation and control algorithms portable where practical; isolate
  ESP-IDF, serial, TCP, camera and SPI/CAN operations behind adapters.
- Keep the Ground Station responsive by performing transport I/O outside the
  Tk event thread and dispatching bounded events to the UI.
- Advertise device capabilities at runtime. A UI control or compiled handler
  alone is not proof that the connected Cube supports a command.
- Preserve a fail-closed motor profile until channel mapping, safe limits,
  feedback and stop behavior are reviewed for the actual hardware.
- Distinguish ACK acceptance, queued work, completed work and physical motion.
- Record verification scope: host tests, build, flash, live telemetry and
  physical actuator acceptance are different forms of evidence.

## 3. System architecture

```text
 Operator
    │
    ▼
 Ground Station ── USB Serial TMTC ───────────┐
    │                                         │
    └──────────── Wi-Fi/TCP TMTC ─────────────┤
                                              ▼
                                      Cube ESP32-S3 runtime
                                       │       │       │
                                  sensors   camera   optional motor I/O
                                       │
                                portable ADCS core

 Simulator TCP/NDJSON ── Ground Station
          │
          └── Native_Bridge ── portable C++ models
```

The Ground Station is layered into application/session lifecycle, transports,
protocol/telemetry validation, reusable features, views and tabs. Tabs are
display areas that compose feature views; feature logic is stored separately so
it can be reused or debugged independently.

The firmware is layered into `adcs_core` (portable algorithms and data),
`adcs_tmtc` (session parsing, validation and message mapping), `adcs_runtime`
(ESP-IDF tasks and adapters), `sensing_drivers` (board sensor I/O), and
`motor_transport` (SPI/MCP2518FD/moteus support). `main/app_main.cpp` composes
the target application. Detailed file ownership is listed in
[`../project_structure.md`](../project_structure.md),
[`../Ground_Station/project_structure.md`](../Ground_Station/project_structure.md)
and [`../Cube_Firmware/project_structure.md`](../Cube_Firmware/project_structure.md).

## 4. Data and control flow

1. Sensor adapters acquire timestamped samples and report read/error status.
2. Firmware validates readings and updates local observation and estimation
   state. Invalid or missing samples are not represented as valid zero values.
3. The TMTC session serializes supported telemetry and validates incoming
   commands. USB and TCP use the same NDJSON envelope and session logic.
4. The Ground Station validates messages, updates feature controllers and
   renders sensor charts, camera frames, attitude views and status panels.
5. A command is sent only when advertised or locally validated by the selected
   endpoint. The device's ACK indicates only the semantics defined by the ICD;
   it is not proof that a maneuver completed or a motor moved.

The low-battery monitor is Cube-local: it samples pack voltage, applies the
warning threshold and hysteresis, then requests three GPIO output pulses on a
separate task. The warning telemetry lets the Ground Station show a popup. The
recorded fake-low-voltage test showed the popup, but the operator heard no
buzzer sound; the fitted transducer and drive circuit are not identified.

The optional motor feedback path now publishes `MOTOR_SPEEDS` independently of
attitude validity. The Cube reports measured relative wheel speed or explicit
unavailability; the Ground Station converts valid rad/s to RPM and shares one
model between Overview and Cube Diagnostics. Existing `MOTOR_DIAGNOSTICS` carries
separately timed current, voltage, torque, mode/fault and temperatures. The
Cube-side abort and fault paths request stops from all three controllers, then
distinguish fresh idle confirmation from an unconfirmed stop. An explicitly
reviewed coast-down window is required by the physical profile and defaults
to disabled. The original fault cause is retained while stop confirmation is
reported separately.
These are source changes awaiting a complete ESP-IDF build and physical CAN
feedback; the default profile still disables motor output.

## 5. Communications and interface

The Ground Station supports USB serial TMTC, Wi-Fi/TCP TMTC, and separate
legacy diagnostic modes. USB TMTC avoids hotspot dependence. A serial console
or diagnostic endpoint is distinct from the NDJSON TMTC endpoint; opening the
same serial device in multiple applications is unsupported. See
[`../Ground_Station/ground_station/README.md`](../Ground_Station/ground_station/README.md)
and [`integration/NEXT_SESSION_HANDOFF.md`](integration/NEXT_SESSION_HANDOFF.md)
for operator setup.

The current shared protocol source is
[`../Shared/protocol/TMTC_ICD.md`](../Shared/protocol/TMTC_ICD.md), marked draft
for review. It builds on the earlier ICD 0.2 framing/session rules and additive
attitude messages. Annex A contains a synchronized copy. The protocol is UTF-8
newline-delimited JSON with bounded frames, sequence numbers, explicit message
IDs and JSON data objects. Capability discovery gates optional commands. See
the ICD itself for exact fields, ranges, response ordering and compatibility.

## 6. Safety and failure handling

- USB framing recovery discards a malformed record and resynchronizes at the
  next line boundary; the Ground Station schedules capped retries after an
  actual transport loss. Manual disconnect disables retries.
- Battery warning is calculated onboard and continues without a live host link.
- Camera and sensor availability are represented as missing/stale/invalid
  states rather than fabricated values.
- Motor output is disabled by the default hardware profile unless the physical
  board configuration and output review gates are satisfied.
- Neither source code, a host test nor a positive ACK establishes safe physical
  actuation. The emergency-stop and link-loss semantics are specified by the
  selected ICD and must be implemented and verified on a device before use.

## 7. Verification and evidence

The repository includes Python tests, portable C++ tests, simulator scenarios,
protocol interoperability checks and ESP-IDF build instructions. The
commissioning status records which test or live device evidence exists. In
particular, distinguish:

| Evidence type | Establishes | Does not establish |
|---|---|---|
| Unit/host test | Tested code behavior for supplied inputs | ESP32 timing, wiring or physical output |
| Successful firmware build | Source compiles for the selected ESP-IDF profile | Image was flashed or is running |
| Flash digest verification | Bytes were written at the selected flash address | Application startup or sensor correctness |
| Live telemetry | Device produced the observed messages during that session | Unobserved features or actuator response |
| Physical actuator test | Observed actuator response under recorded conditions | General safety beyond tested bounds |

See [`integration/CURRENT_STATUS.md`](integration/CURRENT_STATUS.md),
[`firmware/C10_READINESS.md`](firmware/C10_READINESS.md) and
[`integration/COMMISSIONING_KANBAN.md`](integration/COMMISSIONING_KANBAN.md)
for current gates and evidence. These records are authoritative for volatile
device state.

## 8. Outstanding design and acceptance work

The physical camera, buzzer circuit, sensor calibration quality, battery
measurement range, MCP2518FD response, motor channel mapping, node IDs, output
limits and stop behavior must be reconciled with the assembled hardware. The
installed buzzer was silent during a fake-low test even though firmware
diagnostics counted three GPIO pulses. The current low-warning path therefore
has software and popup evidence, but no successful acoustic or USB-disconnected
physical acceptance result. Motor-control source paths remain disabled until
the documented board and safety gates pass.

The detailed sequence to close these items is in
[`IMPLEMENTATION_PLAN.md`](IMPLEMENTATION_PLAN.md).

## Annex A — TMTC Interface Control Document

Annex A is the complete, synchronized interface specification in
[`Design_Description_Report_Annex_Tmtc_ICD.md`](Design_Description_Report_Annex_Tmtc_ICD.md).
Its editable source of truth is
[`../Shared/protocol/TMTC_ICD.md`](../Shared/protocol/TMTC_ICD.md). The source is
currently a draft for team review; the annex does not imply adoption or physical
implementation of every optional command.
