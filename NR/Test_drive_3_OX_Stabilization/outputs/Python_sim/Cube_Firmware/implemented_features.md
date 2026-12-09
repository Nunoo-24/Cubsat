# Cube firmware implemented features

This inventory distinguishes compiled source from enabled profile and physical
acceptance. The ESP-IDF build profile and current hardware evidence are
documented in [`../Docs/firmware/BUILDING.md`](../Docs/firmware/BUILDING.md),
[`../Docs/firmware/C10_READINESS.md`](../Docs/firmware/C10_READINESS.md), and
[`../Docs/integration/CURRENT_STATUS.md`](../Docs/integration/CURRENT_STATUS.md).

## Portable core

- Shared timestamped sample and telemetry types, sample validation, sensor
  acquisition and calibration interfaces.
- IMU/MAG estimation pipeline and attitude math, control/application modes,
  wheel-speed and body-control algorithms.
- Camera/image contracts, target detection/tracking and visual observation
  interfaces.
- Battery voltage validation and low-voltage warning state with assert and
  recovery debounce/hysteresis.

## ESP-IDF and hardware adapters

- ESP32-S3 application startup and optional observation/runtime tasks.
- I²C sensor bus, MPU-6050, LIS3MDL and ADC battery adapters.
- Camera capture and bounded JPEG telemetry publication.
- USB Serial/JTAG and Wi-Fi/TCP TMTC transports with shared session handling.
- Distinct Cube-local 3.8 V/cell-equivalent warning with a Morse SOS GPIO task,
  and a latched 3.5 V/cell-equivalent critical actuator inhibit path.
  The local SOS task was physically heard on GPIO44 on the assembled Cube using
  a motor-disabled one-shot test profile. The normal GPIO44 low-warning
  transition still needs physical trigger verification. The supplied drawing
  labels GPIO2, so the profile's GPIO44 is specific to this tested assembly.
  Critical state stops/inhibits configured actuator paths and continues
  telemetry while awake. ESP deep sleep is prohibited for low-battery handling.
- PID preset NVS persistence, optional MCP2518FD/moteus transport, and
  capability-gated motor-check and stabilization paths.
- Optional `MOTOR_SPEEDS` publication reports measured wheel speed independently
  of attitude, including explicit unavailable values. The motor-check abort
  and fault paths wait for fresh idle feedback before claiming a confirmed
  stop; coast-down timeout is an explicit, default-disabled profile field.
  The read-only poller publishes optional per-wheel query/reply/timeout/decode
  counters and per-bus receive/overflow/drain/unmatched-frame counters in
  `MOTOR_DIAGNOSTICS`. A read-only ESP-IDF image including these counters built
  on 2026-12-05; it has not yet been flashed or physically evaluated.
- Receive-only sensor recorder utility.

## Acceptance boundaries

- The low-battery warning and Ground Station popup were exercised with a fake
  low reading. A separate local one-shot SOS test was heard on GPIO44. The
  real ADC-triggered warning-to-SOS path has not yet been acoustically tested.
- USB telemetry, camera and sensor behavior have prior live evidence; the
  latest stored commissioning state is authoritative for dates and limitations.
- Motor output is disabled by the default hardware profile. The existence of
  transport, motor-check or stabilization code is not physical motor acceptance.
- An ESP-IDF build or flash digest does not prove that the image booted or that
  a peripheral works. Use only the evidence recorded for the specific image.
