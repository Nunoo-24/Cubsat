# Firmware

## Overview
This directory contains the embedded software developed for the ESP32-S3 microcontroller, responsible for onboard data acquisition, processing, communication, and attitude control.

## Main Objectives
- Represent full three-axis attitude and three reaction-wheel feedback/requests
  using the canonical S1 successor contract.
- Acquire and process data from the IMU and magnetometer.
- Interface with the motor controller through CAN-FD.
- Acquire camera images and perform onboard target detection.
- Implement attitude estimation and autonomous control algorithms.
- Exchange telemetry and telecommands with the Ground Station.

## Development Environment
- **Microcontroller:** Seeed Studio XIAO ESP32-S3 Sense
- **Framework:** ESP-IDF
- **Programming Language:** C/C++

## Project Status
The C1 foundation contains a portable C++17 startup diagnostic and an ESP-IDF
6.1.x application for `esp32s3`. The application logs software identity and
`Standby`, then waits without application sensor, motor or network initialization.
The objectives above describe future work; they are not implemented by C1.
The integrated S2-S9 stack adds simulated acquisition, calibration/estimation,
synthetic vision, portable I2C drivers, ESP-IDF I2C/ADC adapters, and an S8
candidate interface. See [integration scope and validation](../Docs/firmware/SENSING_INTEGRATION.md).
The default application still starts in Standby with unavailable canonical data;
it does not start acquisition, visual control or physical actuation.
The [C2 TMTC component](../Docs/firmware/C2_TMTC.md) adds a bounded command
session and Python-compatible responses/publication; a network runtime is separate.
The [C3 actuator boundary](../Docs/firmware/C3_ACTUATOR.md) adds three-wheel torque
allocation, command/feedback guards and an explicitly simulated torque adapter.
The [J1 native bridge](../Docs/firmware/J1_NATIVE_BRIDGE.md) lets Python call the
compiled C3 path and drive the independent plant with explicit simulation time.
The [C4 wheel-speed controller](../Docs/firmware/C4_WHEEL_SPEED.md) closes three
relative-speed PI loops with limits and integral reset, tested through that bridge.
The [C5 body controller](../Docs/firmware/C5_BODY_CONTROL.md) adds quaternion
attitude/body-rate laws and a shared S2/S3 estimation composition, validated in
closed-loop simulation with independent noisy sensor readings.
The [C6 application](../Docs/firmware/C6_CONTROL_APPLICATION.md) integrates these
controllers with mode selection, explicit simulated arming/disarming, reference
leases, fault latching and canonical status reporting (contract 0.3 / ICD 0.4).
The [C7 software preparation](../Docs/firmware/C7_MOTOR_TRANSPORT.md) adds optional
SPI/MCP2518FD transport, moteus framing and canonical physical feedback handling.
Kit identification and physical acceptance remain open; startup enables no motor.
The local USB three-axis motor-check implementation is tracked in
[the progress record](../Docs/integration/USB_MOTOR_CHECK_PROGRESS.md). Its
command adapter is in `components/adcs_runtime/src/features/motor_check/`,
while `src/esp_runtime.cpp` supplies the board callbacks and retains the sole
motor feedback poller. `MOTOR_SPEEDS` is emitted independently of attitude.
The default profile has no verified node/bus map or coast-down confirmation
timeout, so it does not advertise or enable motor output. The host test fixture
values are not a physical board configuration. See the
[deterministic handoff](../Docs/integration/Make_USB_Three_Axis_Motor_Check.md)
for the build, USB and hardware gates before any flash or motor check.
The separate fixed-slot one-shot pulse uses `MOTOR_PULSE_START` / `ABORT` only
over USB TMTC, with its own fail-closed profile, one-second Cube timer and
shared MotorPoller feedback. Its configuration remains empty in the example
profile; see [single-pulse progress](../Docs/integration/USB_SINGLE_MOTOR_PULSE_PROGRESS.md).
The [C8 observational runtime](../Docs/firmware/C8_RUNTIME.md) adds optional
Wi-Fi STA/TCP tasks, bounded queues and read-only Sensing/C7 execution. It requires
an explicit build option and local configuration; physical execution/PIL remain open.

## Build and Test

[C9](../Docs/firmware/C9_VISUAL_CONTROL.md) composes S8 visual references with
C6/C5 through a local typed interface. [C10 readiness](../Docs/firmware/C10_READINESS.md)
records regression coverage and the explicit outstanding camera/active-board/
hardware acceptance work. This checkout is not hardware-complete firmware.

Follow the cross-platform [firmware build and validation guide](../Docs/firmware/BUILDING.md).
It covers the portable host build, CTest, and the ESP32-S3 build from the
correct `Cube_Firmware/` ESP-IDF project root. Build output is placed under
ignored `chat_outputs/`; the commands do not flash the Cube. Only ESP-IDF 6.1.x
is accepted by the project. The WSL host build/CTest was verified for this
snapshot; native Windows, Linux and macOS firmware builds were not exercised.

- `main/app_main.cpp`: ESP-IDF startup, logging and cooperative waiting.
- `components/adcs_core/`: portable startup component compiled by both targets.
- `../Tests/firmware/control/`: native startup smoke test.
- [C1 architecture and S1 registration](../Docs/firmware/C1_FOUNDATION.md).

Native test execution and ESP32-S3 compilation have been checked locally.
C4/C5 have the limited compiled-code simulation evidence documented above;
physical board execution, PIL/HIL and a physical TMTC endpoint remain unverified.

See [`implemented_features.md`](implemented_features.md) for a source-versus-
hardware status inventory and [`project_structure.md`](project_structure.md)
for the responsibility of each firmware source file. Start with
[`../Docs/Design_Description_Report.md`](../Docs/Design_Description_Report.md)
for the system design and TMTC annex.

## Three-wheel migration

The user confirmed three supplied wheels on 23 October 2026. Historical Yaw-only
planning is a regression scope, not the complete kit. Prospective
[shared contract 0.2](../Docs/firmware/SHARED_CONTRACT_v0.2.md) specifies quaternion
attitude, body XYZ rates, three wheel rates and timestamp/validity semantics;
[ICD 0.3](../Docs/TMTC_ICD_v0.3.md) defines additive full-state telemetry.
Canonical S1 types, Sensing estimation, C2-C6 and the native bridge are present.
The [C8 observational runtime](../Docs/firmware/C8_RUNTIME.md) adds optional
Wi-Fi STA/TCP tasks and read-only C7/Sensing integration. Default startup remains
unchanged. C8 source now includes a board-configured OV5640 capture task and
bounded JPEG telemetry; physical camera/USB/Wi-Fi acceptance, active onboard
control and hardware/PIL validation remain pending.
Named PID presets are connected in C8 source: the portable validated catalog,
ESP-IDF NVS key/value adapter, TMTC list/save/activate/delete handlers and
Cube-local stabilization runtime share the selected configuration. This path
is not physically verified across save, reboot and readback on the Cube, and
does not mean the default profile enables motor output.
The existing Python demo remains distinct from compiled C4/C5 simulation and
does not validate the missing onboard paths.
