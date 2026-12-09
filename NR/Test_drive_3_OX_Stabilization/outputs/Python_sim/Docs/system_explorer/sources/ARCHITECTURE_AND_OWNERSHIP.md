# Architecture and ownership

## Architectural baseline

The human accepted Python Ground Station, Python Cube Simulator/plant, a portable C/C++ estimation/control core and ESP-IDF hardware integration. C++17 is the starting source-language baseline selected for the new firmware tasks. This is not a claim that the full ESP-IDF firmware runs natively on Windows.

The supplied software diagram has three functional layers:

| Layer | Components | Primary owner |
|---|---|---|
| Device Drivers | IMU/magnetometer, camera and battery ADC. | Sensing. |
| Device Drivers | SPI/CAN-FD/moteus and communication transport. | Control. |
| Handlers/Services | Sensor Acquisition, Attitude Estimation, Image Processing, Telemetry Manager. | Sensing. |
| Handlers/Services | Motor Command & Status, TMTC Service, Command Dispatcher. | Control. |
| Applications | Yaw control, active reference, operating modes and response to actuator/data conditions. | Control, with Sensing supplying health/validity. |

The portable core contains the hardware-independent parts of services and application logic. It is not a fourth functional layer. ESP-IDF/device adapters supply normalized data and consume actuator requests through explicit boundaries.

## English functional view

```mermaid
flowchart LR
  Sensors["IMU / magnetometer adapter"] --> Acquisition["Sensor Acquisition"]
  Acquisition --> Estimation["Attitude Estimation"]
  Camera["Camera / image adapter"] --> Vision["Target Detection"]
  Vision --> Visual["Visual Yaw Error"]
  Visual --> Reference["Reference and Mode Selection"]
  Estimation --> Control["Yaw Attitude / Body Rate Control"]
  Reference --> Control
  Control --> Motor["Motor Command and Status"]
  Motor --> Actuator["moteus / simulated actuator adapter"]
  Estimation --> Telemetry["Telemetry Manager"]
  Vision --> Telemetry
  Motor --> Telemetry
  Wire["GS transport"] --> TMTC["TMTC Service"]
  TMTC --> Dispatcher["Command Dispatcher"]
  Dispatcher --> Reference
  Dispatcher --> Telemetry
  Telemetry --> TMTC
  TMTC --> Wire
```

This is an English interpretation of the source diagrams, not a newly approved controller implementation. Optional visual correction of the estimator is deliberately not added as a mandatory second feedback path. Select one coherent visual/inertial strategy before Level 5.

## Cascade interpretation

For planning, distinguish an outer yaw-angle loop and a body-yaw-rate loop, with an actuator request at the output. The Level 1 wheel-speed test is a separate operating case. Do not use wheel speed as body yaw-rate feedback merely because both use rad/s.

The exact controller structure, gains/rates, limits and use of moteus internal loops are selected with the plant model before their feature. Keep these choices behind the input/output contract. Hardware adapter software and the physical moteus controller are distinct components.

## Communication path

Receive: transport bytes -> TMTC envelope/payload validation -> command dispatch -> application/reference update.

Transmit: producer snapshots -> Telemetry Manager -> approved payload mapping/encoding -> transport.

Sensing owns snapshots, not sockets or the wire encoder. Control owns dispatch/encoding, not a duplicate estimator or direct peripheral polling for every outgoing message. Ground Station/Simulator owners decide TMTC extensions with affected consumers.

## File ownership for the first cycle

These are intended implementation paths relative to an authorized project checkout. They are not files created by this planning package.

| Path / responsibility | Owner |
|---|---|
| Cube_Firmware/CMakeLists.txt, Cube_Firmware/sdkconfig.defaults, Cube_Firmware/main/ | Control, C1. |
| Cube_Firmware/components/adcs_core/CMakeLists.txt and future top-level host build entry | Control, after agreeing source registration with Sensing. |
| Cube_Firmware/components/adcs_core/include/adcs/data_types.hpp | Sensing, S1; single definition of the shared data contract. |
| Cube_Firmware/components/adcs_core/include/adcs/telemetry_snapshot.hpp | Sensing, S1. |
| Cube_Firmware/components/adcs_core/src/telemetry_snapshot.cpp, if an implementation file is useful | Sensing, S1. |
| Tests/firmware/sensing/ | Sensing. |
| Tests/firmware/control/ | Control. |
| Docs/firmware/ architecture/contract records, when integrated into the official project | Both, with a named author per change. |

Sensing can author S1 against this contract before C1 is merged. S1 must not edit root Cube_Firmware/host build manifests concurrently with C1. Supply the new source/test list for coordinated registration. Header-only pieces may be compiled in an isolated local harness. Do not add throwaway duplicate contract definitions to make a branch build.

Control can bootstrap C1 using its own minimal startup path without depending on S1 being merged. Once both are available, add their integration explicitly. Do not require the partner to wait for unrelated motor or network code.

## Ownership does not mean isolation

Both developers review shared interfaces and understand the whole firmware. Every feature's author performs its integration with the consumer. Group level demonstrations are shared; there is no permanent sole integrator.

The Dynamics owner provides plant equations/parameters and helps evaluate controllers. Cube Simulator owns simulation execution/adapters. Both firmware developers own their corresponding portable algorithms. Ground Station remains responsible for operational observation and records through later levels.

## Diagram labels

The explorer uses English translations of the supplied diagram labels. Original diagram images remain in the local planning references; this archived text is an English editorial adaptation of the original label-mapping section.
