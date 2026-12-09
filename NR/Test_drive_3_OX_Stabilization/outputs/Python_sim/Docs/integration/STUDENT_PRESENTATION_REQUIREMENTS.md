# Student presentation: extracted Cube Reaction Wheels requirements

Source: [`4_-_Cube_Reaction_Wheels_STUDENTS_EN.pdf`](../../../4_-_Cube_Reaction_Wheels_STUDENTS_EN.pdf),
20-slide English presentation, titled *Cubo com Reaction Wheels - Apresentacao
aos alunos* (PDF metadata date 22 September 2026). This document extracts its
technical requirements and reconciles them with the current project scope.

## Scope and authority

The presentation's one-wheel yaw demonstrator is an earlier project stage. The
user confirms that stage has already been passed and explicitly sets the current
hardware target and priorities to **three axes**, then a **+Ox stabilization
test**. Retain the presentation's physical principles, hardware references,
quantitative criteria and simulator-to-hardware progression, but do not use its
one-wheel layout as the present acceptance target.

Keep source disagreements visible. The email/diagram and presentation do not
agree on some component variants and battery capacity; neither source proves
the exact as-built revision. The live legacy-firmware X/Y/Z tests establish
three controllable axes for that firmware. They do not establish the current C8
map, current limits, or C8 stop behavior.

## Mission and physical principles

- Reaction wheels exchange angular momentum with the Cube: accelerating a
  wheel in one direction rotates the body in the opposite direction. The system
  does not push against air or the lab. For three-axis control, the measured
  wheel-axis matrix and signs must span and correctly map the three body axes.
- The Cube is intended to hang in a three-ring gimbal. The gimbal frees three
  rotations; the centre of mass must be balanced at the axes' intersection.
  Otherwise gravity produces a persistent torque and consumes wheel authority.
- Bearing friction is a major bench disturbance and differs from the ideal
  simulator. Measure and model it for the bench; do not treat it as wheel
  torque or hide it by increasing controller gain.
- Perception is intended to run onboard: a camera sees a high-contrast black
  point on a white poster, while IMU gyro/accelerometer measurements provide
  faster motion information. The presentation estimates camera rate at about
  20 fps and emphasizes that visual frames are delayed while gyro integration
  drifts. Fuse timestamped camera observations with IMU propagation; keep
  estimator confidence and stale/occluded-target states explicit.
- The Ground Station monitors and commands the Cube. Final image-centering
  control must execute locally on the Cube, rather than depending on a
  low-latency PC link.

## Hardware identified by the presentation

| Subsystem | Presentation item | Notes for this repository |
|---|---|---|
| MCU/camera board | Seeed Studio XIAO ESP32-S3 Sense evaluation board, SKU 113991115, described with OV3660 | The separate camera line below names an OV5640; identify the module actually fitted. |
| Separate camera | OV5640 camera for XIAO ESP32-S3 Sense, SKU 114993115 | Do not assume OV3660 and OV5640 are interchangeable in calibration or firmware. |
| IMU | 3-axis gyro/accelerometer, MPU-6050, 5.5 V, SEN10039 | This agrees with the accompanying component email; a previous recorder reported MPU-6500 at 0x69, so verify the populated sensor/revision. |
| Magnetometer | U Sens 3-axis, ±4/8/12/16 G, SPI/I²C, DigiKey 1528-4479-ND | The supplied pinout also names LIS3MDL on I²C; verify the actual board/module. |
| Wheel motor | **mjbots mj5208**, 5208-size brushless outrunner, 330 Kv, 600 W **peak** | Manufacturer also lists 1.7 N·m peak torque, 7,500 rpm maximum, 193 g with wires and 63×25 mm. A separate manufacturer calibration article reports one sample measured at 0.047 Ω line-to-center resistance, 28.6 µH line-to-center inductance and Kv=304; these constants do not provide a continuous-current/safe-Q-current limit. |
| Motor controller | moteus r4.11, STM32, 44 V, 12 A, CAN-FD | Manufacturer specifies 12 A continuous without thermal management, 32 A with thermal management, and 100 A peak for the controller. These are not the motor's thermal rating. |
| CAN interface | Microchip MCP2518FD over SPI | The presentation/email pinout is GPIO7 SCK, GPIO8 MISO, GPIO9 MOSI, GPIO3 CS and GPIO4 INT. |
| Battery in presentation | Li-Po 22.2 V, 1400 mAh, 6S1P, XT60-F, SKU TAA14006S15X6 | Earlier email/diagram says 6S, 1350 mAh, 150C. Treat as a source discrepancy and use the fitted pack label for electrical limits. |
| Power | 24 V / 3.3 V DC-DC block and battery divider | The supplied D0 divider is 100 kΩ / 13 kΩ. Verify as-built conversion and ADC calibration. |
| Mechanical bench | Cube structure, three-axis gimbal, bearings, reaction-wheel structure and target poster | Balance, suspension geometry, wheel mounting axes and bearing friction require physical measurement. |

The official [mjbots mj5208 product page](https://mjbots.com/products/mj5208),
[motor calibration article](https://blog.mjbots.com/2025/04/24/improving-motor-constant-calibration-in-moteus/)
and [moteus r4.11 product page](https://mjbots.com/products/moteus-r4-11)
provide peak motor data, sample motor characterization and controller current
ratings respectively. The
[moteus `servo.max_current_A` reference](https://github.com/mjbots/moteus/blob/main/Docs/reference/configuration.md#servomax_current_a)
describes the controller's configurable phase-current ceiling. None of these
values supplies the mj5208's continuous-current rating. Do not convert 600 W
peak into a safe continuous current or treat the controller's 12 A/32 A rating
as the motor rating. The Ground Station's percentage-to-current profile remains
unconfigured until a defensible per-motor current/torque limit and actual
controller configuration are established.

## Development levels and source acceptance criteria

The presentation defines a progression from 0 to 6. Its levels 0–3 are the
earlier one-axis foundation; per the user's instruction, that stage is passed
and the current work should prioritize the three-axis motor check and +Ox
stabilization. Preserve the historic values as provenance, not as a reason to
delay current priorities.

| Level | Capability in the presentation | Measurable criterion in the source | Project status/interpretation |
|---|---|---|---|
| 0 — Startup | Build, run, respond and get telemetry to the PC | Code runs and responds | Ground Station telemetry is live on USB and Wi-Fi in the recorded session; current deployment identity still needs readback. |
| 1 — Make it spin | Command speed and hold it despite friction | 3,000 rpm in <0.5 s, error <2% (**TBC** in source) | One-axis/history stage; do not use as the three-axis test's current or power cap. |
| 2 — Know orientation | Turn noisy inertial readings into orientation | Error <2° and drift <2°/minute | Existing saved virtual calibration is host-side; quantify actual Cube attitude error and drift before using it for control. |
| 3 — Turn and stop | Close the one-axis angle loop | 45° step settling within ±1° | User says this prior one-axis stage is passed. Three-axis mapping and +Ox remain current work. |
| 4 — See the point | Detect the black point in imagery | >98% of frames and ≥15 detections/s | Current Ground Station detects/overlays points on USB and Wi-Fi. The presentation calls for onboard perception; this distinction remains to implement/verify. |
| 5 — Point on its own | Feed visual error to the local controller and wheels | From 30° off target, center in <6 s | Future closed-loop visual target control after safe motor test and +Ox commissioning. |
| 6 — Handle the real world | Disturbance/light/target-loss robustness | Five final demonstrations listed below | Future acceptance campaign; **not an immediate priority** per the user's latest instruction. |

The five Level-6 demonstrations in the PDF are: (1) acquire from 30° offset in
under 6 s; (2) hold within ±2° for 60 s; (3) after an approximately 20° shove,
recover within 4 s; (4) follow a slowly moving poster target; (5) tolerate a
2 s camera occlusion and resume without an uncontrolled response. They are
future acceptance criteria, not today's work queue.

## Simulator, bench, and hardware validation

The presentation names two independent progress axes:

1. **Capability levels 0–6:** what the Cube can do.
2. **Realism levels:** model (plant physics only) → SIL (real control code in
   simulation) → PIL (real processor connected to simulation) → HIL (real
   hardware on the bench).

These realism levels advance in parallel with capability levels. Its intended
software rule is to preserve common algorithms/interfaces while swapping
simulated and hardware data providers. For this project, the three-axis
simulator's hypothetical inertia/orthogonal wheel geometry still cannot stand
in for measured Cube parameters or safe motor limits.

The presentation's architecture and planned deliverables are:

- Device drivers, handlers and application/task architecture for IMU,
  magnetometer, camera, motor controller and Ground Station interface.
- TMTC ICD defining PC↔Cube telemetry and telecommands.
- Ground Station supporting real-time graphs and imagery, with a communication
  simulator.
- Firmware phases: IMU/MAG acquisition+telemetry; fixed motor setpoints and
  status; Cube-local IMU/MAG attitude control; camera acquisition/telemetry;
  point detection; autonomous target centering; then arbitrary image-position
  setpoints.
- Deliverables: TMTC ICD, design description, Ground Station software and Cube
  firmware.

The proposed development tools are Git; MSYS2 MINGW64 with GCC/Make; Python,
NumPy, PyQt5 and pyqtgraph for Ground Station/simulation; VS Code, ESP-IDF,
the ESP-IDF extension and Espressif `esp32-camera` for firmware. These are
environment recommendations, not electrical specifications.

## Current work priorities from the user

1. Establish motor range and safe command bounds: preserve the mj5208 published
   peak limits, inspect each moteus controller's configured `servo.max_current_A`,
   and obtain a motor continuous-current/thermal limit. If the manufacturer does
   not publish one, keep it explicitly unknown rather than infer it from peak
   power.
2. Perform the **three-axis motor check** at 10% default, verify X/Y/Z mapping,
   current/velocity/fault telemetry and confirmed stop after each one-second
   slot, and never exceed 50% of the motor's verified maximum. Increase by at
   most 10 percentage points per successful iteration as previously directed.
3. Perform the **+Ox stabilization test** using Cube-local PID, fresh calibrated
   attitude and motor feedback. The Ground Station sets the target/preset and
   displays results; it must not close the control loop on the PC.

The firmware and Ground Station contain host-tested command/PID/stabilization
building blocks, but the C8 physical output profile is still fail-closed. Host
tests or old-firmware 1.2 A runs do not satisfy these three hardware priorities.
