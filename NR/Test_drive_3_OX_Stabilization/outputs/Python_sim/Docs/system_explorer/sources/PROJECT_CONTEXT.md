# Project context and actual status

## Mission

Build a gimbal-mounted cube that autonomously points at a high-contrast visual target using one reaction wheel. Active target pointing is in **Yaw**. Roll and Pitch are damped/disturbance axes, not additional active pointing axes in the current project.

The camera observes the target; inertial sensors provide fast motion information; the estimator and controller determine the required response; the motor accelerates/decelerates the reaction wheel. Ground Station provides supervision, references, telemetry and experiment records. Final autonomous operation is onboard the cube.

## Five-person team

1. Ground Station: Python GUI/client, commands, plots and logs.
2. Cube Simulator: simulated system execution, TCP server, simulated I/O and coupling to the portable core.
3. Dynamics Model: plant equations, parameters, disturbances and true simulated state.
4. Control firmware developer: actuation, controllers, modes, command dispatch and runtime foundation.
5. Sensing firmware developer: acquisition, calibration, estimation, camera/vision, battery and telemetry aggregation.

Other team members may contribute firmware modules later. The simulator, plant model and Ground Station remain needed throughout validation.

## Actual repository state

Snapshot commit: `b9aa321aaca758360f005834ca29006168c50955` on local main, a merge of PR #6 for Level 0 TMTC. The local origin/main reference matched it when inspected; no live remote fetch was performed.

The 13 tracked files are captured under reference/repository_snapshot. The only functional project module is tmtc_protocol.py, with Tests/test_tmtc_protocol.py. The firmware, simulator and ground_station directories contain introductory README files only.

The protocol has message creation, encoding, decoding, common-envelope validation and NDJSON stream reconstruction. It does not open sockets, execute commands, manage reconnects or validate all application payloads. decode_message alone does not validate the full envelope; the stream decoder and encoder invoke validation.

The existing 17 protocol tests passed earlier in this chat. The packaging validation report separately identifies whether the copied reference suite was run. No firmware build/run has been validated for a newly created Cube ADCS application because no such application has been created.

## Hardware and environment

No kit has been received. The guide lists XIAO ESP32-S3 Sense, OV5640 camera, MPU-6050, a magnetometer identified as LIS3MDL in the pinout, motor/reaction wheel and moteus r4.11. The pinout anticipates an external MCP2518FD SPI-to-CAN-FD controller. The hardware configuration, mounting, scales and actual interface electronics require verification when available.

The guide's material table also mentions OV3660 with the base board, alongside OV5640. Do not silently assume which camera is physically delivered. Battery reference: 22.2 V, 1400 mAh, 6S1P. Motor reference in the guide: 5208, Kv330, 600 W. These are document references, not measured performance or authorization for physical tests.

The reference Windows setup documents Python 3.14.8 and ESP-IDF 6.1.0. Requirements pin NumPy 2.5.3, PyQt5 5.15.11 and PyQtGraph 0.14.0, plus supporting packages. Imports were checked in the original workspace. An earlier official hello_world ESP32-S3 cross-build is recorded in SETUP_WINDOWS.md, separate from this project's firmware.

Native PC C++ compiler availability has not been established. An ESP cross-compiler is not proof that native Windows executables can be built. Checking/selecting the host toolchain is part of C1; reproduce setup on each developer's own computer.

## Required progression

| Level | Capability | Guide criterion |
|---|---|---|
| 0 | Environment, response and telemetry. | Code runs/responds and telemetry reaches the computer. |
| 1 | Wheel speed control. | 3000 rpm in <0.5 s, error <2%; explicitly TBC. |
| 2 | Attitude estimation. | Error <2 degrees; drift <2 degrees/minute. |
| 3 | Turn and stop. | 45-degree step; settling within +/-1 degree. No numeric settling time is supplied there. |
| 4 | Visual target detection. | Hits in >98% of frames and at least 15 per second. |
| 5 | Autonomous visual pointing. | Acquire from 30 degrees off-target in <6 s. |
| 6 | Robustness. | Pass the five final demonstrations. |

Final demonstrations: acquire from 30 degrees in <6 s; hold within +/-2 degrees for 60 s; recover from about 20 degrees disturbance in <4 s; follow a slowly moving target; tolerate 2 s visual occlusion and resume autonomously.

The guide distinguishes functional Levels 0-6 from MODEL/SIL/PIL/HIL realism. MODEL is plant-only analysis; SIL executes the reusable control code in simulation; PIL runs firmware on the real processor coupled to simulation; physical integration adds real motor/sensors/structure. Each level closes with a measured demonstration. Hardware arrival can trigger parallel driver work before all simulated levels are complete.

## Deliverables and unconfirmed information

The guide requires TMTC ICD, Design Description, Ground Station software and Cube firmware in the project report. It also includes a later capability to point off-centre according to a Ground Station reference; keep the reference-selection architecture extensible for it.

Assessment deadlines/weights mentioned in older chats have not been verified against the assessment PDF, which was not supplied. Do not turn them into confirmed schedule commitments.

## Simulator decision

Although the guide describes a simulator to be supplied and lists simulator tools as to be confirmed, the current human decision is to plan the simulation internally. The Level 0 TCP mock is initially a communications endpoint using fictitious data; it is not already a validated physical model.

## Workflow and generated files

Follow the copied CONTRIBUTING.md: branches per task from updated main, descriptive commits, PR integration, tests, documentation and review by another member whenever possible. Branch protection and mandatory CI are not established facts.

The original user requires generated chat artifacts to stay inside chat_outputs, locally excluded through .git/info/exclude. That exclusion is not a tracked rule and will not automatically exist in the partner's clone. The partner should establish their workspace boundary with their own human. Never commit credentials, virtual environments or generated build outputs.
