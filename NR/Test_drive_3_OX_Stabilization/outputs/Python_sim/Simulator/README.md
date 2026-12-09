# Simulator

## Three-wheel demonstration

The confirmed project scope is three-dimensional attitude with three reaction
wheels. Run `python -m Simulator --profile webcam3d --gui` for the coupled
quaternion plant and local point tracking. See the
[webcam/3D guide](../Docs/simulator/WEBCAM_3D.md),
[three-axis model](../Docs/dynamics/THREE_AXIS.md), and [ICD 0.3](../Docs/TMTC_ICD_v0.3.md).
Start webcam explicitly or use synthetic replay; images are not stored/uploaded.
World-up supplies the third rotational reference; the point gives two angular
DOF. Controller, feedback and parameters are demo assumptions, not delivered
firmware, S1 estimation, SIL or hardware calibration. The `dynamics` and `webcam`
profiles below retain one-axis DYN1 regressions only.

## Overview
This directory contains the simulation environment used to develop, test, and validate the Cube ADCS before integration with physical hardware.

The simulator will allow the team to evaluate system dynamics, sensor measurements, and control algorithms under different operating conditions.

## Main Objectives
- Model the rotational dynamics of the cube and reaction wheel.
- Simulate motor response and mechanical disturbances.
- Generate simulated IMU and camera measurements.
- Develop and validate attitude control algorithms.
- Evaluate system stability, accuracy, and response time.
- Support Model-in-the-Loop (MIL) and Software-in-the-Loop (SIL) validation, with possible progression to Processor-in-the-Loop (PIL).

## Development Environment
The Level 0 endpoint uses Python 3.10+ and the standard library only.

## Project Status
The `webcam3d` profile also executes the [ICD 0.5](../Shared/protocol/TMTC_ICD.md) control commands
(`SET_CONTROL_GAINS`, `STOP`, `TURN_BY`, `SPIN`, `RETURN_TO_ZERO`, `POINT_AT`, `SEARCH_START`, `HOLD`, `GET_CAPABILITIES`, ...) and, per session,
publishes `CONTROL_STATUS` and `CAMERA_DATA`. Other profiles reject them with `ACK accepted=false`.
The dark point and the plant reset are edited only locally (the SCENE block of the page, or `--scene-point AZ,EL`), never over TMTC.
To reach the simulator from another computer start it with `--host 0.0.0.0` (e.g. `Interfaces/Simulator.cmd --host 0.0.0.0`).

The host Level 0 TCP/NDJSON endpoint follows the adopted TMTC ICD revision 0.2.
It responds to GET_STATUS with ACK then SYSTEM_STATUS (STANDBY), and publishes
usable, explicitly fictitious attitude samples at configurable 10 Hz opportunities.
Sequence numbers survive reconnect; invalid sessions close without fabricated replies.

From the repository root:

```powershell
python -m Simulator
```

For the optional local graphical view:

```powershell
python -m Simulator --gui
```

It opens http://127.0.0.1:8000 with an illustrative rotating cube, yaw/rate,
availability, GS connection and history. Drag/zoom the view or pause the chart;
these controls affect presentation only. The local view does not use the GS
connection or add messages to TMTC. Use `--gui-port` to change its local port
and `--no-browser` to print the URL without opening a browser.

Use `--profile static` for constant attitude, `--profile unavailable` for
status without attitude, or `--dropout-start-s 3 --dropout-duration-s 2` to
exercise data absence and recovery. The default is a deterministic sine fixture.
The default address is 127.0.0.1:5000; `--host` and `--port` are configurable.

## Physical dynamics demonstration

```powershell
python -m Simulator --profile dynamics --gui --motor-torque-duration-s 2
```

This opt-in profile drives the cube, graph and TCP attitude from the DYN1 ideal
body/reaction-wheel plant. A dedicated panel shows wheel-relative/absolute speed,
applied torques and total angular momentum. The page labels physical ground
truth and hypothetical parameters; no sensor/estimator/controller is implied.
The motor pulse stops after two simulated seconds and the frictionless body
continues rotating. Physics integrates retained substeps after a host delay.
See [configuration, expected values and tests](../Docs/dynamics/SIMULATOR_INTEGRATION.md).

See [the Level 0 run, architecture and test guide](../Docs/simulator/LEVEL0.md).
The objectives above describe later work: this endpoint is not a calibrated
physical plant, estimator/controller, native S1 binding, SIL/PIL or hardware result.
