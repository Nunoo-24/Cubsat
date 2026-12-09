# Ground Station

## Overview
This directory contains the Ground Station software, responsible for communication, monitoring, and interaction with the Cube ADCS system.

The application will provide an interface for visualizing system data, sending commands, and evaluating the performance of the attitude control system.

## Main Objectives
- Establish communication with the Cube ADCS.
- Receive and display real-time telemetry.
- Visualize attitude, angular velocity, and motor information.
- Send commands and configure control setpoints.
- Record experimental data for analysis and validation.
- Monitor system status and detect abnormal operating conditions.

## Development Environment
- **Programming Language:** Python
- **Graphical Interface:** PyQt5
- **Data Visualization:** PyQtGraph
- **Numerical Processing:** NumPy

## Project Status
Initial development and architecture definition.

The three-wheel simulator profile adds `ATTITUDE_3D_DATA` under
[ICD 0.3](TMTC_ICD_v0.3.md): body-to-world quaternion wxyz, body XYZ angular
rate and W1/W2/W3 relative wheel rates. Preserve `ATTITUDE_DATA` as a separately
validated Yaw projection. A future client must handle the new message, unit
quaternion, ordering, source context and independent no-data/stale/disconnect
states. Legacy consumers should select a legacy simulator profile. This
directory still has no implemented GS client; the local dashboard is not that
client or proof of GS/ESP32 integration.
