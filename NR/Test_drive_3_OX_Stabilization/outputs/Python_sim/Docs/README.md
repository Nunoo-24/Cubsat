# Documentation

## Overview
This directory contains the technical documentation associated with the design, development, integration, and validation of the Cube ADCS project.

Its purpose is to maintain a structured record of the system architecture, engineering decisions, communication interfaces, and experimental results.

Start with the [Cube ADCS project guide](PROJECT_GUIDE.md) for the repository
map, Simulator/Ground Station/firmware boundaries, evidence status and current
work order.

For recurring failure modes and recovery steps tied to retained code and logs,
see the [development difficulties and recovery guide](DIFFICULTIES_AND_RECOVERY.md).

For internet access and Cube Wi-Fi at the same time, see the
[Windows PC-hotspot / Cube station-mode procedure](integration/PC_HOTSPOT_CUBE_STA.md).

For the active +OX stabilization image, tracked hardware profile, build
identity, and unresolved commissioning issues, see
[OX current status and board profile](integration/OX_CURRENT_STATUS.md).

For the snapshot deliverables, read the [Design Description Report](Design_Description_Report.md)
and its [TMTC ICD Annex A](Design_Description_Report_Annex_Tmtc_ICD.md), then
the [implementation and review plan](IMPLEMENTATION_PLAN.md). The root-level
[`project_structure.md`](../project_structure.md) and
[`implemented_features.md`](../implemented_features.md) summarize the whole
repository; Ground Station and Cube Firmware each have their own source map and
feature inventory.

## Main Contents
- **System Architecture:** Overall system description, subsystem diagrams, and interfaces.
- **Design Description:** Technical specifications, design decisions, and implementation details.
- **TMTC ICD:** Telemetry and Telecommand Interface Control Document.
- **Component Documentation:** Datasheets, technical references, and hardware specifications.
- **Testing and Validation:** Test procedures, performance requirements, and experimental results.
- **Project Reports:** Technical reports and supporting documentation.

## Documentation Guidelines
All relevant engineering decisions should be justified and documented. Technical information and calculated values should be supported by appropriate references or experimental evidence.

## Project Status

- Current hardware work is three-axis. The earlier one-wheel/yaw stage is
  considered passed. User priorities are **find motor range → three-axis motor
  check → +Ox stabilization**; final vision/robustness tests are later.
- C8 motor and stabilization paths exist in source and pass host tests, but the
  physical output profile is fail-closed. The old firmware's 1.2 A runs are
  historical evidence, not a safe continuous rating or percentage mapping.
- Start with [Real Cube principles](../Real-Cube-principles.md) for objective
  status and priorities, [hardware baseline](integration/PHYSICAL_HARDWARE_BASELINE.md)
  for confirmed facts/open limits, and
  [student presentation requirements](integration/STUDENT_PRESENTATION_REQUIREMENTS.md)
  for source requirements and quantitative levels.
- [Current commissioning status](integration/CURRENT_STATUS.md)
  summarizes the live state, limits and next actions. The full dated record is
  preserved in the [implementation log](integration/IMPLEMENTATION_LOG_2026-11-27_28.md).
- [Next-session handoff](integration/NEXT_SESSION_HANDOFF.md) contains the
  operator's PowerShell/WSL USB and hotspot setup, Ground Station launch
  commands, and the supervised three-axis run gates. The concise
  [commissioning Kanban](integration/COMMISSIONING_KANBAN.md) tracks task state.
- [Ground Station and Cube roadmap](integration/ROADMAP_GROUND_STATION_BOTH_LINKS_2026-11-28.md)
  is the actionable work sequence. [Motor check log](integration/MOTOR_CHECK_LOG_2026-11-27.md)
  and [recovered Wi-Fi firmware analysis](integration/RECOVERED_WIFI_MOTOR_FIRMWARE.md)
  preserve historical physical evidence.
- [Simulator principles](../Simulator-principles.md) explain the model and
  transferable controller/vision ideas. They are not physical limits or test
  evidence.

C1 firmware foundation documentation is available:

- [Ground Station integration and acceptance gate](integration/GROUND_STATION_PHASE1.md).
- [Communication validation and physical acceptance gate](integration/COMMUNICATION_PHASE2.md).
- [Offline commissioning, phases 2–7](integration/OFFLINE_COMMISSIONING_PHASES3_7.md).
- [Historical hardware arrival plan](integration/HARDWARE_ARRIVAL_PLAN.md) is
  retained as a superseded pointer to the current baseline and handoff.
- [Cross-platform firmware build and validation](firmware/BUILDING.md): WSL,
  Windows, Linux and macOS instructions; distinguish portable host tests from
  ESP-IDF 6.1 firmware builds. Platform checks are marked by actual evidence.
- [Architecture, startup behavior and S1 registration](firmware/C1_FOUNDATION.md).
- [TMTC ICD 0.5](../Shared/protocol/TMTC_ICD.md) (draft, builds on [ICD 0.4](TMTC_ICD_v0.4.md)): device-agnostic control commands (PID gains,
  turn, spin, return to zero, search, hold, emergency stop), capabilities and camera telemetry; vocabulary in
  `tmtc_commands.py`. Repository C8 source includes capability-gated handlers;
  consult the [dated commissioning record](integration/CURRENT_STATUS.md) for
  device-specific advertised capabilities and do not infer deployment from
  source support.
- [Cube Simulator Level 0](simulator/LEVEL0.md): run the host TCP/NDJSON endpoint,
  configure fictitious scenarios and reproduce protocol/network tests.

## Dynamics and physical simulation

- [Ideal Yaw model and parameter provenance](dynamics/DYN1.md).
- [Simulator integration: run commands, expected response and tests](dynamics/SIMULATOR_INTEGRATION.md).
- [Isolated plant validation](dynamics/VALIDATION.md).

## Adopted decisions and current interface specification

Current three-wheel successors (23 October 2026):

- [Baseline 1.1](decisions/DECISIONS_BASELINE_v1.1.md): wheel count, coupled
  attitude and explicit remaining identification work.
- [Three-axis model](dynamics/THREE_AXIS.md) and [webcam demo](simulator/WEBCAM_3D.md).
- [ICD 0.3](TMTC_ICD_v0.3.md): additive full state; legacy Yaw preserved.
- [Prospective shared contract 0.2](firmware/SHARED_CONTRACT_v0.2.md): specification
  only, pending canonical S1 delivery and consumer/native integration.

The records below retain historical scope/evidence and inherited rules; their
one-wheel system assumption is superseded, not erased.

- [Decision baseline v1.0](decisions/DECISIONS_BASELINE_v1.0.md), adopted on 22 October 2026 under the project owner's explicit technical delegation. Seven architecture/protocol choices are decided; plant parameter identification and delivered hardware confirmation remain open evidence work.
- [Machine-readable decision handoff](decisions/DECISIONS_BASELINE_v1.0.json), with the suggested planner disposition and remaining delivery evidence; not an automatically applicable patch.
- [TMTC ICD revision 0.2](TMTC_ICD_v0.2.md): adopted payloads, STANDBY mode, integer profile, command/error behavior and availability timing; envelope version remains 1.
- [Shared firmware data contract v0.1](firmware/SHARED_CONTRACT_v0.1.md): canonical S1 source-level specification. Publication does not imply S1 delivery.

These records define the selected contracts. Implementation is tracked separately;
the host endpoint is described in the [simulator guide](simulator/LEVEL0.md).
Adopted choices do not mark tasks implemented, tests passed or hardware verified.
[ICD 0.1](TMTC_ICD_v0.1.md) is retained as a historical preliminary record.
