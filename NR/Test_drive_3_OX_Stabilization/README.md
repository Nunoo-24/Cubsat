# AE CubeSat — Test Drive 3: +OX stabilization

This self-contained snapshot is based on the three-axis manual motor-control
firmware source (`3-axis-motor-manual-control-2026-12-06`) and adds a
Cube-local, RPM-domain +OX stabilization controller, Ground Station preset and
START/STOP workflow, and commissioning records. It is an archive folder in
the parent GitHub repository, not a separate Git repository.

## Build

The ESP32-S3 application was built with ESP-IDF 6.1.1 from the tracked board
profile and configuration defaults:

- Profile: `outputs/Python_sim/Cube_Firmware/runtime/board_profile_cube_ox.hpp`
- Kconfig defaults: `outputs/Python_sim/Cube_Firmware/sdkconfig.ox.defaults`
- Image SHA-256: `28564f7d013f3dc00bb74c53978bcdc6fb9577046c2340770dacc8c171ac9659`
- Image size: 1,207,408 bytes; factory app partition: 0x280000 bytes

The compiled `.bin` is attached to the GitHub release for this snapshot. It is
a build candidate, **not a hardware-commissioned firmware image**. See the
status and build instructions in
[`OX_CURRENT_STATUS.md`](outputs/Python_sim/Docs/integration/OX_CURRENT_STATUS.md).

## Current hardware state and known problems

- The latest Cube capture identified the installed image as manual-only; it
  did not advertise the +OX commands.
- In that read-only 60 s capture, X and Y feedback were valid in 575/575
  frames; Z was valid in only 28/575 frames (6 replies from 115 queries).
- Earlier +OX-candidate captures had no valid wheel feedback on any axis and
  reached CAN TX error-passive / TX FIFO error. A supervised START attempt
  faulted on `CAN_TX_FIFO_FULL`, and stop transmission failed.
- No one-minute characterization or four-second +OX acceptance run has
  passed. The candidate must not be presented as stabilized or fully tested.

These are communication/output-path failures observed on the candidate, not a
measured PID-performance failure or proof of defective motors. Details,
profile evidence and remaining work are in the current-status report and the
commissioning Kanban linked below.

## Contents and provenance

- [`Context/HANDOFF.md`](Context/HANDOFF.md) — source snapshot, evidence, and
  next actions.
- [`outputs/Python_sim/Docs/integration/OX_CURRENT_STATUS.md`](outputs/Python_sim/Docs/integration/OX_CURRENT_STATUS.md)
  — current board profile, build identity, and unresolved hardware issues.
- [`outputs/Python_sim/Docs/integration/COMMISSIONING_KANBAN.md`](outputs/Python_sim/Docs/integration/COMMISSIONING_KANBAN.md)
  — current project Kanban.
- [`outputs/Python_sim/Docs/firmware/OX_STABILIZATION_IMPLEMENTATION_PLAN.md`](outputs/Python_sim/Docs/firmware/OX_STABILIZATION_IMPLEMENTATION_PLAN.md)
  — implementation and commissioning plan.

Private flash backups, NVS data, Wi-Fi credentials, raw live captures, and
local build directories are deliberately excluded. The profile contains no
network credentials and reuses runtime network settings stored in NVS.
