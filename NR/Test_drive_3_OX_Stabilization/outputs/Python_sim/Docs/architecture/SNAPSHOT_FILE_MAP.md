# Snapshot source map

This map describes the files retained in the 2026-12-06 manual motor-control
snapshot. The old migration table pointed to dated Ground Station screenshots
and raw telemetry, which are excluded from the new public snapshot. Use
[`../../HANDOFF.md`](../../HANDOFF.md) for architecture and
[`../SETUP_ALL_PLATFORMS.md`](../SETUP_ALL_PLATFORMS.md) for setup.

| Purpose | Current source |
|---|---|
| Ground Station app and CLI | `Ground_Station/ground_station/` |
| UI shell and tabs | `Ground_Station/ground_station/ui/` |
| Manual wheel RPM UI/plots | `Ground_Station/ground_station/ui/features/wheel_rpm_control.py`, `features/motors/` |
| Ground Station sessions/transports | `application/`, `transports/` |
| Telemetry validation/models | `telemetry/`, `features/motors/` |
| Cube application entry | `Cube_Firmware/main/app_main.cpp` |
| Portable algorithms and shared data | `Cube_Firmware/components/adcs_core/` |
| ESP-IDF runtime/tasks/board seam | `Cube_Firmware/components/adcs_runtime/` |
| TMTC session and codecs | `Cube_Firmware/components/adcs_tmtc/`, `Shared/` |
| CAN-FD/SPI/moteus transport | `Cube_Firmware/components/motor_transport/` |
| Simulator | `Simulator/` |
| Host bridge | `Native_Bridge/` |
| C++ and Python checks | `Tests/` |
| Current project board | `Docs/integration/COMMISSIONING_KANBAN.md` |
| Current detailed continuation | `HANDOFF.md` |

Generated outputs, machine-local board profiles, captures, camera screenshots,
NVS and full-flash images are not source files. Keep them out of Git. The
default tracked board profile initializes no physical peripherals; the
private profile used by the Cube must be reconstructed/reviewed locally before
building its hardware runtime.
