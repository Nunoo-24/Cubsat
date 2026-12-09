# Cube ADCS project structure

The project is organized around three deliverables: the Design Description Report with its TMTC annex, the Ground Station, and the Cube firmware. `Snapshot_1.12.26` remains the preserved baseline; this dated Git snapshot is tagged `Snapshot_2.12.26`.

## Repository map

```text
.
├── README.md                         # project entry point and common build/run commands
├── implemented_features.md           # implementation status separated from hardware acceptance
├── project_structure.md              # this directory map and file map index
├── Docs/
│   ├── Design_Description_Report.md   # system design report, with Annex A link
│   ├── Design_Description_Report_Annex_Tmtc_ICD.md # synchronized ICD annex
│   ├── IMPLEMENTATION_PLAN.md         # deliverable and snapshot completion gates
│   ├── architecture/                 # organization rules and historical path map
│   ├── firmware/                     # build, component design and acceptance guides
│   ├── integration/                  # physical baseline, commissioning, status and evidence
│   ├── simulator/                    # simulator procedures
│   └── system_explorer/              # offline planning/review application
├── Ground_Station/
│   ├── run.py                         # launcher
│   └── ground_station/
│       ├── app.py                     # application composition
│       ├── application/               # session and lifecycle controller
│       ├── features/                  # reusable feature behavior
│       ├── protocol/ telemetry/       # validation and message models
│       ├── transports/                # USB, TCP and legacy diagnostic transports
│       ├── ui/features/               # reusable display features
│       ├── ui/tabs/                   # Overview, Control, console, telemetry, diagnostics, log
│       ├── ui/widgets/                # reusable Tk widgets
│       └── visualization/             # attitude, camera and chart rendering
├── Cube_Firmware/
│   ├── main/                          # ESP-IDF startup
│   ├── components/adcs_core/          # portable models and algorithms
│   ├── components/adcs_tmtc/          # TMTC parser, validation and handlers
│   ├── components/adcs_runtime/        # tasks, board startup and transport adapters
│   ├── components/sensing_drivers/     # battery, I²C and diagnostics adapters
│   ├── components/motor_transport/     # SPI, MCP2518FD and moteus
│   ├── runtime/                       # local board profile, partitions and defaults
│   └── tools/sensing_recorder/         # receive-only recorder firmware
├── Shared/
│   ├── protocol/                      # canonical TMTC ICD and example frames
│   └── python/                        # shared protocol/command bindings
├── Simulator/                        # TCP endpoint, deterministic fixtures and dynamics
├── Native_Bridge/                    # host interface to portable C++ models
├── Tests/                            # Python, C++, interoperability and UI checks
├── Interfaces/                       # Windows launchers and USB setup entry point
└── tools/                             # engineering scripts and diagnostics
```

Generated builds, Python environments, local SDK downloads, device configuration and session evidence belong outside the published source tree or in ignored local paths. `chat_outputs/` is deliberately local-only.

## Detailed source maps

Each source file in the two main software deliverables has a one-line responsibility in its subsystem map:

- [Ground Station files](Ground_Station/project_structure.md)
- [Cube firmware files](Cube_Firmware/project_structure.md)

The simulator is documented in [its README](Simulator/README.md) and [Level 0 guide](Docs/simulator/LEVEL0.md). Shared interfaces are documented in [the canonical TMTC ICD](Shared/protocol/TMTC_ICD.md). Native bridge responsibilities are described in [the firmware guide](Docs/firmware/J1_NATIVE_BRIDGE.md). Tests are organized by runtime, control, sensing, protocol and application in `Tests/`; their expected commands are in the root README and firmware build guide.

## File order and ownership

Python modules place constants/configuration/data first, then classes/functions, then startup calls under `main()` and the module guard. C++ declarations belong in headers; non-template implementations belong in `.cpp` files. Feature behavior belongs in feature/controller modules. Tabs compose reusable display features, and transports own device I/O. See [CODE_ORGANIZATION.md](Docs/architecture/CODE_ORGANIZATION.md) for exceptions and further rules.
