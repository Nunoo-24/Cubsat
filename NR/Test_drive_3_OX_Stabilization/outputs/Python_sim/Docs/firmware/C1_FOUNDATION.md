# C1 firmware foundation

This is the historical C1 architecture record. For the integrated S1-S9 tree,
current startup identity and the Control consumer, use [Sensing integration](SENSING_INTEGRATION.md).

Owner: Control developer. Baseline: SHARED_CONTRACT_v0.1.md (19 October 2026).

## Directory and dependency map

| Logical path after integration | Purpose / owner |
|---|---|
| `CMakeLists.txt` | Native C++17 build and CTest entry; Control |
| `Cube_Firmware/CMakeLists.txt`, `sdkconfig.defaults`, `main/` | ESP-IDF 6.1.x, esp32s3 startup; Control |
| `Cube_Firmware/components/adcs_core/CMakeLists.txt`, `sources.cmake` | One explicit source list for both builds; Control |
| `Cube_Firmware/components/adcs_core/include/adcs/startup_status.hpp`, `src/startup_status.cpp` | Minimal portable startup diagnostics; Control |
| `Tests/firmware/control/` | Native startup smoke target; Control |
| `Docs/firmware/C1_FOUNDATION.md` | Architecture and S1 integration record; Control, reviewed by Sensing |

The portable core is the hardware-independent part of Services/Applications, not a fourth functional layer. C1 needs only a startup diagnostic value. No future modules have placeholder implementations.

- **Drivers:** later ESP-IDF/device adapters live in separate components, outside `adcs_core`. No driver is authored, initialized or called by C1. The framework still builds its necessary system infrastructure.
- **Services:** future pure validation/snapshot services can join `adcs_core`; I/O services/adapters remain outside it. None are pre-implemented by C1.
- **Applications:** `main/app_main.cpp` is platform startup/composition and waiting. Future portable application decisions belong in the core; scheduling, logging, clocks and device handles stay at the platform boundary.

Dependency direction: ESP-IDF `main` -> portable `adcs_core`; the native smoke executable -> that same source library. There are no ESP-IDF, FreeRTOS, clock, JSON, network or device includes/calls in the authored core. IDF supplies common platform build dependencies to its components; those do not become a requirement of the independent native target.

The CMake standard property alone is insufficient in the tested IDF 6.1 build: IDF appends `-std=gnu++26`. The component therefore appends `-std=c++17` after the framework options, and a compile-time assertion checks the effective language version in the portable source. The platform adapter also selects C++17 explicitly. Strict ISO warnings apply to the core; the adapter accepts IDF header extensions.

## Startup behavior and limits

`startup_status()` returns identity (`Cube ADCS`, `0.1.0-c1`), contract label `0.1`, the diagnostic text `Standby`, and `actuation_enabled=false`. There is no mutable mode machine or method for enabling actuation. `StartupStatus` is a Control-owned diagnostic, not a substitute for S1's `TelemetrySnapshot`, `OperatingMode` or sample types. It does not encode telemetry or select a wire mode.

`app_main` logs those diagnostics and ESP app/IDF identity once, then yields in a one-second FreeRTOS delay loop. This delay only prevents busy waiting; it defines no algorithm, telemetry or acquisition rate. No motor commands, GPIO setup, sensors, network or queues are implemented. The false flag is descriptive of this source path; it cannot guarantee the electrical state of future or untested hardware.

The defaults select a generic ESP32-S3 with 2 MB flash, no PSRAM requirement and no board-specific peripheral setup. These are compile defaults, not a claim about the delivered XIAO hardware, flash capacity, console connector or camera. Do not flash before reviewing the actual board configuration. Cross-compilation does not observe startup logs on a board.

## S1 registration without conflicting ownership

1. Sensing delivers its canonical `include/adcs/data_types.hpp`, `sample_validation.hpp`, `telemetry_snapshot.hpp`, optional implementation sources and `Tests/firmware/sensing/`, plus an exact list of files and helper signatures. C1 has none of these definitions and does not need them to build.
2. Control adds only the actual S1 `.cpp` paths to `Cube_Firmware/components/adcs_core/sources.cmake`. Both embedded and native library builds consume this list; do not register the same implementation in two places. Header-only helpers need no source entry.
3. Sensing supplies test sources and any test dependencies. Control registers `add_subdirectory(Tests/firmware/sensing)` in the root host build after reviewing the supplied test manifest, or registers its executables explicitly if no manifest is supplied. Link tests to `adcs_core` and add CTest entries. Do not fabricate placeholder tests or shared types in advance.
4. Rebuild host, run **all** CTest tests, and rebuild esp32s3. Review the actual includes and numerical/time validity boundaries. Add a fixture-fed snapshot/consumer check using the single S1 definitions, including unavailable attitude and explicit caller-supplied time.
5. At that integration, replace or map the private startup state label through S1's single `OperatingMode::Standby` definition as needed. Preserve Standby-only behavior. A local label does not authorize a GS/Simulator wire string or an unavailable-data publication policy.

S1 must not concurrently edit the root/component build manifests. No S1 code was available or validated in C1. Sensing should reproduce the relevant native build and review the consumer boundary before integration. C2/S2 and a Python ABI/bridge remain separate work.

## Reproduction

Use the versioned [Windows build and test instructions](BUILDING.md). They contain
the dependencies, parameterized commands and output policy needed from a fresh
clone; no preparation README or unversioned helper is required. Keep downloaded
tools, builds, logs and local reports under the ignored `chat_outputs/` directory.
Do not commit binaries, caches, downloaded archives or generated sdkconfig.

ESP-IDF structure was checked against the installed 6.1 `hello_world` project and the official [ESP-IDF build documentation](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s3/api-guides/build-system.html). Native tool provenance: [llvm-mingw releases](https://github.com/mstorsjo/llvm-mingw/releases/tag/20260908).
