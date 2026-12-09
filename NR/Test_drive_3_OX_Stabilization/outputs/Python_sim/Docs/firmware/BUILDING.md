# Firmware build and validation

This guide matches this repository layout. The ESP-IDF project root is
`Cube_Firmware/` (there is no root-level `firmware/` directory). Building is
different from flashing: the commands here only compile and inspect software.
They do not connect to, erase, or program the Cube.

## Requirements and platform status

- ESP-IDF **6.1.x** for the ESP32-S3 project. `Cube_Firmware/CMakeLists.txt`
  rejects another IDF minor version.
- Install the toolchain using Espressif's official instructions for
  [Windows](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32/get-started/windows-setup.html),
  [Linux](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s3/get-started/linux-setup.html),
  or [macOS](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s3/get-started/macos-setup.html).
  On WSL Ubuntu, follow the Linux setup inside Ubuntu; USB access is a separate
  `usbipd` step documented in [SETUP_ALL_PLATFORMS.md](../SETUP_ALL_PLATFORMS.md).
- The IDF-managed compiler, CMake, Ninja, and Python environment must come from
  the same activated ESP-IDF 6.1 installation. Do not substitute the Ground
  Station `.venv` for IDF's Python environment.

These commands have **not** been verified on Windows, native Linux, or macOS in
this snapshot. WSL host CMake/CTest was run, but the ESP-IDF build could not be
run because the available environment was IDF 5.3.5 and the IDF 6.1 Python
environment was missing. Verify the selected installation before building:

```bash
idf.py --version
```

It must report ESP-IDF v6.1.x. If not, activate the intended IDF installation
first. Espressif's post-install instructions provide the activation command or
shell shortcut for the chosen installation; do not guess an install path.

## Portable host build and tests

These checks use the system C++ compiler and CMake; they do not need ESP-IDF.
Run from the repository root in WSL/Linux/macOS:

```bash
cmake -S . -B .build/host -DCMAKE_BUILD_TYPE=Debug
cmake --build .build/host --parallel
ctest --test-dir .build/host --output-on-failure
```

On Windows, install CMake and the Visual Studio C++ build tools, then run in a
Developer PowerShell or Developer Command Prompt from the repository root:

```powershell
cmake -S . -B .build/host -DCMAKE_BUILD_TYPE=Debug
cmake --build .build/host --parallel
ctest --test-dir .build/host --output-on-failure
```

A successful host build validates portable code; it does not build the ESP32
image or prove hardware behavior.

## ESP32-S3 project variants

All commands below are run from the repository root in the activated IDF
terminal. Keep generated output in the ignored `chat_outputs/` directory:

```bash
mkdir -p chat_outputs/idf-build/minimal
idf.py -C Cube_Firmware \
  -B "$PWD/chat_outputs/idf-build/minimal" \
  -DIDF_TARGET=esp32s3 build
```

The default is a minimal, inert startup image. It does not initialize the
physical sensors, camera, network, battery monitor, or motor outputs. It is not
the image that was used for the Cube's working Wi-Fi Ground Station session.

The runtime is an explicit build opt-in. The tracked example board profile
contains no real hardware values and is deliberately inert. To compile the
runtime with that safe default profile:

```bash
mkdir -p chat_outputs/idf-build/runtime-example
idf.py -C Cube_Firmware \
  -B "$PWD/chat_outputs/idf-build/runtime-example" \
  -DIDF_TARGET=esp32s3 \
  -DADCS_ENABLE_RUNTIME=ON build
```

For a locally reviewed hardware profile, keep the header outside tracked source
(for example under ignored `chat_outputs/`) and pass its absolute path as a
CMake definition:

```bash
idf.py -C Cube_Firmware \
  -B "$PWD/chat_outputs/idf-build/runtime-local-profile" \
  -DIDF_TARGET=esp32s3 \
  -DADCS_ENABLE_RUNTIME=ON \
  -DADCS_RUNTIME_PROFILE_HEADER="$PWD/chat_outputs/board_profile_local.hpp" \
  build
```

Only use a profile whose board wiring, controller routing, clock configuration,
network credentials, and output verification flags have been reviewed for the
specific Cube. This repository intentionally excludes the profile used for the
latest physical Ground Station session because it contains private device
configuration. The public example profile is not a substitute for it.

Other CMake options support compile-only integration checks:

- `-DADCS_COMPILE_SENSING_DRIVERS=ON` includes the sensing adapters.
- `-DADCS_COMPILE_MOTOR_TRANSPORT=ON` includes SPI/CAN-FD transport adapters;
  compiling them does not initialize or command a motor.
- `-DADCS_ENABLE_RUNTIME=ON` includes runtime tasks and networking. Runtime
  startup behavior still depends on the selected board profile.

Use a separate build directory after changing options or IDF versions. To
inspect the result without programming the Cube:

```bash
find chat_outputs/idf-build -type f \( -name 'cube_adcs.bin' -o -name 'cube_adcs.elf' \) -print
sha256sum chat_outputs/idf-build/runtime-example/cube_adcs.bin
```

## Flashing and preserving Cube configuration

This guide intentionally provides **no generic flash or erase command**. The
Cube has board-specific flash offsets, partitioning, NVS configuration, and
private Wi-Fi settings. Before a separately authorized hardware update, inspect
the exact build metadata and binary, identify the connected Cube/serial port,
stop all serial owners, take and verify a full-flash backup, and prepare a
rollback plan. Never use `erase_flash` or blanket erase: NVS contains runtime
configuration. A successful build alone is not permission or evidence to flash.

The ESP32-S3 is intended to remain awake and recoverable. This firmware uses no
application-requested deep sleep, light sleep, or low-battery reboot path.
