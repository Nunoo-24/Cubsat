# Cube ADCS — Three-axis manual motor-control snapshot

This repository contains the Ground Station, ESP32-S3 firmware source, shared
TMTC protocol, host simulator, tests, and project handoff for the snapshot
**3 axis motor manual control - 6.12.26** (2026-12-06).

Start here for setup and normal operation. Read [HANDOFF.md](HANDOFF.md) for
the verified state, architecture, safety behavior, evidence limits, and next
work. The one authoritative project board is
[`Docs/integration/COMMISSIONING_KANBAN.md`](Docs/integration/COMMISSIONING_KANBAN.md).
Cross-platform, copy-paste setup and Cube connection steps are in
[`Docs/SETUP_ALL_PLATFORMS.md`](Docs/SETUP_ALL_PLATFORMS.md).
For a traceable record of prior failures and recoveries, read
[`Docs/DIFFICULTIES_AND_RECOVERY.md`](Docs/DIFFICULTIES_AND_RECOVERY.md).

## What this snapshot can do

- Run a local TCP/NDJSON simulator and connect the Ground Station to it.
- Run the Ground Station against the Cube's Wi-Fi/TCP TMTC endpoint.
- Display separate target and measured wheel RPM for X, Y, and Z.
- Provide manual signed-RPM controls, with one active wheel at a time, the
  Cube's command lease/watchdog, and the firmware's fault, battery, feedback,
  and output checks.
- Stream sensor, camera, battery, motor-speed, and motor-diagnostic telemetry
  where the active Cube profile and hardware provide it.

The operator reported that all three physical wheels moved in their manual
checks. The third wheel encountered a current-threshold block. This is an
operator observation, not a fully logged pass for every check; the exact
threshold cause remains open. Z motor telemetry has historically had more CAN
gaps/errors than X/Y. See HANDOFF.md before interpreting these as validated
closed-loop attitude control.

## Fast start: simulator and Ground Station

Requirements: Python 3.11 or newer, Git, and a working Tk installation. Use a
project-local virtual environment; do not install packages into OS Python.

```bash
git clone --branch 3-axis-motor-manual-control-2026-12-06 \
  https://github.com/Simons-3/cube-adcs-2026.git
cd cube-adcs-2026
python3 -m venv .venv
```

Activate and install dependencies:

```bash
# Linux, WSL, macOS
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

```powershell
# Windows PowerShell (after cloning the named snapshot with Git)
py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

Check that Tk can open a test window before launching the app:

```bash
python -m tkinter
```

Start the simulator in terminal 1:

```bash
python -m Simulator --profile webcam3d --gui --port 5002 --gui-port 8002
```

Start the Ground Station in terminal 2:

```bash
python -m Ground_Station.ground_station --transport tcp --host 127.0.0.1 --port 5002
```

The simulator is not the physical Cube. A successful simulation does not prove
hardware communication or motor behavior. Close a process before starting
another instance on the same ports; keep only one Ground Station connected to a
given Cube link.

## Connect to the Cube

**Runtime motor control uses Wi-Fi/TCP TMTC.** USB is for firmware programming
and read-only probes. The project Cube endpoint observed in the latest working
sessions is `192.168.4.1:5000`; the Cube access-point name observed in those
sessions is `Cube-ADCS-XCheck`. These are board/profile-specific facts, not
universal defaults. The access-point password is intentionally not stored in
this repository. Obtain it from the project owner using a private channel.

1. Power the Cube normally and connect the computer's Wi-Fi to the Cube's
   configured access point. On Windows, Linux, or macOS, keep the network
   profile/password private. If your computer has Ethernet for internet, keep
   it connected; select the Cube AP for Wi-Fi.
2. Verify that `192.168.4.1` responds on the Cube Wi-Fi network. The project
   Ground Station uses TCP port `5000` and the shared NDJSON TMTC contract.
3. Launch exactly one Ground Station instance:

   ```bash
   python -m Ground_Station.ground_station --transport tcp \
     --host 192.168.4.1 --port 5000 --auto-connect
   ```

4. Confirm the UI says `CONNECTED`, capability discovery completes, and
   measured telemetry is fresh. Target RPM is a command request; the separate
   measured RPM reading is controller feedback.

If the PC needs to keep internet over Wi-Fi while connecting to the Cube,
follow [the Windows PC-hotspot procedure](Docs/integration/PC_HOTSPOT_CUBE_STA.md).
The Cube must be configured to join the PC hotspot; this is not enabled by
simply turning on Mobile Hotspot in Windows.

In WSL, first try the direct route. If Windows can reach the Cube but WSL
cannot, use the included Windows loopback relay. From PowerShell, at the clone
root, run:

```powershell
powershell.exe -ExecutionPolicy Bypass -File .\tools\wsl_cube_wifi_relay.ps1
```

Keep that PowerShell window open. The relay binds only to Windows loopback and
forwards to the Cube's TCP/5000 endpoint. In WSL launch:

```bash
python -m Ground_Station.ground_station --transport tcp \
  --host 127.0.0.1 --port 15000 --auto-connect
```

The relay does not translate or secure credentials; it forwards the TCP stream.
Use only on a trusted host and network. If the script cannot find the Cube,
check that Windows is connected to its AP and pass the currently assigned Cube
address with `-CubeAddress`.

## Manual control summary

Use only after the Cube is connected, the wheel area is clear, and the operator
is supervising. Select a single wheel, enter a signed RPM, and press that
wheel's `APPLY / HOLD`. Positive/negative values select direction; applying a
new target changes the requested speed. Use `STOP MOTOR` on the selected row or
`STOP ALL WHEELS` to request `STOP_WHEELS` for the direct-RPM outputs. Wait for
fresh measured RPM and diagnostics to confirm the stopped state before another
wheel is commanded. A target plot is not a measurement.

The top-bar red `STOP` is the separate emergency/mode-latching command. It
requests zero torque and latches the general control mode as STOPPED; it is not
the same protocol command as `STOP_WHEELS`. The UI's READY/re-arm action checks
fresh stopped feedback before enabling the manual RPM path again. The Cube
enforces a host-command lease, a local moteus watchdog, one-wheel-at-a-time
arbitration, and its own output/fault/battery checks. Do not bypass these
checks.

The protocol advertises an RPM request range of ±3,000 RPM. This is a project
request/firmware ceiling; it is not evidence that a moteus controller's
independent hardware speed clamp is configured to 3,000 RPM. The previously
mentioned 12 V motor-phase limit, 5 A basis, 2.5 A tripwire, and 0.05 N·m
velocity torque cap were guesses and are not verified motor/controller
ratings. Do not describe them as confirmed limits. See HANDOFF.md for battery
behavior, current-threshold issue, recovery steps, and roadmap.

## Build and software checks

Portable host C++ build and tests (CMake 3.22+, C++17 compiler):

```bash
cmake -S . -B .build/host -DCMAKE_BUILD_TYPE=Debug
cmake --build .build/host --parallel
ctest --test-dir .build/host --output-on-failure
```

Python tests:

```bash
python -m unittest discover -s Tests -p 'test_*.py' -v
```

ESP32-S3 firmware requires ESP-IDF **6.1.x**. Install and activate it using
Espressif's platform instructions, then follow
[`Docs/firmware/BUILDING.md`](Docs/firmware/BUILDING.md). The checked-in default
profile is deliberately inert. The Cube's live motor/network hardware profile
contains board-specific settings and Wi-Fi credentials that must not be copied
from this README or committed. A fresh hardware build is not equivalent to the
currently flashed image until the profile is reviewed and supplied locally.

## Platform support status

The current host verification was run in WSL Ubuntu. Windows has existing
setup/build documentation but was not re-tested for this snapshot. Native
Linux and macOS instructions are provided as reproducible starting steps but
were not run on those platforms. See the platform matrix in
[`Docs/SETUP_ALL_PLATFORMS.md`](Docs/SETUP_ALL_PLATFORMS.md); do not infer a
platform's hardware/GUI behavior from WSL tests.
