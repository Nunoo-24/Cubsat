# New-computer setup and Cube connection

This guide covers WSL Ubuntu on Windows, native Windows, native Linux, and
macOS. Commands below set up the software and connect to an existing Cube; they
do not flash firmware or move a motor. The project was exercised in WSL during
this snapshot. Platform status is listed honestly at the end.

## 1. Common requirements

- Git.
- Python 3.11 or newer (3.12 is a sensible shared team baseline).
- Tkinter for the Ground Station desktop UI.
- A graphical desktop session for viewing the Ground Station. WSL requires
  WSLg or a separately configured X server.
- Internet access for the initial clone and `pip install`.

Clone and create an isolated environment:

```bash
git clone --branch 3-axis-motor-manual-control-2026-12-06 \
  https://github.com/Simons-3/cube-adcs-2026.git
cd cube-adcs-2026
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python -m tkinter
```

On Windows, use `py -3` instead of `python3`, then activate with
`.\.venv\Scripts\Activate.ps1`. The last command opens a Tk test window; close
it after confirming the display works. Pillow is in the requirements for JPEG
camera decoding. The simulator and Ground Station can then be run as follows:

```bash
python -m Simulator --profile webcam3d --gui --port 5002 --gui-port 8002
```

In a second terminal from the same clone/environment:

```bash
python -m Ground_Station.ground_station --transport tcp --host 127.0.0.1 --port 5002
```

For GUI use, do not start a second Ground Station or simulator when one is
already using the same Cube or ports. Confirm the previous process has closed.

## 2. Connect to the physical Cube (all desktop platforms)

The current project's observed Cube network is its Wi-Fi access point
`Cube-ADCS-XCheck`, with TMTC TCP server `192.168.4.1:5000`. These values came
from the current project profile and working sessions. They may change with a
firmware/profile update. The AP password is a private device credential and is
not published in this repository; get it from the project owner through a
private channel.

1. Power the Cube and connect the computer's Wi-Fi to `Cube-ADCS-XCheck`.
   Keep Ethernet connected for internet if desired; select the Cube AP as the
   Wi-Fi network.
2. Verify reachability from the computer. For example, on Linux/macOS/WSL:
   `ping -c 1 192.168.4.1`; in PowerShell:
   `Test-NetConnection 192.168.4.1 -Port 5000`.
3. From the repository root with its Python environment active, launch one GS:

   ```bash
   python -m Ground_Station.ground_station --transport tcp \
     --host 192.168.4.1 --port 5000 --auto-connect
   ```

4. Confirm `CONNECTED`, capability discovery, battery state, and fresh measured
   RPM. This is the runtime path. USB does not carry the runtime motor-control
   commands in this project workflow.

If the PC must keep upstream Wi-Fi internet while connecting to the Cube, use
the [Windows PC-hotspot procedure](integration/PC_HOTSPOT_CUBE_STA.md). In that
topology the Cube joins the PC hotspot in station mode and receives a DHCP IP;
the Ground Station connects to that IP on TCP/5000. This needs a
station-configured Cube image/profile and matching private credentials; the
inert example profile is not deployable to the physical Cube. Do not assume
that `192.168.4.1` remains the Cube address or that the old colleague demo
page at `http://192.168.4.1/` is the project TMTC interface.

## 3. WSL Ubuntu on Windows

### Install software and display support

In PowerShell, update WSL if needed:

```powershell
wsl --update
wsl --version
```

In Ubuntu:

```bash
sudo apt update
sudo apt install -y git python3 python3-venv python3-tk python3-pip cmake g++ pkg-config
```

WSLg provides the GUI on current Windows 11 installations. Check with:

```bash
echo "$DISPLAY"
python3 -m tkinter
```

If `$DISPLAY` is empty or the test window cannot open, update WSL/Windows and
restart the WSL distribution. Do not start a second GS from a different display
environment; it can fail to show even though the Python command runs.

Follow the common clone/environment steps. The first run of the GS may require
Pillow; it is installed from `requirements.txt` inside `.venv`, avoiding the
externally-managed system-Python error.

### WSL runtime connection

First try the common Cube Wi-Fi command. Mirrored WSL networking sometimes
cannot route to the Wi-Fi AP even while Windows can. If direct routing fails,
run this in PowerShell from the repository root and leave it open:

```powershell
powershell.exe -ExecutionPolicy Bypass -File .\tools\wsl_cube_wifi_relay.ps1
```

Then in Ubuntu connect to the Windows loopback relay:

```bash
python -m Ground_Station.ground_station --transport tcp \
  --host 127.0.0.1 --port 15000 --auto-connect
```

If the automatic MAC lookup does not find the Cube, pass its current Windows
Wi-Fi IP to the script with `-CubeAddress <address>`. The relay listens only on
Windows loopback and forwards to TCP port 5000.

### USB programming/probes in WSL

USB is for programming and read-only probes. Run the following in **Windows
PowerShell**, not inside Ubuntu. Use an Administrator PowerShell only for the
one-time `bind` step; routine attach may work in a normal PowerShell.

```powershell
usbipd list
```

Find the connected Espressif row with VID:PID `303a:1001`; do not assume its
BUSID is always `1-1`. If its STATE is not `Shared`, bind the current BUSID once
from Administrator PowerShell:

```powershell
usbipd bind --busid <BUSID>
```

Then attach that same current BUSID:

```powershell
usbipd attach --wsl --busid <BUSID>
wsl -d Ubuntu
```

In Ubuntu, verify the VID/PID and serial node before any probe or flash:

```bash
lsusb -d 303a:1001
ls -l /dev/ttyACM*
id
```

If permission is denied and the user's account is not in `dialout`, add it and
restart the Ubuntu session:

```bash
sudo usermod -aG dialout "$USER"
```

The current device was seen as `/dev/ttyACM0`, but Linux may number it
differently. Use the actual node shown. A serial port can be owned by only one
process. Close the GS/monitor before flashing or probing. To return the device
to Windows, use `usbipd detach --busid <BUSID>` in PowerShell. If USB reports an
unknown device or descriptor failure, unplug/replug the data cable, rerun
`usbipd list`, verify VID:PID, and only then attach; do not attach an unknown
`0000:0002` row.

## 4. Native Windows

Install Git for Windows and Python 3.11+ with Tcl/Tk selected. ESP-IDF 6.1.x is
required only to build firmware. Clone in a short path such as
`C:\Dev\cube-adcs-2026` (do not place the build under OneDrive). In PowerShell:

```powershell
git clone --branch 3-axis-motor-manual-control-2026-12-06 `
  https://github.com/Simons-3/cube-adcs-2026.git C:\Dev\cube-adcs-2026
Set-Location C:\Dev\cube-adcs-2026
py -3 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python -m tkinter
```

Run the simulator/GS commands from the common section. The Windows
`Interfaces\Simulator.cmd` and `Interfaces\Ground Station.cmd` launchers are
also available; they default to simulator port 5002 and do not auto-connect to
the physical Cube. To connect to the Cube, select its AP in Windows Wi-Fi and
use the explicit `--host 192.168.4.1 --port 5000` command above. Allow Python on
the private network if Windows Firewall prompts; do not create a public-network
firewall exception.

For USB probes/flashing, find the current `303a:1001` COM port in Device Manager
or PowerShell:

```powershell
Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match 'VID_303A&PID_1001' }
```

Do not guess COM7/COM8 from a previous session. Close any serial monitor and
the GS before using that COM port. Native Windows firmware build steps are in
[`Docs/firmware/BUILDING.md`](firmware/BUILDING.md); use an activated Espressif
ESP-IDF 6.1 PowerShell environment. The project's firmware CMake rejects
versions other than 6.1.x.

## 5. Native Linux

On Ubuntu/Debian, install the common desktop/build tools:

```bash
sudo apt update
sudo apt install -y git python3 python3-venv python3-tk python3-pip cmake g++ pkg-config
```

Clone and install with the common commands. Connect to the Cube AP using the
desktop network manager, then run the common TCP launch. To find the Cube USB
serial device for flashing/probes:

```bash
lsusb -d 303a:1001
ls -l /dev/serial/by-id/ /dev/ttyACM* 2>/dev/null
```

If access is denied, check `id`; add the user to the distribution's serial
group (commonly `dialout`) and log out/in. Use the stable `/dev/serial/by-id/`
path when available. Install ESP-IDF 6.1.x using Espressif's Linux setup guide
if building firmware. This setup is documented but was not run on a native
Linux host in this snapshot.

## 6. macOS

Install Git and Python 3.11+ from python.org or Homebrew. Confirm that the
chosen Python includes Tk:

```bash
python3 --version
python3 -m tkinter
```

If Tk is missing, install a Python distribution with Tcl/Tk support and repeat
the check. Then clone and install using the common commands. Join the Cube AP
through macOS Wi-Fi settings and launch the same TCP Ground Station command.

Find the Cube USB serial interface for programming/probes with:

```bash
system_profiler SPUSBDataType
ls /dev/cu.*
```

Choose the device corresponding to the Espressif USB JTAG/serial interface;
do not rely on a fixed `/dev/cu.*` name. Close the GS/serial monitor before
using the port. Install ESP-IDF 6.1.x using Espressif's macOS instructions if
building firmware. This setup is documented but was not run on macOS in this
snapshot.

## 7. Firmware building, flashing, and NVS preservation

The firmware project requires ESP-IDF 6.1.x and targets ESP32-S3. Follow
[`Docs/firmware/BUILDING.md`](firmware/BUILDING.md) for the checked build flow.
Host CMake tests do not require ESP-IDF.

The default tracked board profile initializes no physical peripherals. The
working Cube image was built with a local board profile under ignored
`chat_outputs/`; it contains board parameters and the Wi-Fi AP password. It was
intentionally excluded from the public snapshot. The profile needs to be
recreated/reviewed locally before a hardware runtime image can be reproduced.
The delivered app image is also omitted because it can contain those
credentials. Do not copy build folders, profile headers, `sdkconfig`, NVS, or
flash dumps into a public commit.

Before any firmware write, identify the exact Cube and port, close all serial
owners, make and verify a full-flash backup in a private location, inspect the
partition map and the exact binary hash/offset, and have a rollback plan. Do
not use `erase_flash`, a blanket erase, or an unreviewed generic
`idf.py flash` command. Preserve NVS, which stores network/controller
configuration. Hardware flashing is not needed to run the simulator or connect
the Ground Station to the currently running Cube.

## 8. Troubleshooting, in order

### Ground Station does not connect over Wi-Fi

1. Check that the computer is joined to the current Cube network (not just the
   internet hotspot or the old colleague-demo AP).
2. Check the Cube IP and TCP port from the current firmware/profile; this
   snapshot's observed endpoint is `192.168.4.1:5000`.
3. Run `ping -c 1 192.168.4.1` or PowerShell `Test-NetConnection`.
4. If Windows works and WSL fails, start the loopback relay and connect WSL to
   `127.0.0.1:15000`.
5. Check that only one GS is connected, then inspect the GS event log for
   timeout, capability, or rejected-command details.

### Camera says “waiting for frames”

1. Confirm the GS is connected to the integrated TMTC endpoint and that its
   capabilities/telemetry show camera frames.
2. Install project requirements inside `.venv` and verify `python -c "from PIL
   import Image"`.
3. Check that the camera was initialized by the firmware profile and that the
   lens is uncovered. Network connection alone does not prove camera frames
   are enabled.

### Motor values become stale or Z has gaps

1. Do not read a stale value as zero and do not use target RPM as measured RPM.
2. Check sample ages, controller mode/fault, and per-axis CAN counters in Cube
   Diagnostics.
3. Z has historically shown more CAN gaps/errors than X/Y. Record timestamps
   and counters; do not hide missing samples by connecting plot lines.
4. Keep output stopped if telemetry becomes stale or contradictory. The
   current snapshot preserves firmware-side watchdog/interlock behavior.

### STOP is rejected or reports `CAN_TX_FIFO_FULL`

1. Do not issue another movement target. Record the event-log rejection and
   diagnostics.
2. Use the normal Ground Station `STOP ALL WHEELS`/`STOP_WHEELS` recovery path
   only if the UI remains connected; wait for fresh measured near-zero RPM and
   stopped mode before re-arming.
3. If stop cannot be confirmed, keep the wheel clear and power stable; do not
   claim the wheel is stopped from the ACK alone.

### Battery warning

The project warning is at 3.8 V/cell-equivalent average (22.8 V for a 6S pack).
Critical inhibit is at 3.5 V/cell-equivalent average (21.0 V pack). The pack
ADC cannot measure individual cells; these are pack averages. Critical status
inhibits configured motor outputs and keeps the ESP awake and recoverable. It
does not deep-sleep or intentionally reboot.

### USB not visible in WSL

1. In PowerShell run `usbipd list`, locate VID:PID `303a:1001`, and note the
   current BUSID.
2. Attach that ID with `usbipd attach --wsl --busid <BUSID>`.
3. In Ubuntu run `lsusb -d 303a:1001` and `ls -l /dev/ttyACM*`.
4. If Windows shows an unknown `0000:0002` device, unplug/replug the data cable
   and inspect `usbipd list` again. Do not attach the unknown row.
5. Check for an existing serial owner and `dialout` permissions.

## 9. Platform verification record

| Platform | Setup/GUI/software status | Cube USB/runtime status |
|---|---|---|
| WSL Ubuntu | Project tests/builds and Ground Station were exercised here; WSLg and relay instructions reflect this environment. | USB `303a:1001`/`/dev/ttyACM0` and Cube Wi-Fi/TCP were observed. USB programming steps are documented; no flash in this snapshot goal. |
| Native Windows | Existing Windows setup/build documents exist; not re-run for this snapshot. | COM-port and network steps documented, not re-verified in this snapshot. |
| Native Linux | Documented from standard Ubuntu tools and project commands; not run on native Linux. | Documented, not verified here. |
| macOS | Documented from standard Python/Tk and project commands; not run on macOS. | Documented, not verified here. |

Official references: [ESP-IDF 6.1 Windows setup](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32/get-started/windows-setup.html), [ESP-IDF 6.1 Linux setup](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s3/get-started/linux-setup.html), [ESP-IDF 6.1 macOS setup](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s3/get-started/macos-setup.html), [ESP-IDF 6.1 serial connection](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s3/get-started/establish-serial-connection.html), [usbipd WSL support](https://github.com/dorssel/usbipd-win/wiki/WSL-support), [Microsoft USB devices in WSL](https://learn.microsoft.com/windows/wsl/connect-usb), [Python Tkinter](https://docs.python.org/3/library/tkinter.html).
