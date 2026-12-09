# Recovered on-cube Wi-Fi / motor firmware

## Finding

The cube's flash contains an older, valid ESP32-S3 application named `cubo`.
Its image metadata reports ESP-IDF 6.1, build time 2026-11-16 11:15:51, and
version `9a1c297-dirty`. The image is preserved locally at
`chat_outputs/recovered_cube_Cube_Firmware/recovered-wifi-motor-app.bin`; a full
8 MiB flash read is also saved in that directory. These files are owner-only
because the recovered image contains embedded Wi-Fi credentials. Do not copy
those credentials into logs, source control, or this report.

The full flash image SHA-256 is
`269c69135825f34bf1e9bd6a1d67ef1388091b313780980c6f78994eba2abc09`; the
recovered application image SHA-256 is
`afc3a690cc247c11bdccaa1b883cb0c55a56be6da484b6ef9d793c89df163965`.

The recovered image was restored to the blank `ota_0` slot at `0x2a0000` on
2026-11-27. The previous `ota_0` contents and OTA boot metadata were backed up
to `chat_outputs/pre-boot-ota0-wifi-candidate.bin` and
`chat_outputs/pre-wifi-boot-otadata.bin`. The app payload was read back and
matched the recovered image SHA-256 above. OTA metadata now selects slot 0
(`seq=1`), and the USB boot log confirms `cubo` (`9a1c297-dirty`, built
2026-11-16) loaded from `0x2a0000`. The `factory` sensing-recorder image at
`0x20000` was left intact, so returning to it is possible by restoring the
saved OTA metadata. No motor command was sent.

This verifies that the recovered Wi-Fi-capable firmware **boots**; it does not
yet verify association to the access point, phone connectivity, or live
telemetry. Static inspection of that recovered image indicated its runtime
console was routed to UART0 on GPIO44/43, so the 27 November USB probe saw only
ROM/early-boot output. The host's WSL interface was NAT-isolated
(`172.20.0.0/20`) at that check, so it could not directly observe the cube on
the Wi-Fi LAN. The boot log included two camera `FB-SIZE: 30720 != 38400`
warnings; camera streaming must be checked from the phone/app before treating
image telemetry as verified.

### Live USB Ground Station check (2026-12-01)

The Ground Station's receive-only USB diagnostics mode connected to
`/dev/ttyACM0`; its UI counted 78 complete lines and zero images. The active
image reported `cubo`, version `9a1c297-dirty`, ESP-IDF v6.1. The raw console
showed runtime ESP-IDF boot logs (including `efuse_init`, `heap_init`,
`esp_psram`, flash and camera HAL messages), not only ROM output. No repeated
raw IMU/MAG CSV, battery/CAN telemetry or JPEG-frame records followed. The
diagnostics view therefore explains why the Ground Station's IMU and image
panels stay empty: this observed app stream does not publish those records on
USB. The version label matches the recovered image, but this session did not
read back the application partition hash, so binary identity is not proven.
The associated dated UI screenshots were excluded from the new public
snapshot; the observation above is retained as a historical report. No
command was transmitted and no firmware was flashed during that receive-only
check.

## Wi-Fi reachability check (2026-11-27)

The live NVS Wi-Fi settings were read over USB without logging the password.
The cube is in station-only mode (`opmode=1`) with a saved SSID different from
the Windows host's `ua.pt` network at that check. A Windows Wi-Fi scan did not
find the cube's configured SSID, and the cube MAC was absent from the host's
neighbor table. Therefore the app is booted, but network association and
phone/PC reachability are **not verified**; the current network mismatch is the
likely reason the phone and PC cannot see it. The cube is not advertising its
own Wi-Fi access point in this mode.

### Host recheck (2026-11-27)

The Windows host currently joins `Vodafone-54A5E8`. The latest scan saw 17
nearby Wi-Fi networks; `GUEST-EVOLEO` was not among them. The cube's USB
Serial/JTAG endpoint is present as Windows `COM7` (`VID_303A&PID_1001`). A
read-only 115200-baud capture
confirmed the bootloader loaded the `cubo` application from `ota_0` at `0x2a0000`.
This confirms the recovered application is booting, but the short capture did
not include a station association/IP log. No live Wi-Fi connection or motor
bridge traffic is verified. To use its X/Y/Z TCP bridges, the cube and PC must
join the same reachable LAN; this image does not provide a cube-hosted AP.
An ICD `GET_STATUS` line was then sent on COM7 with DTR/RTS low. The cube gave
no TMTC reply within two seconds, confirming the installed image does not
currently accept the Ground Station protocol over USB. The probe was read-only;
no motor command was sent.

### Latest session check

Windows still enumerates COM7 (`VID_303A&PID_1001`), but a two-second passive
read at 115200 baud with DTR/RTS low returned no bytes. A bounded
`GET_CAPABILITIES` write then timed out at the Windows serial layer; delivery
was not confirmed and no reply was received. No motor command was attempted.
The Wi-Fi scan still sees only `Vodafone-54A5E8`; `GUEST-EVOLEO` is absent, so
the recovered app's Wi-Fi bridge remains unreachable from this host.

### Host recheck (2026-11-27, continued)

Windows again enumerates the cube's USB Serial/JTAG device as COM7. A fresh
1.8-second passive read at 115200 baud with DTR/RTS disabled returned no bytes.
The Windows Wi-Fi scan sees only `Vodafone-54A5E8`; the cube's saved
`GUEST-EVOLEO` network is still absent. The old application's startup log is
therefore not reachable over USB or Wi-Fi in this session. Do not treat the
static node-map logger or the orientation mapping defaults as the active
wheel-to-bus/node values. No output command was sent.

## Motor path observed in the recovered application

- The driver path is **MCP2518FD over SPI, carrying CAN-FD to moteus motor
  controllers**. The image contains explicit controller and bus diagnostics,
  including SPI probe/reset, oscillator and CAN loopback/ACK diagnostics, and
  the TCAN3413 transceiver name. It labels three buses CAN0/CAN1/CAN2 and maps
  X/Y/Z wheels to bus numbers and moteus node IDs at runtime.
- This is not a GPIO PWM path. The image exposes no meaningful `power percent`
  contract. A percent value from the new Ground Station must not be converted
  into moteus torque without separately established limits and units.
- The firmware has an onboard control task and logs mode changes, requested
  attitude, wheel mode, saved PID gains, vision target error, and motor faults.
  A missing motor or a wheel timeout triggers stop handling. A manual command
  timeout returns the wheels to IDLE.

## PC communication path observed

- A Wi-Fi station connection is configured. Its runtime log announces three
  TCP ports, one per X/Y/Z wheel, for **`moteus_tool` / `tview` over Wi-Fi**:
  **X = 5560, Y = 5561, Z = 5562**. The three-port setup is visible in the
  IROM loop at `0x420147d0`, which uses base port 5560 plus the axis index. The
  log calls this component `ponte_can` (CAN bridge).
- When a PC client takes a wheel's CAN bus, the firmware logs that the wheels
  stop and the bus is handed to the PC. The bridge reports a two-minute PC
  inactivity timeout and reports PC disconnect; either path stops the wheels
  until IDLE/STOP. This is a direct PC-to-CAN diagnostic/control path distinct
  from the onboard attitude-control path.
- Disassembly of the bridge parser shows a newline-delimited textual receive
  path that accepts hexadecimal CAN frame data, decodes it to bytes, and caps
  decoded CAN-FD payloads at 64 bytes. Error replies include malformed input,
  transmit queue full, and unknown command. The parser starts at IROM address
  `0x420145cc`; it reads into a 256-byte buffer and converts pairs of hex digits
  to at most 64 frame bytes. A nearby dispatcher recognizes the textual
  prefixes `can ` and `conf `. The `can send <id> <hex>` form was subsequently
  exercised live through the three TCP ports for moteus status queries,
  Q-current commands and mode-0 stops; these are validated bridge operations,
  separate from the UDP Ground Station protocol.
- Separately, the firmware listens for Ground Station commands on a UDP port.
  It logs a Ground Station STOP, control-mode changes, target attitude, PID
  gains, camera focus/vision mode, and image-target angle. Binary-looking
  identifiers (`CBA1`, `CBC1`, `CBF1`, `CBJ1`, `CBTM`) are present, but their
  packet layouts and exact mapping to operations have not yet been decoded.
- The same app logs an HTTP server with `/info`, `/log`, `/ota`, and
  `/reiniciar` (restart) endpoints. It also has image processing and camera
  reporting strings.

## What is still unknown

The flash image has no original source tree or ELF debug symbols, so this is
static reverse-engineering evidence rather than recovered C/C++ source. The
MCP2518FD interface in this old image uses **SPI2** with **MOSI GPIO9, MISO
GPIO8, SCLK GPIO7**, and a three-entry chip-select table **GPIO2/3/4**. This is
evidence about that old image's configuration, not the physical board pinout.
The supplied hardware design establishes one MCP2518FD with **CS GPIO3 and INT
GPIO4**; GPIO2 is the buzzer on that design. The difference means the recovered
image is from another hardware revision or a generic three-bus configuration.
Do not use its GPIO2/3/4 table to configure this cube. CAN setup in the old
image uses **1,000,000 bit/s arbitration and 5,000,000 bit/s data phase**. The
wheel/bus/node map was later established for this running firmware by live bridge
tests (see below). MCP oscillator/phase configuration, the motor's safe
continuous-current/torque limit, the UDP port, and UDP packet layouts remain
unknown. The embedded source path points to `C:/evoac_cube/...`; no source,
ELF or map at that path was found in this workspace or mounted Windows downloads.

The currently selected app is the recovered Wi-Fi/motor app, not the factory
sensing recorder. A previous receive-only USB capture identified that factory
image's sensor behavior: its MPU-6500 at 0x69 did not answer, LIS3MDL did answer,
and the camera initialized. Keep the factory image intact as a recovery option.
Do not infer a safe motor percentage from the simulator or treat Wi-Fi
connectivity as proof that motor limits and node mapping are known.

## Additional static configuration findings (2026-11-27)

Disassembly around `0x4201705c` shows packed three-byte defaults `{1,2,3}` in
three config groups. The group at `0x3fcae534`, read by helpers at
`0x42017318` and `0x42017338`, maps axis indices and signs for orientation
reporting (`abs(value)-1` and `+1/-1`). It is **not** evidence of CAN bus
assignment or moteus node IDs. Static inspection alone did not establish those
runtime values; live bridge tests below did.

The captured NVS key listing contains no wheel-map or motor-limit entries, but
that does not rule out another configuration source. The firmware's startup log
is the authoritative runtime source for active CAN/node mapping. No documented,
bounded “motor-check power percent” ceiling or percent-to-output conversion was
found in the recovered image. It gives no evidence for a safe torque/current
limit or controller stop/watchdog bound that could safely back a new percentage
command. The physical output gate stays disabled until the active map and safe
output limit are established.

The mounted Windows drive was also searched for the embedded source path,
original application ELF/map, and saved startup logs. The `Downloads` copy is a
second copy of the current integrated repository; it has no original application
ELF/map or old-firmware startup log. The embedded `C:/evoac_cube/...` source path
therefore identifies the build machine's path, not source files present in this
workspace. This confirms why the runtime map values cannot be recovered from
the source/debug artifacts currently available here. The logger's presence in
the executable only proves that the firmware reports those values when it
runs; it does not encode the active configuration as the three orientation
defaults. The supplied email and diagram are the board-design authority: one
MCP2518FD, CS GPIO3, INT GPIO4, and the listed shared SPI pins. The recovered
image's three-chip-select table conflicts with this design and is not the
supplied design's wiring truth.

## Live bridge and motor-check confirmation (2026-11-27)

The preserved `cubo` image was running at `192.168.137.136` (ESP-IDF 6.1,
version `9a1c297-dirty`). Its live startup/runtime reported X on CAN0, Y on CAN1,
Z on CAN2, with moteus node 1 on each bus. The bridge ports were X=5560,
Y=5561, Z=5562. The operator visually confirmed X→Y→Z motion on earlier
checks. Seven one-second sequences were completed at a 1.2 A Q-current request,
D-current 0, with a 100 ms watchdog refreshed about every 50 ms. All captured
post-stop replies returned mode 0/fault 0; preflight supply was 22.5–23.0 V.
This confirms the map and command transport for the preserved firmware. It does
not resolve the mismatch with the supplied one-MCP board diagram, MCP clock and
timing, or a continuous motor-current limit, and it does not verify the C8 USB
command path. See [MOTOR_CHECK_LOG_2026-11-27.md](MOTOR_CHECK_LOG_2026-11-27.md).

## Live host connectivity recheck (2026-11-28)

From Windows, the Cube is currently reachable at `192.168.137.136` on the
hotspot-side interface (`192.168.137.1`). The Windows neighbor table reports
Cube MAC `1C-DB-D4-5C-4B-A4`; TCP connection-only checks succeeded on the legacy
CAN bridges `5560`, `5561`, and `5562`. Port `5000` is closed. These bridge
ports accept raw CAN bridge traffic; they are not Ground Station telemetry
endpoints and must not be used as an NDJSON sensor stream.

Read-only HTTP GETs from Windows to `/info` and `/log` returned HTTP 200. `/info`
reported firmware `9a1c297-dirty`, ESP-IDF 6.1, IP `192.168.137.136`, RSSI
`-49 dBm`, and uptime about 5,614 seconds at query time. The recent `/log`
tail showed camera capture progressing (about 56,000 frames) with zero camera
failures, but `0 enviados` (zero images sent). The log tail did not expose raw
IMU/magnetometer samples or identify the legacy UDP telemetry port/layout.
Thus Windows-to-Cube reachability is verified, but live sensor/image delivery
to the Ground Station is not.

Direct connection-only probes from this WSL process to the same IP timed out
on ports `80`, `5000`, and `5560`–`5562`; Linux socket access required an
escalated probe. The Windows host has no present USB serial device enumerated
in this check, and its Windows session is not an administrator. A WSL-to-host
forwarder has not been installed. Do not infer the Cube is offline from WSL's
route failure, and do not infer telemetry availability from the Windows bridge
port checks.

Static analysis of the recovered IROM gives a likely legacy UDP command port:
`5556`. At IROM `0x420192cc`, the firmware creates an IPv4 datagram socket and
binds the sockaddr whose port bytes are `15 b4` (network order, decimal 5556);
the associated log format says it is listening for UDP commands. This is
strong static evidence for the command listener port, not proof of a live
telemetry stream or of the packet layouts. Identifiers `CBJ1`, `CBF1`, `CBC1`,
`CBA1`, and `CBTM` appear in binary checks, but field layouts and exact command
semantics remain unverified. No datagram was sent. A packet capture of the
normal phone-app session or further static analysis is needed before writing a
decoder or sending commands.

## WSL refresh recheck (2026-11-28)

The user refreshed WSL with mirrored networking and reattached USB through
`usbipd`; the WSL report confirms mode `mirrored`, user `nunot` is in
`dialout`, and the Espressif device is present as `/dev/ttyACM0`. WSL's mirrored
interfaces currently include the Windows Wi-Fi address `192.168.1.201`, but
not the Windows hotspot/ICS subnet `192.168.137.0/24`. Consequently, WSL still
times out to the Cube at `192.168.137.136` on HTTP/TMTC/UDP/TCP ports while
Windows can reach its HTTP and three motor-bridge services. No WSL-to-Windows
relay is running. Do not treat this route mismatch as Cube disconnection.

## Integrated colleague demo 65b2a8f: live control and output test (2026-12-04)

This later installed application is a different colleague build from the older
`9a1c297-dirty` image described above. The running image identifies as app
`65b2a8f`, ESP-IDF v6.1, built 2026-11-23 12:10:34, with its Cube AP at
`192.168.4.1`. Its binary package is preserved under
`chat_outputs/reference-firmware-65b2a8f/`; its original C/C++ source is not
available. The live web page JavaScript was inspected read-only to recover the
host-side command contract and semantics.

### Observed pins and live setup

- UART boot log: console TX/RX uses GPIO44/GPIO43. This is separate from the
  reported buzzer GPIO44; do not infer pin-mux coexistence or board traces from
  the log alone.
- UART boot log: three CAN interfaces report `CAN0 (CS GPIO2)`, `CAN1 (CS
  GPIO3)`, `CAN2 (CS GPIO4)`, and runtime maps X/Y/Z to CAN0/CAN1/CAN2 with
  moteus node ID 1 on each, arbitration/data rates 1,000,000/5,000,000 bit/s.
  The boot log says default velocity mode. These values describe this active
  binary's runtime setup; they conflict with the supplied drawing's single
  MCP2518FD CS GPIO3 / INT GPIO4 and GPIO2 buzzer assignment.
- Earlier disassembly of the recovered three-CAN binary identifies shared SPI
  pins MOSI GPIO9, MISO GPIO8, SCLK GPIO7 and SPI2. This was not re-probed as
  part of the 4 December pulse test. The user reports three Click modules and
  clock jumpers set Right=40 MHz and Left=20 MHz; the live UART did not print
  per-module oscillator values.
- UART reports the buzzer on GPIO44. The user heard the three pulses sent via
  the demo command below. This confirms an audible buzzer command/output path on
  this assembled Cube. The supplied drawing still marks GPIO44 unassigned, so
  its pin label or board-revision documentation is inconsistent with this
  tested unit. The test used the firmware API and did not directly drive a GPIO.

### Wi-Fi WebSocket command and telemetry contract recovered from the page

- Connection is `ws://192.168.4.1/ws`. The page first sends `PING` (1), then
  camera streaming with `SET_STREAM` (6) `[1,1,1,60]`; wheel control needs no
  camera stream command. The page also polls `/info` over HTTP.
- Commands are 32-byte `CBC1` frames: bytes 0–3 ASCII `CBC1`; uint16 command
  ID at byte 4; uint16 sequence at byte 6; six little-endian float32 arguments
  from byte 8. `CBA1` is the 12-byte ACK; the page reads sequence at offset 6
  and status at offset 8, where status 0 means “ok”.
- Wheel command IDs: `SET_MODE=2`, `SET_PWM=5`, `STOP=8`,
  `SET_WHEEL_MODES=17`. Each wheel mode is 0=Velocity or 1=Torque. Manual link
  mode is 2. UI maxima are 6000 rpm and 0.5 Nm. `SET_PWM` arguments are
  normalized setpoints (`requested/max`): 0.05 Nm becomes `0.1`; 6000 rpm
  becomes `1.0`. While nonzero, the browser resends the three-wheel setpoint
  every 200 ms. STOP sends command 8 and then `SET_MODE [0]`; the Cube has a
  1.5 s deadman. The deadman is a lost-link fallback, not the normal one-second
  pulse duration.
- Buzzer UI uses `SET_BUZZER=11`; ON/OFF/Auto sends `[1]`, `[0]`, or `[-1]`.
  Pulse sends `[1, seconds]`, clamped to 0.05–60 s. Three separate `[1,0.5]`
  commands were ACKed status 0, and the user confirmed hearing three half-
  second beeps.
- `CBTM` is 420 bytes at about 25 Hz. The page decodes pack voltage at offset
  132; control/link/wheel mode at 152/154/156; per-wheel records at
  `172 + 32*i` (position, velocity in rev/s, torque Nm, bus V, q-current A,
  temperature C, fault, controller mode); CAN TX/RX/drop counters at
  268/272/276. It converts reported velocity to RPM by multiplying by 60.
  The packet has no per-slot sample-valid bit.

### Supervised physical test result

- The user confirmed the charged 6S pack was connected/on and was beside the
  Cube. UART reported 24.77 V pack, three CAN interfaces initialized, and an
  earlier CAN0 transmit-queue/no-ack warning. Pre-pulse WebSocket telemetry
  then showed 24.74 V, near-zero idle RPM, fault 0, CAN TX/RX advancing and zero
  drops.
- At the user's explicit request, logical Wheel X / slot 0 was commanded by
  `SET_WHEEL_MODES [1,0,0]`, `SET_MODE [2]`, then
  `SET_PWM [0.1,0,0]` refreshed at 200 ms intervals for 0.980 s. The sequence
  ended with `STOP` and `SET_MODE [0]`. All command ACKs returned status 0.
  Other wheel setpoints were zero. The user identified the moving physical
  motor as X, matching logical Wheel X / slot 0. The user considers the Y/Z
  logical labels correct, but those motors were not individually spun in this
  session.
- Wheel X telemetry rose to 5,570 rpm and q-current peaked at 2.46 A; faults
  remained 0. For the first 0.79 s after STOP, telemetry still ranged
  3,374–5,570 rpm despite mode 0, while the user reported the wheel visibly
  stopped. A later read-only 48-sample window showed -1.12 to +0.82 rpm, mode
  0, fault 0, battery 24.73 V and CAN drops 0. Immediate coast-down timing and
  the telemetry/visual discrepancy remain unresolved.
- This test used the colleague Wi-Fi image. No motor command was sent over USB,
  and no local USB firmware was flashed or physically tested.
