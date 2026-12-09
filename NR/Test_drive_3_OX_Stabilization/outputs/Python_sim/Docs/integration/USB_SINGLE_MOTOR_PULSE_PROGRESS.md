# USB one-shot motor pulse progress

> Historical record from the earlier USB-focused investigation. The current
> runtime manual-control path is Wi-Fi/TCP TMTC, described in
> [`../../HANDOFF.md`](../../HANDOFF.md). This record contains superseded
> USB-only plans and early gate hypotheses; in particular, its 12 V statement
> is not a verified requirement and must not be used as a motor limit. Local
> flash dumps, raw logs, and screenshots named below are not included in the
> public snapshot.

## Board-selector label correction — 2026-12-07

Earlier passages in this historical log called JP4 the 20/40-MHz clock
selector. The manufacturer identifies **JP1-JP2** as the crystal selector
(Right=40 MHz, Left=20 MHz; factory Right) and **JP4** as the transceiver
standby selector (Right=ON, Left=STBY). This correction supersedes all earlier
JP4 clock labels in this log. See the [manufacturer's settings table](https://www.mikroe.com/mcp2518fd-click).

## Objective and safety contract

Add a separate Cube firmware module that accepts one empty USB TMTC start
request, runs exactly one reviewed controller slot for 1000 ms, stops it, and
waits for new idle feedback. The host cannot select the slot, current, or
duration. Slot numbers are internal configuration identifiers; they do not
mean X/Y/Z until the operator visually identifies the physical motor.

The three-axis check remains a separate feature and is off unless its own
`enable_three_axis_motor_check` profile switch is set. Both actuator features
share the existing CAN lock, common motor state lock, stabilization lock, and
sole MotorPoller receive/snapshot path. No Wi-Fi TCP or legacy diagnostic path
advertises this pulse command; USB TMTC does.

The one-shot default profile is empty and disabled. A source build or test pass
does not authorize physical output. The 12 V continuous phase-output constraint
must have an independently validated enforcement method before any pulse is
enabled.

## Current implementation

- `Cube_Firmware/components/adcs_runtime/include/adcs_runtime/features/motor_pulse/single_motor_pulse.hpp`
  and matching `.cpp` contain the isolated state machine. It uses a profile
  fixed slot/current, owns the 1000 ms timer and 50 ms refresh schedule, limits
  each moteus watchdog to 100 ms, rejects a second start, and distinguishes
  completion/abort/fault from confirmed or unconfirmed stop.
- `.../single_motor_pulse_runtime.hpp/.cpp` bind the state machine to the
  existing Moteus output adapter and one CAN snapshot callback. Preflight
  requires all controllers idle and a recent valid hardware battery record
  within the configured range. The motor feedback callback remains the
  `MotorPoller` snapshot; no independent CAN reader is present.
- `BoardProfile::single_motor_pulse` supplies fixed values and four profile
  verification flags plus battery freshness/range. They default invalid.
  `enable_three_axis_motor_check` defaults false, so enabling the single pulse
  does not implicitly expose the three-axis sequencer.
- USB TMTC IDs are `MOTOR_PULSE_START`, `MOTOR_PULSE_ABORT`, and
  `MOTOR_PULSE_STATUS`. Start/abort payloads must be empty. Status reports only
  the internal slot while running, zero power percent, and device detail.
- Ground Station Cube Diagnostics contains a capability/read-only-gated
  one-shot panel. It uses the shared measured RPM/current model. Command ACK
  is not treated as movement; unavailable telemetry stays unavailable.
- The friend's `65b2a8f` binary package remains preserved and hash-checked at
  `chat_outputs/reference-firmware-65b2a8f/`. It contains no source. It was
  flashed to the Cube on 2026-12-03 at the package's documented offsets after
  a fresh full-flash backup; the current app readback matches the package
  byte-for-byte. Runtime logs now confirm the configuration that this image
  initializes on this Cube, but do not independently verify each physical
  module's wiring or oscillator.

## Hardware facts still unresolved

There is important positive evidence from the older Cube firmware. The
recovered Wi-Fi/CAN application was physically exercised on the Cube: its
runtime reported X/Y/Z on CAN0/CAN1/CAN2 and node 1 on each bus; static
inspection found 1 Mbit/s arbitration and 5 Mbit/s data configuration. The
operator saw the wheels move during seven recorded
one-second current-mode runs at Q current 1.2 A, D current 0 A, 100 ms
watchdogs refreshed about every 50 ms; every post-stop readback was mode 0,
fault 0. See `Docs/integration/MOTOR_CHECK_LOG_2026-11-27.md` and
`Docs/integration/RECOVERED_WIFI_MOTOR_FIRMWARE.md`. This explains how that
firmware could run without separately supplied settings: its implementation
and/or controller configuration already contained the values, and its startup
log exposed them at runtime.

That is strong evidence for the old Wi-Fi-to-CAN path and a useful exact
command precedent. It does not verify the new USB TMTC path. The recovered
image's three-CS GPIO2/3/4 table conflicts with the supplied C8 design's single
MCP2518FD at CS3/INT4 (with GPIO2 assigned to the buzzer); its MCP oscillator
setting and continuous motor phase voltage were not established. Treat the
old bus mapping, bitrates and pulse as historical facts for that firmware, not
as an automatic C8 profile or proof of the required 12 V phase-output limit.

Before the colleague reference flash, the 2026-12-03 sensor/probe image returned
valid IMU/MAG/camera telemetry, MCP RAM pattern write/read/restore passed, and
all three motor-speed samples were explicitly invalid because motor polling
was off. No motor command or CAN controller query was sent with that image.

## Current Cube state after colleague reference flash (2026-12-03)

The Cube currently runs the colleague app `cubo` version `65b2a8f` at factory
partition `0x20000`. The package app and a fresh flash readback match exactly
(SHA-256 `61eddbbbcb751899e5f3d31f82fc6a4bcee8f7da91522062b38c24404db8307d`).
Its boot log reports all three CAN interfaces initialized, node IDs 1/1/1,
1/5 Mbit/s timing, and velocity mode. This proves app startup/configuration,
not replies from the moteus controllers. The app announces AP address
`192.168.4.1` and raw-CAN TCP bridge ports 5560–5562. Windows remains on
`Vodafone-54A5E8`; it has not yet joined the Cube AP, and no TCP/CAN query or
motor command has been sent with this image. The saved station SSID is not
available, so the firmware reports repeated station-connection failures.

Before flashing, a fresh full backup is preserved at
`chat_outputs/usb-single-pulse-evidence/cube-before-colleague-flash-2026-12-03.bin`
(SHA-256 `cab1c77ef23fb9a64460f8d405a77b343f080f913fe008110496fe9b9a81fafc`).
The post-flash full backup is
`chat_outputs/usb-single-pulse-evidence/cube-after-colleague-flash-2026-12-03.bin`
(SHA-256 `2cf6248929342975c4f400aa1c852bbcf80a1cdcfad0fd6861df2475ea7f8cd2`).
NVS was not part of the esptool write ranges, but its values changed during
firmware runtime; both pre- and post-flash NVS copies are preserved. Do not
restore or alter NVS until the changed settings are understood.

Before enabling/flash/actuation, establish all of these from board evidence,
read-only controller information, or the user's verified setup:

1. MCP2518FD fitted clock source/frequency and accepted CAN arbitration/data
   timing, wiring/topology, transceiver and termination.
2. Read-only response from each fitted moteus controller; actual node IDs,
   firmware/configuration, current/power/velocity/thermal limits, and stable
   idle/fault/current/speed feedback.
3. One controller slot mapped to a motor only by the operator's physical
   observation. Do not pre-label it X/Y/Z.
4. A validated controller/output envelope that enforces the user-provided 12 V
   continuous motor-output limit. The current-mode command, 22.2/25.2 V battery
   input, `servo.max_voltage`, and sampled speed tripwire do not prove this.
5. A fresh battery ADC measurement and an acceptable current state at test
   time. The profile also requires a fresh battery record at pulse preflight.
6. Measured/accepted stop-confirmation and coast-down timeout, operator beside
   the Cube, and a clear spinning wheel.

For the confirmed three MikroElektronika MCP2518FD Click modules, record the
physical setup one module at a time before enabling a CAN profile. This table is
intentionally blank: the module count and JP4 selector meanings are known, but
the installed per-module settings and actual wiring have not been established.

| Runtime slot | Physical module location/label | CS GPIO and evidence | INT GPIO and evidence | JP4 position | Clock selected | Evidence source |
|---|---|---|---|---|---|---|
| 0 | Unknown | Unknown | Unknown | Unknown | Unknown | Needed |
| 1 | Unknown | Unknown | Unknown | Unknown | Unknown | Needed |
| 2 | Unknown | Unknown | Unknown | Unknown | Unknown | Needed |

The operator reported that JP4 Right selects 40 MHz and Left selects 20 MHz;
this does not say which position is installed on each module. Do not copy the
older firmware's CS GPIO2/3/4 list into this table. For each row, use a clear
photo of the installed module and jumpers plus a current schematic or
continuity-checked CS/INT route. A module's physical position must then be tied
to the runtime slot by the reviewed board wiring, not by guessing from a
successful response.

The user has supplied 5 A continuous current as a planning basis. A proposed
0.5 A is 10% of that basis, not 10% mechanical power, and is not presumed safe
while the independent 12 V limit remains unresolved.

Reference-controller documentation review: the official moteus configuration
reference defines `servo.max_voltage` as an input-bus overvoltage fault limit,
and `servo.max_current_A` as phase-current limiting. It describes
`servo.max_power_W` as an output-power cap, but that is not itself a verified
phase-output voltage cap. Fixed-voltage mode applies a configured phase
voltage but the documentation says the current limit and several torque
derates are inoperative in that mode, so it is not an acceptable shortcut.
Therefore none of the settings currently identified proves the required 12 V
continuous phase-output ceiling. See the [moteus configuration
reference](https://github.com/mjbots/moteus/blob/main/docs/reference/configuration.md)
and [CAN register reference](https://github.com/mjbots/moteus/blob/main/docs/protocol/registers.md).
The register reference distinguishes current mode from direct phase-voltage
modes; those voltage command registers are not a validated safety clamp and
are not used by this one-shot current-mode feature.

## Test and image plan

1. Finish host tests for one-shot start/abort, duplicate start, fixed profile
   limits, stopped-all preflight, battery stale/low/rejected preflight,
   watchdog refresh/cutoff, output fault, disconnect, stop confirmation timeout,
   exclusive ownership with the three-axis check and stabilization, strict
   command parsing and read-only Ground Station blocking.
2. Build the full ESP32-S3 runtime using the project's ESP-IDF 6.1.1 toolchain.
   Produce two separate, hashed images: normal output-disabled; and one
   profile-specific image only after gates 1–6 above are documented. Do not
   flash the friend's binary as a shortcut.
3. Before any flash, confirm the verified 8 MB readback still exists and hashes
   to `c54bfed2bdb2cd139e76eb5682dc0e1de7230001417b04f9564521c5a9e3aae8`.
   Current known partitions are factory `0x20000`, OTA0 `0x2a0000`, OTA1
   `0x520000`; re-read flash/partition table and prepare exact write/verify and
   rollback commands rather than relying on these historical offsets blindly.
4. Confirm Windows `usbipd` attachment, `/dev/ttyACM0`, permissions and exactly
   one serial owner. Close the Ground Station before esptool and close esptool
   before launching GS.
5. Run exactly one physical one-second pulse at the reviewed fixed current.
   Capture the USB TMTC status, measured speed/current rise and return, and
   stop confirmation. Ask the operator which physical motor/axis moved, then
   record that mapping as operator-confirmed. Any missing/faulted feedback or
   unexpected movement means stop and leave the run unaccepted.

Current build/rollback command preparation (not executed): the generated
output-disabled image's partition table independently verifies `factory` at
`0x20000` (2560 KiB), `ota_0` at `0x2a0000`, and `ota_1` at `0x520000`. Its
`flash_args` lists bootloader `0x0`, partition table `0x8000`, OTA data `0xf000`
and app `0x20000`. These describe this local build, not the Cube's live flash;
before any future flash, compare the Cube's readback/partition table against
these exact values and ensure only one process owns `/dev/ttyACM0`. The
verified full-flash rollback file is exactly 8,388,608 bytes and hashes to the
value above. With the Cube attached and the image/offset checks passed, the
prepared rollback command is:

```bash
python -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 460800 \
  --before default-reset --after hard-reset write-flash \
  --flash-mode dio --flash-size 8MB \
  0x0 chat_outputs/usb-motor-backup/cube-flash-2026-12-03.bin
```

The local application image command is the build-generated command in
`chat_outputs/usb-single-pulse-idf/flash_args`; it is output-disabled and is
not the requested physical-pulse image. Do not execute either command until
the physical gates are satisfied and the active serial owner is closed.
For reference, the exact command to write that *disabled* local build is:

```bash
cd chat_outputs/usb-single-pulse-idf
python -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 460800 \
  --before default-reset --after hard-reset write-flash @flash_args
```

It is recorded for reproducibility only; it is not authorization or a
recommendation to flash the disabled image as the physical motor test.

## Progress record

2026-12-03: Read the full prior three-axis handoff, its progress, physical
baseline, recovered Wi-Fi firmware analysis, historical motor log, TMTC ICD,
the project maps and the active goal objective. Inspected the dirty branch and
preserved all existing worktree changes. Started the independent feature in
new `motor_pulse/` modules; no existing data or environment was cleaned.

2026-12-03 implementation update: USB-only command routing, strict empty start
and abort requests, status reporting, Cube Diagnostics one-shot control, shared
measured motor RPM/current display, runtime interlocks, and a distinct
three-axis-check enable gate are integrated. The pulse uses the existing
MotorPoller receive/snapshot path. Python reports 43 command tests passed (2
skipped); CTest reports 82/82 passed; Python compilation for the changed GS and
TMTC modules succeeded; `git diff --check` succeeded. The report ICD annex was
regenerated from the shared protocol ICD.

ESP-IDF 6.1.1 ESP32-S3 build succeeded with the existing sensor/motor SDK
configuration and the default invalid/disabled motor profile. Preserved image:
`chat_outputs/usb-single-pulse-idf/cube_adcs.bin` (SHA-256
`421073be482e55c45b42deb3ab6714632fd7c7f46ae257c80d957470f42cc285`). This is
an output-disabled software artifact; it has not been flashed. No pulse image
has been configured or built, no Cube command was sent, and no physical motor
movement has been verified.

2026-12-03 evidence recheck: all four friend-package binaries pass
`firmware/SHA256SUMS.txt`; the preserved 8 MB Cube backup still hashes to
`c54bfed2bdb2cd139e76eb5682dc0e1de7230001417b04f9564521c5a9e3aae8`; the new
output-disabled image still hashes to the value recorded above. The Cube is
currently not exposed to WSL (`/dev/ttyACM0` absent; USB device not listed),
and there is no Ground Station or flashing process running. Thus no live
hardware check can be made in this turn.

Additional controller-limit review confirms the official CAN register map
offers several distinct direct voltage modes as well as current mode. Nothing
in the supplied friend binaries or current board profile establishes that a
12 V phase-voltage clamp is active. The pulse stays in current mode and the
12 V hardware gate remains unresolved; no setpoint or enabled profile has been
invented.

2026-12-03 live Ground Station recheck: after the user attached USB BUSID 1-1,
WSL enumerated `303a:1001` as `/dev/ttyACM0` and restored `dialout` access. I
restarted the Ground Station in `--read-only` mode and confirmed its window
title, live `CONNECTED` state, and sole ownership of the serial port. At
17:34, `GET_STATUS` was accepted with 0 rejected frames; attitude/IMU and
magnetometer plots were live, and camera frame count advanced. The Overview
motor panel showed W1/W2/W3 RPM and Q current as `NO DATA`; no motor command
was sent. Screenshot: `chat_outputs/usb-single-pulse-evidence/ground-station-usb-live-2026-12-03.png`.

2026-12-03 flash-link readiness: after the user asked to prepare the link, I
closed the read-only Ground Station and verified esptool v5.7.0 could connect
to `/dev/ttyACM0`, identify ESP32-S3 revision v0.2 (USB-Serial/JTAG, 40 MHz
crystal; MAC `1c:db:d4:5c:4b:a4`), upload its RAM flasher stub, and reset the
Cube. This was `chip-id` only; no flash write or erase occurred. The USB device
remains attached and the port is now unowned. The available app binary remains
the output-disabled build; a motor-enabled image is not prepared, and the 12 V
phase-output gate remains unresolved.

2026-12-03 temporary flash capability test: with the user's explicit
authorization, I performed a write/verify/restore test without booting the
temporary image. The current Cube flash was first read in full (8,388,608 bytes)
to `chat_outputs/usb-single-pulse-evidence/cube-before-flash-capability-test-2026-12-03.bin`
(SHA-256 `df478e7db22b89e3cd8aec708bff5a89860f5263e470fb13943d823c5dd6e73e`).
It differs from the older saved 8 MB backup, so the fresh readback—not that
older image—was used for restoration. Flash encryption and secure boot were
disabled. The on-device partition table matched the build: factory at
`0x20000`, 2560 KiB. I temporarily wrote the output-disabled C8 app (SHA-256
`421073be482e55c45b42deb3ab6714632fd7c7f46ae257c80d957470f42cc285`) to that
factory partition, verified it with esptool (`Hash of data verified` and
`verify-flash` successful), then restored the exact saved 1,163,264-byte
factory region (SHA-256
`a2a967b1b8ba99b7ea65b5bd7549a70fc5ed0bc1358712346593102ee2324494`) and
verified the restored bytes successfully before hard reset. The temporary app
was not booted. After reset the read-only Ground Station again showed live
IMU/attitude and camera frames; motor readings remained `NO DATA`, and no motor
command was sent. Post-restore evidence is at
`chat_outputs/usb-single-pulse-evidence/ground-station-after-flash-restore-2026-12-03.png`.
This verifies the USB/JTAG flash write and restore path while preserving the
Cube's pre-test contents in the tested region; it does not install or test
motor output.

Next: resolve the physical evidence listed above, especially the accepted MCP
clock/CAN timing and node/configuration data, a validated means to enforce the
12 V continuous phase-output limit, and fresh operator-side readiness. Then
prepare a separately hashed fixed-profile image and rollback/flash verification
plan. Until these gates are documented, do not enable, flash, or actuate a
motor.

## User-requested historical 1.2 A USB pulse (2026-12-03, resumed)

- The user explicitly accepted the specific risk that the 12 V continuous
  phase-output limit will remain unverified and requested exactly one
  historically tested 1.2 A Q-current pulse over USB. This acceptance does not
  establish the separate MCP/CAN clock or controller-feedback preconditions.
- Elevated read-only USB enumeration now confirms `303a:1001` at
  `/dev/ttyACM0`. Before probing, the read-only Ground Station was the sole
  owner (PID 18814); it was closed cleanly so the probe could be the only
  serial reader.
- `tools/usb_tmtc_probe.py` ran for 15 seconds and sent only
  `GET_CAPABILITIES`/`GET_STATUS`. It received 132 IMU, 131 MAG, 131
  `MOTOR_SPEEDS`, 187 camera chunks, 14 `SENSOR_STATUS`, and 5 capabilities
  reports. `SYSTEM_STATUS` reported `STANDBY`. Capabilities list no motor
  commands. All `MOTOR_SPEEDS` values remain invalid/null. Battery channel
  reported `init=0` (`NotConfigured`) and zero samples; no `BATTERY_DATA`
  arrived. Thus link is live, but there is no motor feedback or fresh battery
  measurement from the active sensor image.
- The current full 8 MB readback is present and still hashes to
  `df478e7db22b89e3cd8aec708bff5a89860f5263e470fb13943d823c5dd6e73e`;
  the preserved factory-region restore image hashes to
  `a2a967b1b8ba99b7ea65b5bd7549a70fc5ed0bc1358712346593102ee2324494`.
  The output-disabled app remains
  `chat_outputs/usb-single-pulse-idf/cube_adcs.bin`, SHA-256
  `421073be482e55c45b42deb3ab6714632fd7c7f46ae257c80d957470f42cc285`.
  No motor-enabled image has been built or flashed, and no motor command has
  been sent.
- Offline inspection of the current flash readback confirms its OTA0 partition
  contains the historical `cubo` ESP-IDF 6.1 image (`9a1c297-dirty`, built
  2026-11-16 11:15:51). The historical log establishes node 1 on each old
  CAN0/1/2 bus, 1 Mbps arbitration, 5 Mbps data and the exact 1.2 A / 1 s
  sequence. It does not expose a verified MCP2518FD clock source/frequency for
  the new C8 board profile. The live sensor image reports `OSC=0x460`, which
  indicates oscillator-ready/divider state but does not encode the external
  clock frequency. The old three-CS map also conflicts with the supplied
  single-MCP board design. Do not copy it as an unquestioned hardware profile.
- The existing pulse implementation requires a valid board profile, selected
  slot mapping, battery preflight, output-limit review and stop-behavior review.
  These are distinct fields; none was set to “verified” to bypass the gate.
  The user has waived only the unverified 12 V phase-voltage requirement. MCP
  clock/CAN configuration and read-only no-fault feedback remain unresolved;
  fresh battery preflight is unavailable in the currently flashed image.
- No pulse, other motor command, flash or erase occurred. The serial port is
  currently unowned after the probe. Restore the read-only Ground Station only
  after the next device operation is chosen.

Next action: obtain authoritative MCP2518FD clock source/frequency or a clear
photo of the oscillator marking and the board’s CAN/transceiver layout. Then
prepare a read-only configured CAN profile and inspect fresh controller
feedback before considering the accepted 1.2 A pulse. Also obtain a fresh
valid battery reading and confirm the operator is beside the Cube with the
wheel clear at the physical-test step. Do not mark the output-limit field
verified; preserve the user’s explicit risk acceptance separately.

## Board identification and factory clock selection (2026-12-03)

- The user confirmed the Cube uses the MikroElektronika MCP2518FD Click board
  and instructed us to use its factory settings.
- The manufacturer's product page identifies the JP1-JP2 clock selector's
  factory position as Right = 40 MHz; Left selects 20 MHz. Accordingly, the
  read-only profile will use a 40 MHz input, with CAN timing at the historical
  1 Mbps arbitration / 5 Mbps data rates. This resolves the clock-selection
  question on the basis of the identified board and the user's factory-setting
  instruction. Source: https://www.mikroe.com/mcp2518fd-click.
- At this point in the timeline, the user had not yet confirmed the module
  count. A later update below records the user's confirmation of three Click
  modules. The physical GPIO wiring remains unverified; the old three-CS table
  conflicts with the supplied current-board baseline.

## Three factory MCP2518FD Click modules confirmed; read-only build (2026-12-03)

- The user confirmed the Cube has three MikroElektronika MCP2518FD Click
  modules, that Right = 40 MHz and Left = 20 MHz, and instructed use of factory
  settings. The candidate read-only profile mistakenly combined the current
  board's SCK/MISO/MOSI GPIO7/8/9 with the historical firmware CS table
  GPIO2/3/4. The table was unverified for the current Cube; the later
  correction section below supersedes that candidate assumption.
- Built the output-disabled diagnostic app with ESP-IDF 6.1. Build completed
  successfully. Image:
  `chat_outputs/usb-single-pulse-candidate/idf-build/cube_adcs.bin`, size
  1,159,520 bytes, SHA-256
  `30653b74a173574f987674240953ba7797aeab95dbd5f09649e685c6d7d9fdfa`.
  The profile enables read-only CAN polling and battery telemetry, disables the
  buzzer pin to avoid colliding with the candidate's CS GPIO2, and leaves
  `enable_three_axis_motor_check=false` and `single_motor_pulse={}`. No motor
  command is enabled by this image.
- `git diff --check` completed without errors. No new tests were run.
- Before flashing, attempted to create a fresh full 8 MB readback at
  `chat_outputs/usb-single-pulse-evidence/cube-before-readonly-profile-2026-12-03.bin`.
  esptool failed before opening a device because `/dev/ttyACM0` was absent
  (`No such file or directory`). The attempted read did not access, erase or
  flash the Cube. The previously captured full image remains the last known
  backup, but a fresh backup is still required before any write.

Next action: reattach the Cube to WSL, verify `lsusb -d 303a:1001` and
`ls -l /dev/ttyACM*`, then repeat and hash the full 8 MB readback. Only after
that succeeds, inspect the active partition layout and flash the output-off
read-only image. Verify fresh battery and each motor controller's feedback
before preparing any output-enabled image. At the physical pulse step, confirm
the operator is beside the Cube and the selected wheel is clear.

## Read-only diagnostic image flashed and exercised (2026-12-03)

- WSL attachment recovered: `lsusb` showed `303a:1001`; serial port was
  `/dev/ttyACM0`.
- Fresh full flash readback completed: exactly 8,388,608 bytes. Its SHA-256 is
  `df478e7db22b89e3cd8aec708bff5a89860f5263e470fb13943d823c5dd6e73e`,
  matching the previously captured full backup byte-for-byte. The read-only
  image's partition table matched the flash table at 0x8000. Factory app slot
  is 2560 KiB at 0x20000; diagnostic image is 1,159,520 bytes.
- Flashed only the factory app image at 0x20000. esptool reported
  `Hash of data verified` and hard-reset the ESP32-S3. Boot log reports
  `Defaulting to factory image`. No bootloader, partition table, NVS, or OTA
  slot was written.
- The 15-second read-only TMTC probe completed. It sent only
  `GET_CAPABILITIES` and `GET_STATUS`; received 133 `BATTERY_DATA`, 133
  `MOTOR_SPEEDS`, 108 camera chunks, 14 `SENSOR_STATUS`, 5 capabilities and
  5 status packets. The system reports `STANDBY`, uptime advanced from 845 ms
  to 12939 ms, and the USB link remained live.
- Fresh battery telemetry: 24.9543 V pack total, six-cell average estimate
  4.15905 V/cell, threshold 21.0 V, `low_warning=false`; 133 samples arrived.
  This is a valid pack measurement and is not evidence that each cell was
  independently measured.
- Motor speed slots 1/2/3 all remain `valid=false`, with null speed and sample
  timestamps. The MCP SPI diagnostic fields remain uninitialized in this
  profile (`controller=0`, `devid=255`, `oscillator=0`), so the probe has not
  identified which CAN controller/bus lacks replies. Although firmware
  initialization emitted no matching failure log, fresh controller feedback
  has not been demonstrated. No motor command was sent.
- User requested a countdown before any motor-check command. At any later
  physical actuation step, provide a visible countdown and final readiness
  check before sending the single pulse command.

Next action: diagnose why the three historical node-1 diagnostic queries have
not produced valid motor feedback on the current three-Click setup. Resolve the
actual chip-select / interrupt wiring and per-bus controller startup state
before enabling the pulse command. Preserve the current full backup and
read-only flashed image until fresh controller feedback is obtained; no motor
actuation is authorized by the current evidence alone.
- Repeated the read-only probe after broadening `tools/usb_tmtc_probe.py` to
  retain all human-readable serial logs. Results were consistent: all three
  motor speed slots invalid; battery 24.9473 V / 4.15788 V average per cell;
  STANDBY. The retained startup log confirms the Cube booted the factory app
  slot at 0x20000. It contains bootloader output but no application-level CAN
  initialization diagnostic, so the exact failing bus remains undetermined.

## Correction: pin-map provenance and status (2026-12-03)

- The user asked where the proposed wiring GPIO CS2/3/4, SCK7, MISO8, MOSI9
  came from. It was not provided by the user and was not a verified physical
  wiring record.
- SCK7/MISO8/MOSI9 and the current intended one-controller CS3/INT4 mapping
  come from `Docs/firmware/C7_MOTOR_TRANSPORT.md` and the supplied current
  board baseline. The recovered older firmware has a *conflicting* three-entry
  CS table on GPIO2/3/4. It does not establish that the current Cube's three
  Click modules are wired with those pins.
- I incorrectly combined the current board's SPI signal pins with the older
  firmware's CS table and treated the resulting hybrid as a candidate physical
  map. The user confirmed three modules and factory clock-selector setting,
  but did not confirm any GPIO wiring. The read-only image flashed at 0x20000
  used that unverified hybrid. It emitted only the profile's read-only CAN
  diagnostic polls; no motor-control command was sent. The missing motor
  replies cannot be attributed to a wiring fault, absent controller, or wrong
  node based on this evidence.
- Stop using the guessed map for further physical diagnosis. Resolve the real
  three-module SPI/CS/INT wiring from a current schematic, labeled wiring
  photo, or direct continuity measurements before another CAN-enabled build.
  The full pre-flash 8 MB image remains available for rollback.

## Five-session repeatability check for the flashed CS2/3/4 candidate (2026-12-03)

- Ran three additional 15-second USB probes, completing five sessions in total
  across the current output-disabled candidate (the first two results are the
  earlier probe sessions). Each host probe sent only `GET_CAPABILITIES` and
  `GET_STATUS`; firmware's read-only CAN polling continued. Raw added captures
  are in `chat_outputs/usb-single-pulse-evidence/probe1-old-map/`.
- Results were intermittent: session 3 reported all three motor-speed samples
  valid at approximately -0.0655, +0.0650, -0.0463 rad/s; session 4 reported
  all three invalid; session 5 again reported all three valid at +0.0046,
  +0.0676, -0.0377 rad/s. Earlier sessions 1 and 2 were all invalid. Thus this
  profile sometimes receives controller feedback but is not yet repeatable.
  The small reported nonzero values are near-zero idle readings, not motor
  movement. No pulse was sent. Fresh battery values across the added sessions
  were 24.875, 24.906, and 24.881 V.
- This confirms some controller replies can arrive under the currently flashed
  candidate, but it does not identify which CS/bus configuration is valid per
  controller. It also does not resolve why full three-wheel validity drops in
  sessions 1, 2 and 4. The candidate still uses the unverified legacy-derived
  CS map. Treat this as a useful partial result, not a validated pinout.

## Operator requested shutdown / handoff (2026-12-03)

### Probe 1 — recovered-map-derived CAN readback, five sessions

- The currently flashed CS2/3/4-derived profile was exercised in five separate
  15-second read-only USB sessions. It is not the recovered original firmware;
  it is the current C8 implementation using that old configuration as a
  candidate. The host sent only `GET_CAPABILITIES` and `GET_STATUS`; the Cube's
  background motor poller sent diagnostic register-read requests, not torque.
- Sessions 1, 2 and 4 had all three motor slots invalid. Sessions 3 and 5 had
  all three valid. In both valid sessions, controller slots 1/2/3 reported
  mode 0, fault 0, valid diagnostic fields, controller bus voltages around
  23.6–23.9 V, and measured Q currents near zero (slot 1 around -0.049 A;
  slots 2/3 approximately zero). Speed samples were near zero (absolute values
  below 0.07 rad/s). These are idle/readback results, not motor motion.
- Conclusion: the legacy-derived pin/bus/node candidate can receive valid
  replies from all three configured controller slots, but did so only 2/5
  sessions. Its current C8 implementation is not repeatable yet. The earlier
  static/historical log separately establishes that the original Wi-Fi
  firmware completed physical motor tests; that does not make this new USB
  profile reliable.
- Captures for sessions 3–5 are in
  `chat_outputs/usb-single-pulse-evidence/probe1-old-map/`. Sessions 1–2 are
  represented in the prior progress entry/tool record, not separate files.

### Probe 2 — supplied board baseline SPI path, five repeated boot cycles

- Built and flashed a temporary diagnostic image using SPI mode 0, 1 MHz,
  SCK GPIO7, MISO GPIO8, MOSI GPIO9, and the supplied baseline's single CS GPIO3.
  It disables CAN polling, battery/buzzer initialization, three-axis checks,
  and the single-motor pulse. At boot it performed five MCP register and
  scratch-RAM pattern/restore attempts. No CAN frames or motor commands were
  sent by this profile.
- Five independent MCU reset/probe cycles all reported the same values through
  `SENSOR_STATUS`: MCP SPI status 1; DEVID 0; OSC 0x460; CiCON 0x04980040;
  RAM test status 1; test readback 0xA55A3CC3 (the requested pattern); restore
  readback 0xAA55AA55 (the original word). This is repeatable evidence that
  the SPI path to an MCP responds on the supplied CS3 mapping. It does not
  prove CAN timing, interrupt wiring, all three modules, or moteus replies.
- The current `MCP_SPI_PROBE` code repeats the register/RAM restore check five
  times at startup when this profile flag is selected. Image:
  `chat_outputs/usb-single-pulse-candidate/baseline-probe-build/cube_adcs.bin`,
  SHA-256 `b204540aee310a0d0b61ee6fc0d2b15275c2db5778c78f9bd13bc611bb4512e0`.
  Five-cycle captures are in
  `chat_outputs/usb-single-pulse-evidence/probe2-board-baseline/`.
- Fresh pre-flash 8 MB backup of the preceding candidate profile:
  `chat_outputs/usb-single-pulse-evidence/cube-before-baseline-pin-probe-2026-12-03.bin`,
  exactly 8,388,608 bytes, SHA-256
  `0f03a4885f878ffac95e103513813bc20b4a3dfe044c44a48a32264cc816781d`.

### Probe 3 — additional GPIO search

- Not run. The two candidate checks produced positive evidence: CS3 SPI access
  passed 5/5 boot cycles, and the legacy-derived CAN profile obtained valid
  readbacks for all three controllers in 2/5 sessions. The user had made this
  third search conditional on the first two not working. The evidence does not
  justify driving arbitrary/unassigned GPIOs. A five-attempt scan cannot
  exhaust every GPIO/peripheral permutation and could disturb pins assigned to
  the buzzer, interrupt, strap, USB, UART, sensors, or power monitoring.

### Stop state and resume plan

- No Ground Station, esptool, or probe process was left running. At the final
  port check `/dev/ttyACM0` was absent from WSL, so no serial owner remained
  and USB passthrough was no longer visible. The final firmware image written
  is the CS3 SPI-only diagnostic above; actuator output is disabled, CAN
  polling is disabled, and the five boot-time SPI checks have completed. It is
  safe for the operator to power down the Cube; no stop command is needed.
- No motor pulse has been attempted. No motor speed increase, current response,
  physical stop-after-pulse, or newly operator-confirmed axis mapping has been
  recorded. User's requested visible countdown remains mandatory before the
  future one-second command.
- Resume by reading this section, checking the Cube's current flash and USB
  attachment, and deciding whether to restore the saved pre-probe image or
  continue with a narrowly defined CAN reliability test. The next technical
  task is to explain/fix why the shared MotorPoller returned valid telemetry in
  only 2/5 sessions; do not broaden GPIO scanning or send torque until that is
  repeatable. Preserve the 12 V phase-voltage risk acceptance as accepted but
  unverified; do not falsely mark that hardware limit verified.

## Resume review and timeout-recovery work (2026-12-03)

### Current hardware check

- The Cube was accessible from WSL during this resume: USB ID `303a:1001`,
  `/dev/ttyACM0`. There was no Ground Station or other serial reader before
  probing. Two separate 15-second read-only TMTC probes were run and their
  complete text output is saved under
  `chat_outputs/usb-single-pulse-evidence/current-2026-12-03/`.
- The probe requested only `GET_CAPABILITIES` and `GET_STATUS`; no host motor
  command was transmitted. The running firmware continued its own
  read-only controller-diagnostics polling.
- First probe: 133 battery samples, 106 camera chunks, 133 `MOTOR_SPEEDS`
  packets; each of the three speed slots was valid only once and invalid 132
  times. One `MOTOR_DIAGNOSTICS` sample reported all three nodes in mode 0,
  fault 0, with valid fields and controller input voltages around 23.6–23.9 V.
  The one valid speed sample was near idle. Battery measured 24.939 V (6-cell
  average estimate 4.157 V/cell), above the 21 V warning threshold. Camera
  frames arrived. No IMU or magnetometer samples arrived in this image.
- Second probe: 133 battery samples and 106 camera chunks, but all 133 motor
  speed packets were invalid and no motor diagnostics packet arrived. Battery
  measured 24.911 V (6-cell average estimate 4.152 V/cell). This variation
  confirms the controller feedback is still not repeatable. These are voltage
  estimates and idle/read-only observations, not proof of cell-level voltage
  or physical motor movement.
- Both boot logs report the same partition layout and factory app offset
  `0x20000`, but the current app binary was not read back or hash-verified.
  Do not assume a local candidate file is byte-identical to the installed app.
  No flash write or motor actuation occurred during this resume.

### Code diagnosis and local fix

- `MotorPoller::poll()` permanently entered `Fault` on the first reply timeout
  and returned immediately on all later polls. The runtime has no automatic
  `reset()` caller. This is consistent with the pattern of one complete
  diagnostic read followed by invalid telemetry for the rest of the session.
  The two live probes reproduce that pattern, although they do not prove that
  it is the only cause of missing controller feedback.
- Added opt-in `MotorPollConfig::timeout_retry_delay_us`. A zero value keeps
  existing latched-timeout behavior. When explicitly enabled, a timeout clears
  the old feedback epoch, drains queued replies, waits the configured cooldown,
  and polls again. Bus, busy, malformed-reply, and clock errors remain latched.
  The output sequencer still sees feedback invalid/unavailable after timeout
  and must abort; this retry option does not issue any motor command.
- Added a runtime regression that proves timed-out read-only telemetry can
  recover only after a complete fresh three-node reply set, and that a bus
  error remains latched even with retries enabled. The untracked candidate
  `chat_outputs/usb-single-pulse-candidate/board_profile_legacy_map_spi_mode0.hpp`
  sets a 100 ms retry delay for a future output-disabled reliability build.
  That candidate still uses the unverified legacy-derived CS map and has not
  been built or flashed with this change.
- Native host build and focused tests passed from
  `/tmp/snapshot-2.12.26-host-build`: `control.runtime`, `control.motor_check`,
  `control.single_motor_pulse`, `control.single_motor_pulse_runtime`, and
  `control.motor_check_runtime` (5/5). `git diff --check` passed.
- Target firmware was not rebuilt. The ESP-IDF 6.1.1 source tree exists at
  `chat_outputs/toolchains/esp-idf-v6.1`, and the old target build artifacts
  identify IDF 6.1.1, but the required Python environment
  `chat_outputs/toolchains/espressif-tools/python_env/idf6.1_py3.14_env` is
  absent. Sourcing the local IDF `export.sh` reports that missing environment.
  The system ESP-IDF is 5.3.5 and is not an acceptable substitute for this
  firmware build. The project `.venv` was preserved and not modified.

### Stop state and next actions

- No probe or Ground Station process was left running. Final privileged
  enumeration again showed USB ID `303a:1001` at `/dev/ttyACM0`; no process
  owned the port at the final check. No motor command was sent.
- First restore or provision the documented ESP-IDF 6.1 Python environment
  without altering the project `.venv`; rebuild the exact output-disabled
  candidate and record its SHA-256. Before flashing, re-check USB, make a new
  full 8 MB readback, verify its hash and confirm the partition table. Keep the
  serial image output-disabled; use it only to determine whether timeout
  recovery makes repeated feedback stable over at least five sessions.
- If feedback remains unstable, stop CAN experimentation and resolve the real
  MCP2518FD chip-select/interrupt wiring, oscillator source, and bus topology
  from board evidence. The hybrid CS map remains unverified. Do not start the
  requested physical pulse until fresh feedback is repeatable and the other
  hardware gates in the goal handoff are resolved.
- The user's acceptance of the unverified 12 V phase-voltage limit remains
  recorded, but no safety measurement/enforcement was added and the physical
  pulse has not been attempted. At a future pulse, give a visible countdown,
  confirm the operator is beside the Cube and the wheel is clear, and command
  exactly one configured motor for one second only.

## Output-disabled timeout-retry firmware test (2026-12-03)

- Restored the ESP-IDF 6.1.1 toolchain expected by the existing build and
  confirmed `idf.py --version` reports 6.1.1. The target compiler/tool paths
  are under
  `chat_outputs/toolchains/esp-idf-v6.1/chat_outputs/toolchains/espressif-tools/`.
  The root project `.venv` remains unchanged.
- Built using `board_profile_legacy_map_spi_mode0.hpp`; the selected CMake
  profile is verified in the build cache. The image keeps
  `enable_three_axis_motor_check=false`, `single_motor_pulse={}`, and
  `motor_check_output={}`. Only background diagnostic reads and battery
  monitoring are configured. Build output:
  `chat_outputs/usb-single-pulse-candidate/idf-build/cube_adcs.bin`, 1,160,016
  bytes, SHA-256
  `c41cda355b89b56bfc28b20fc07b72666e037cd01cb3938afd6f7749794ddc47`.
- Before writing, read the full 8 MB flash to
  `chat_outputs/usb-single-pulse-evidence/cube-before-timeout-retry-2026-12-03.bin`.
  Size is 8,388,608 bytes; SHA-256
  `ad901aabe6521061d517c6e72e93700aadb0b893069ab2509aa45ee41a8c23e9`. The
  image partition table at offset `0x8000` matched the current flash readback.
- Flashed only the app at `0x20000`. esptool 5.7.0 reported
  `Hash of data verified`; no bootloader, partition table, NVS, or OTA slot was
  written. No host motor command was sent.
- Five independent 15-second read-only probes ran after the flash. All received
  camera frames and about 129–133 battery and motor-speed packets. Valid
  motor-speed sample counts (each of the three slots) were 4/133, 9/133,
  1/133, 5/129, and 0/133; all remaining samples were invalid. Diagnostic
  packet counts were 4, 9, 1, 5, and 0 respectively. When available, all three
  controllers reported mode 0/fault 0 at near-zero speed/current. Thus timeout
  retry is confirmed to recover some complete fresh read cycles, but telemetry
  still fails roughly 93–100% of the time and is not acceptable for actuation.
  Captures are saved in
  `chat_outputs/usb-single-pulse-evidence/timeout-retry-2026-12-03/run-01.txt`
  through `run-05.txt`.
- The read-only firmware remains on the Cube. At the final USB check,
  `303a:1001` was still at `/dev/ttyACM0`, and no probe/GS process remained.
  The Cube is idle and safe to power down.

### Updated interpretation and next diagnostic

- Timeout latching explains why a successful read was followed by no later
  retries. Enabling recovery improved the number of successful poll cycles in
  some sessions but did not make replies reliable, so there is another cause.
  Do not treat this code fix as resolution of the CAN hardware/profile issue.
- The current C8 startup calls `MCP251XFD::begin()` for all three devices with
  one shared `profile.can` configuration. The candidate sets one shared
  `XtalFreq=40 MHz`; if modules differ in JP4 setting, software cannot
  represent that today. The user had specified Right=40 MHz and Left=20 MHz
  factory selector meanings. The official MikroE MCP2518FD Click product page
  identifies JP4 Right as 40 MHz and Left as 20 MHz; actual positions on each
  of the three installed modules still need evidence. The board's CS wiring
  and interrupt routing also remain unverified.
- Source update: `BoardProfile` now retains the existing shared `can` config
  and can explicitly enable a complete `MCP251XFD_Config` override per bus.
  Runtime selection defaults to the shared config and rejects indexes outside
  the three supported bus slots. No override is enabled by default and no
  frequency, chip-select, interrupt, or controller mapping has been guessed.
  Any non-null `SYSCLK_Result` or `BitTimeStats` pointer in an override must
  point to storage that survives initialization; do not point at local
  temporaries. The example profile documents this contract. A native regression
  checks shared fallback, a distinct bus override, and invalid index handling.
- Next safe action: create a per-controller, read-only startup diagnostic that
  records SPI DEVID/OSC/CiCON for each actual CS and logs each CAN init result,
  without enabling any motor command. First establish which of the three
  installed modules is on each CS and its JP4 position using a clear board
  photo or continuity/visual inspection. Then make profile clocks independent
  per MCP where required and test the verified mapping. Do not scan arbitrary
  GPIOs or energize motors while speed feedback is this intermittent.

## Colleague-firmware route reviewed (2026-12-03)

- Captured the Cube's current full 8 MB flash, after the timeout-retry image
  was installed, to
  `chat_outputs/usb-single-pulse-evidence/colleague-firmware-review-2026-12-03/cube-current-full-flash.bin`.
  SHA-256: `cab1c77ef23fb9a64460f8d405a77b343f080f913fe008110496fe9b9a81fafc`.
  Also saved the NVS range at 0x9000 (24,576 bytes) separately and the current
  partition table at 0x8000. This supersedes earlier pre-retry backups as the
  rollback image for any next firmware change.
- The friend's four image hashes match `SHA256SUMS.txt`; the friend's
  partition table exactly matches the current Cube's table at offset 0x8000.
  The friend's README instructs flashing its bootloader, partition table,
  initial OTA data and app at 0x0, 0x8000, 0xf000 and 0x20000. It warns that
  erasing flash destroys NVS settings including cube name, sensor mounting,
  control gains and battery threshold. Therefore a full erase is not needed
  to test that image and should be avoided; flash those documented regions,
  preserve NVS, and retain the full backup for rollback.
- The supplied friend package contains binaries and a flashing batch file,
  not firmware source. An embedded probe cannot be added to that binary as if
  it were source. Before claiming command-level visibility, make a passive
  Wi-Fi/client capture or obtain source to instrument command dispatch and CAN
  send/receive. Passive captures show traffic on the observed interface; they
  do not reveal internal function calls that are not logged or transmitted.
- At the time of this static review, no colleague firmware had been flashed
  and no motor command had been sent. The later reference flash and boot
  evidence are recorded below; the live hotspot/HTTP validation and any
  one-at-a-time motor pulse remain pending.

## Colleague package and passive-observation audit (2026-12-03 continuation)

- Revalidated the saved 8 MiB rollback image by SHA-256; it still matches
  `cab1c77ef23fb9a64460f8d405a77b343f080f913fe008110496fe9b9a81fafc`.
  Revalidated the colleague package against `SHA256SUMS.txt`; bootloader,
  application, OTA data and partition table all pass. The partition table
  hash is the same as the saved Cube table. This verifies local files only;
  without a live USB device it does not refresh or prove the Cube's current
  flash contents.
- Static strings in the packaged `cubo.bin` confirm the image contains an
  ESP-IDF HTTP server, the documented `/info` and `/log` routes, CAN-FD,
  `moteus_tool/tview` Wi-Fi bridge logging, X/Y/Z bridge labels, and runtime
  diagnostics for CAN, wheel/controller mapping, stop, and timeout behavior.
  This is evidence that the features and log messages are compiled into the
  binary; it does not prove the routes or bridge ports are reachable on the
  currently powered Cube, nor does it recover source-level command handling.
- Disassembled the packaged image's IROM routine at `0x42015ab0`. It initializes
  three bridge slots with index 0, 1, 2 and port `5560 + index`, retries a
  failed initialization after 1000 ms, and contains the startup log template
  `moteus_tool/tview ... TCP/%d (X), %d (Y), %d (Z)`. This establishes that the
  supplied 65b2a8f binary is built to create TCP ports 5560–5562. The exact
  runtime association between the three indices and the physical wheels still
  needs its startup log and operator observation. The disassembly excerpt is
  saved at
  `chat_outputs/usb-single-pulse-evidence/colleague-firmware-review-2026-12-03/bridge-port-loop-disassembly.txt`.
- Static inspection also finds the bridge command prefixes `can send ` and
  `conf `, and log messages saying bridge ownership stops the wheels and a
  closed bridge leaves them stopped until `IDLE/STOP`. These strings support
  the legacy raw-CAN bridge design and intended stop handling; they are not
  evidence that a command was accepted or the wheels actually stopped. The
  `65b2a8f` parser disassembly independently confirms newline-delimited input,
  a 256-byte receive buffer, hexadecimal byte decoding capped at 64 bytes, and
  explicit malformed-input/transmit-queue-full responses. The prefixes show
  that this is a raw CAN bridge, not a high-level “pulse motor X” API. Its
  exact accepted frame syntax and response semantics still require live
  confirmation before sending a frame; do not use the `conf` path for guesses.
  Compiled logs also mention “2 min” without the PC and a disconnect path that
  leaves wheels stopped until `IDLE/STOP`; actual timer and stop behavior have
  not been exercised on this packaged image.
  The parser excerpt is saved at
  `chat_outputs/usb-single-pulse-evidence/colleague-firmware-review-2026-12-03/bridge-command-parser-disassembly.txt`.
- The package README documents a Cube AP name pattern and status page at
  `http://192.168.4.1`; it asks the operator for the network password. The
  firmware binary also contains credential-like strings. Do not copy those
  strings into this progress file or other logs. Use the operator-provided
  network details if a live connection is needed.
- `esptool v5.7.0 image-info` identifies this exact app as ESP32-S3 project
  `cubo`, version `65b2a8f`, ESP-IDF v6.1, compiled Nov 23 2026 12:10:34,
  1,341,744 bytes, DIO/80 MHz, 8 MiB target. Its embedded ELF SHA is
  `718522b81def01b77ed99bef1402c7e34aa6462551d6709b3a186c22d238ffcf`, but
  that ELF is not present in the downloaded package. A second filesystem
  search found only README, batch file, manifest and the same four binaries;
  it did not find the colleague's source or ELF. All four files in that
  download exactly match the preserved reference-package hashes.
- Parsed the saved full-flash backup's `ota_0` partition at `0x2a0000` and
  extracted its valid 1,021,072-byte app image to
  `chat_outputs/usb-single-pulse-evidence/recovered-ota0-2026-12-03/cubo-ota0-app.bin`
  (directory mode 0700, file mode 0600, because firmware images contain
  embedded network configuration). It identifies as `cubo` version
  `9a1c297-dirty`, built Nov 16 2026 with ESP-IDF 6.1; SHA-256 is
  `47a27a5e483ef8b44e0db3e90ff4f3774660d4441ad192ea9dd0d7f2379b46a9`, and
  the embedded ELF SHA is
  `cb7351f193ba3e40108af0f5c19e9d8ff196caa25c5e0ca8b8db539c669253e6`.
  The earlier recovered-image record names the same version/build time but
  reports a different app SHA-256 (`afc3a690…`). The earlier binary is no
  longer present here, so the discrepancy cannot be resolved offline.
  Therefore the 27 November physical test log is not binary-identity proof
  for either this backup's extracted image or the supplied `65b2a8f` package.
  Do not attribute those exact test results to either binary until the
  discrepancy is explained or the selected image is exercised on hardware.
- Audited `Ground_Station/ground_station/transports/legacy_wifi_http.py`:
  it only performs HTTP GETs to `/info` and `/log`, whitelists a small set of
  metadata and known log messages, and rejects `sendall`. It is therefore a
  read-only status adapter, not a TCP/CAN bridge client, packet sniffer, or
  motor-command probe. Its current log whitelist does not expose measured
  per-motor RPM/Q-current records. Do not describe a successful `/info` read
  or a TCP connection as proof of motor motion or stop.
- The colleague binary is not instrumentable with the proposed embedded
  probe because its source is absent. A host capture can record the host's own
  TCP request/reply bytes if the host is the bridge client. It cannot reveal
  internal CAN calls from another client or encrypted/unobserved Wi-Fi traffic.
  The binary's own `/log` output and any TCP replies are the available evidence
  unless source or a correctly wired CAN-FD listen-only analyzer is obtained.
- Ran `.venv/bin/python -m unittest Tests.test_cubo_http -v`: 4 tests passed;
  the optional live HTTP check was skipped. This verifies whitelist filtering,
  host validation, PowerShell encoding/error handling, deduplication and write
  rejection in the adapter. It does not validate connectivity to the Cube.
  `git diff --check` passed.
- Rechecked live access from this environment: `/dev/ttyACM*` is absent. USB
  enumeration and direct network checks are restricted in this shell
  (`libusb`/socket access denied), so no conclusion can be drawn about whether
  the physical Cube is powered, attached to Windows, or advertising Wi-Fi.
  No firmware was flashed, no TCP motor bridge was opened, and no motor command
  was sent during this continuation.
- Next safe action: when the device is available, attach it to WSL and confirm
  `/dev/ttyACM*`; before any flash take and verify a new full 8 MiB readback.
  For the colleague image, preserve NVS and use only its documented image
  offsets after reconciling the current partition table. Then join its
  documented network, validate a harmless `/info` and `/log` read, and log the
  raw bridge exchange only from the host that owns the TCP session. Physical
  pulses still require fresh feedback, operator readiness and a clear wheel.

## Host-side raw bridge capture tool prepared (2026-12-03 continuation)

- Added `tools/cubo_tcp_capture_proxy.py`. It listens only on `127.0.0.1`,
  accepts only the three statically confirmed bridge ports (5560–5562),
  connects upstream only when a local client connects, forwards bytes unchanged,
  and records timestamped client-to-Cube/Cube-to-client byte streams as
  base64 JSONL. It records both `captured` and `forwarded` events; a forwarded
  event means the local socket accepted `sendall`, not that the Cube or a
  motor controller acknowledged the command. Log creation is exclusive and
  mode 0600. Existing captures are never overwritten.
- Starting requires the explicit `--enable-transparent-forwarding` flag
  because this can pass raw CAN motor commands from a separate client. The
  proxy sends no protocol bytes itself. Connecting upstream may transfer CAN
  ownership to the PC and cause the Cube firmware to stop the wheels. Keep the
  Cube idle and wheel clear, and do not start a client until operator readiness.
- Example for the X/first-index bridge, after live Cube IP and network access
  are confirmed:

  ```bash
  .venv/bin/python tools/cubo_tcp_capture_proxy.py \
    --target-ip <CUBE_IPV4> --cube-port 5560 \
    --log chat_outputs/usb-single-pulse-evidence/colleague-firmware-review-2026-12-03/tcp-5560.jsonl \
    --enable-transparent-forwarding
  ```

  The local client must then connect to `127.0.0.1:15560`. Repeat with ports
  5561/5562 and local ports 15561/15562 for the other bridges. The static
  index-to-axis association still needs the firmware startup log/operator
  observation. The example was documented but not run against the Cube.
- Added five focused tests for argument gating, loopback/IP/port validation,
  exclusive owner-only capture-file creation, and bidirectional byte/log
  preservation. `.venv/bin/python -m unittest
  Tests.test_cube_tcp_capture_proxy -v` passed 5/5 using fake sockets. An
  initial real `socketpair` test was denied by this environment (`EPERM`), so
  the current tests do not prove OS-level TCP bind/connect behavior. No Cube
  socket was opened, no Wi-Fi command was sent, and no motor command was sent.
- `git diff --check` passes after the tool and test additions. Next, when the
  Cube is reachable from WSL/Windows, run the proxy against an idle bridge and
  a harmless, validated read-only client request. Inspect the resulting raw
  stream before any motor command. The existing GS HTTP adapter cannot itself
  generate that bridge request or show its motor feedback.

## Raw CAN dispatch bounds in the 65b2a8f binary (2026-12-03 continuation)

- Disassembled the bridge's decoded-frame dispatch routine at IROM
  `0x42014d54`. It rejects null records, rejects slot indices outside 0–2,
  requires the selected slot to exist, and checks the decoded frame length
  against the 64-byte maximum before entering the transport path. This is
  further evidence that the Wi-Fi interface is a raw CAN-FD frame bridge
  selected by one of three bridge slots, not a typed motor pulse command.
- The submit-path excerpt is saved as
  `chat_outputs/usb-single-pulse-evidence/colleague-firmware-review-2026-12-03/bridge-can-submit-disassembly.txt`.
  Disassembly can establish these validation bounds; it does not prove a CAN
  frame reached a controller, a controller accepted a moteus command, or a
  wheel moved. Exact slot-to-axis mapping and the accepted text grammar still
  need a runtime log and captured harmless request/reply from the selected
  firmware. The old 1.2 A history must not be used as proof of this different
  binary's runtime behavior.

## Independent per-bus CAN configuration support (2026-12-03 continuation)

- Rechecked the worktree and Cube visibility before editing. The existing
  development branch and all user changes were preserved. This shell cannot
  currently enumerate USB (`lsusb` reports a libusb permission error) and
  `/dev/ttyACM*` is absent, so no live Cube read, flash, or motor command was
  attempted.
- Added `can_bus_overrides[3]` and explicit per-slot enable flags to
  `BoardProfile`, retaining `profile.can` as the shared fallback. Runtime now
  selects the enabled config for each MCP2518FD slot and rejects an invalid
  slot index. Defaults leave every override disabled. No physical clock,
  bitrate, chip-select, interrupt, or controller map was added.
- Documented that each override is a complete `MCP251XFD_Config` and that
  pointer fields (`SYSCLK_Result`, `BitTimeStats`) must be null or refer to
  storage that remains valid through initialization. No override in the
  diagnostic build is enabled.
- Added native regression checks for shared fallback, an explicitly selected
  per-bus override, and out-of-range index rejection. Full native CMake build
  passed; focused `control.runtime` CTest passed 1/1; `git diff --check` passed.
- Built a separate ESP32-S3 image using ESP-IDF 6.1.1 and the existing
  read-only legacy-derived diagnostic profile. Build directory:
  `chat_outputs/usb-single-pulse-candidate/can-config-override-build-2026-12-03/`.
  Image size is 1,160,096 bytes; SHA-256 is
  `a770fb77f9bcbb46be0e5f31563a7b1eede8acef5400aba374b303fb11780667`.
  This profile enables only background motor diagnostics and battery
  telemetry; all actuator profiles remain empty/disabled. The profile's
  legacy-derived CS map remains unverified, so this build has not been flashed
  and is not a candidate for physical actuation.
- Next: obtain authoritative wiring and clock-jumper evidence for each fitted
  MCP2518FD, then configure the read-only profile per bus and confirm stable
  controller feedback over repeated sessions. Do not start a motor pulse until
  that readback is reliable and the remaining physical preflight is satisfied.

## Artifact recheck after continuation (2026-12-03)

- Revalidated all four colleague package binaries against its manifest; all
  hashes pass. The preserved full-flash file remains 8,388,608 bytes with SHA-256
  `cab1c77ef23fb9a64460f8d405a77b343f080f913fe008110496fe9b9a81fafc`.
  This is the last saved backup, not a fresh pre-flash readback; it must not be
  used as a substitute for the required new backup before a future write.
- Revalidated the separate output-disabled diagnostic app hash:
  `a770fb77f9bcbb46be0e5f31563a7b1eede8acef5400aba374b303fb11780667`.
  No firmware write was attempted because the Cube is absent from this WSL
  session.

## Historical bridge-client search (2026-12-03)

- Searched the preserved local Git history for the prior bridge client and raw
  motor frames. The historical `ground_station/motor_test.py` is only a pure
  three-slot schedule model; its docstring explicitly says it never opens a
  transport or writes to a device. The historical `ground_station/cubo_console.py`
  parses USB diagnostic logs and is not the Wi-Fi motor-bridge client. The
  `cubo_http.py` adapter only performs sanitized HTTP GETs to `/info` and
  `/log`.
- The records establish the old bridge text prefix (`can send <id> <hex>`),
  node/bus labels and the historical mode-9/Q-current/watchdog/stop values, but
  the reviewed local history did not yield the exact raw status-query, pulse,
  or stop frames used in the physical test. The successful 2026-11-27 result
  table is evidence about that session, not a byte-for-byte replay recipe for
  the `65b2a8f` package.
- Rechecked the operator-supplied
  `../ACADEMIA_EVOLEO_Cubo_firmware_demo_65b2a8f_20261130/` directory. It
  contains the same README, flash script, manifest, and four firmware binaries;
  it contains no C/C++ source, ELF, or map file to instrument. The four binaries
  match the locally preserved package manifest.
- Next reference-test step must therefore obtain a harmless, validated query
  exchange from the selected running binary (or the original client/terminal
  capture) before sending any raw frame. No frame has been guessed or sent.

## Independent controller telemetry iteration (2026-12-03)

- Confirmed the source-level cause of all-or-nothing motor telemetry: a poll
  timeout called `FeedbackBank::reset`, which erased successful replies from
  other nodes, and both telemetry publishers waited for a complete aggregate.
- Changed timeout recovery to cancel only requests still pending. Replies that
  were actually received remain cached with their own acquisition timestamps.
  The read-only poller continues to retry; it does not send actuator frames.
- Added per-slot timestamps/presence to `WheelSpeedSample` and
  `MotorDiagnosticSample`. `MOTOR_SPEEDS` and `MOTOR_DIAGNOSTICS` now publish
  each fresh real reply independently. Missing/expired controller slots encode
  null values and explicit invalid status; they are never encoded as zero.
  The Ground Station computes age per controller, retains stale-vs-never-seen
  distinctions, and the Overview/Diagnostics views continue to share the same
  telemetry model.
- Preserved the control gate: aggregate wheel-sample metadata is Valid only
  when all three controllers have fresh replies; `faults_known` stays false
  for partial or stale data. Motor actuation cannot pass from partial
  telemetry. The diagnostic schema remains backward compatible in the GS:
  older complete-snapshot frames are normalized as three slots at the common
  message timestamp; new firmware sends explicit slot validity/timestamps.
- Added tests for partial reply retention across timeout/retry, partial speed
  and diagnostics publication, unavailable values, independent staleness, and
  legacy diagnostics parsing. Added illustrative fixture
  `Shared/protocol/example_frames/motor_diagnostics_partial.ndjson` and
  documented the additive fields in `Shared/protocol/TMTC_ICD.md`; regenerated
  the design report ICD annex from that canonical contract.
- Validation: native build succeeded; focused native tests passed (6/6);
  complete CTest suite passed (82/82); focused Python tests passed (15/15);
  project `.venv` full Python unittest suite passed (449 tests, 84 skipped).
  The target ESP-IDF 6.1.1 build succeeded with the default, output-disabled
  profile. Image `chat_outputs/usb-motor-idf/cube_adcs.bin` is 1,160,512 bytes,
  SHA-256 `352d17666bca9a7194a9ed0268f1b1cbfd18b36338b1f236965eec1f74a8f2a4`.
  `git diff --check` passed. No source or Python virtual environment was
  cleaned. No firmware was flashed and no motor command was issued.
- The Cube is still unavailable in WSL during this check (`lsusb -d
  303a:1001` returns libusb `-99`; no `/dev/ttyACM*`). The successful build
  therefore proves target compilation only, not USB/hardware behavior. This
  image remains unflashed and is not the profile-specific enabled pulse image.
- Reproducible target build from the project directory, with the local IDF
  checkout and its already-installed Python environment:

  ```bash
  cd Cube_Firmware
  export IDF_TOOLS_PATH="$PWD/../chat_outputs/toolchains/esp-idf-v6.1/chat_outputs/toolchains/espressif-tools"
  source ../chat_outputs/toolchains/esp-idf-v6.1/export.sh
  idf.py -B ../chat_outputs/usb-motor-idf build
  ```

- Next action: attach the Cube to WSL, then repeat read-only Ground Station and
  controller-telemetry checks against the updated image only after the flash
  gates are met. The existing output-disabled image is not suitable for a
  motor pulse; preserve the verified full-flash backup and perform a fresh
  readback before any future write. The colleague-command reference and
  controller/wiring/12 V output-envelope hardware gates remain unresolved.

## Rebuild against the currently reported intermittent CAN profile (2026-12-03)

- The active goal handoff reports that the currently installed read-only image
  is `chat_outputs/usb-single-pulse-candidate/idf-build/cube_adcs.bin`,
  SHA-256 `c41cda355b89b56bfc28b20fc07b72666e037cd01cb3938afd6f7749794ddc47`.
  The five raw 15-second session summaries are present in
  `chat_outputs/usb-single-pulse-evidence/timeout-retry-2026-12-03/run-01.txt`
  through `run-05.txt`. They report complete three-slot valid-feedback counts
  of 4, 9, 1, 5, and 0, respectively, out of 129, 133, 133, 129, and 133
  `MOTOR_SPEEDS` samples. The older publisher marks all three slots valid or
  invalid together, so these captures do not identify per-controller reply
  rates. Runs 1–4 contain occasional diagnostic snapshots with mode 0 and
  fault 0; run 5 has no diagnostic snapshot. Since no motor command was sent,
  these records are read-only controller telemetry, not evidence of physical
  motor movement. The files are now verified locally; they were not
  recaptured from the Cube in this turn.
- Built a separate image from the current source with ESP-IDF 6.1.1 and the
  exact same `board_profile_legacy_map_spi_mode0.hpp` profile as that
  candidate. This isolates the per-controller telemetry/retry code change
  while retaining the read-only three-bus query setup. New image:
  `chat_outputs/usb-single-pulse-candidate/per-controller-readonly-build-2026-12-03/cube_adcs.bin`,
  1,160,832 bytes, SHA-256
  `cd420eed54c4c1ea08205ac5522d50e2e6a0c1e4bc6a1d27df29ec715893417d`.
  Image metadata validates as ESP32-S3, DIO, 80 MHz, 8 MB.
- The selected profile explicitly sets `read_motors=true` for telemetry,
  period 100 ms, retry delay 100 ms, nodes {1,1,1}, bus slots {0,1,2},
  reply timeout 50 ms, one shared 40 MHz MCP clock, SPI mode 0, and legacy
  derived CS {2,3,4}. It sets `enable_three_axis_motor_check=false`,
  `single_motor_pulse={}`, and `motor_check_output={}`. Thus the build
  contains read-only diagnostics and no enabled actuator profile. The legacy
  CS/clock/map values remain in conflict with the supplied C8 board design and
  are copied solely to compare against the reported currently running
  diagnostic profile; this is not physical validation or a motor-test image.
- Reverified the colleague package's four SHA-256 values against
  `firmware/SHA256SUMS.txt`; all match. Reverified the saved 8 MiB rollback
  file at `chat_outputs/usb-single-pulse-evidence/colleague-firmware-review-2026-12-03/cube-current-full-flash.bin`
  against SHA-256
  `cab1c77ef23fb9a64460f8d405a77b343f080f913fe008110496fe9b9a81fafc`.
  It remains a historical backup and is not the required fresh pre-flash read.
- Build command (run from `Cube_Firmware`):

  ```bash
  export IDF_TOOLS_PATH="$PWD/../chat_outputs/toolchains/esp-idf-v6.1/chat_outputs/toolchains/espressif-tools"
  source ../chat_outputs/toolchains/esp-idf-v6.1/export.sh
  idf.py -B ../chat_outputs/usb-single-pulse-candidate/per-controller-readonly-build-2026-12-03 \
    -DIDF_TARGET=esp32s3 \
    -DSDKCONFIG="$PWD/../chat_outputs/usb-single-pulse-idf/sdkconfig" \
    -DADCS_ENABLE_RUNTIME=ON \
    -DADCS_RUNTIME_PROFILE_HEADER="$PWD/../chat_outputs/usb-single-pulse-candidate/board_profile_legacy_map_spi_mode0.hpp" \
    build
  ```

- No flash or motor command was made. WSL currently has no
  `/dev/ttyACM*`; `lsusb -d 303a:1001` returns libusb `-99`. Next, reattach
  USB and verify the current image/port owner. Before any firmware write, take
  and hash a fresh full 8 MiB backup. If that preflight passes, use the
  separate read-only candidate for diagnostics, then capture its new
  per-controller samples and compare the individual slots with these old
  aggregate counts. Do not pulse a motor based on these telemetry counts alone.

## Bounded read-only colleague Wi-Fi capture (2026-12-03)

- Confirmed the documented colleague diagnostics interface is HTTP `GET /info`
  and `GET /log`. The existing Ground Station adapter already restricts those
  requests and sanitizes responses, but it does not preserve a time-stamped
  capture file. The existing TCP proxy is for raw-CAN bridges 5560–5562 and
  forwards arbitrary bytes; it is not an appropriate benign status probe.
- Added `tools/cubo_http_capture.py`, a bounded sampler that uses the
  read-only adapter for the two HTTP GET endpoints. It writes one JSONL record
  per sample with UTC and monotonic timestamps, sample number, paths, and
  sanitized response or exception class. Output files are created exclusively
  with mode 0600; no raw response body, credential-like field, TCP bridge, or
  motor command is recorded/sent.
- Added `Tests/test_cubo_http_capture.py`. `.venv/bin/python -m unittest
  Tests.test_cubo_http_capture -v` passed 3 tests covering successful samples,
  failed samples without response text, owner-only permissions, no-overwrite,
  host validation, and bounded sampling. `git diff --check` passed.
- Added the deterministic operator procedure and limitations in
  `Docs/integration/COLLEAGUE_WIFI_PASSIVE_CAPTURE.md`, including the exact
  WSL invocation and network troubleshooting.
- This is a software-side capture tool, not a live Cube result. WSL still has
  no `/dev/ttyACM*`; no live HTTP capture, firmware flash, or motor command was
  performed. The `/log` endpoint has not been shown to expose raw CAN frames or
  per-motor speed/current, so this tool cannot alone establish motor motion.
- Next: when the Cube is available, establish its actual Wi-Fi address and
  operator-provided network credentials, run the bounded HTTP capture, then
  verify the logger output. Separately reattach USB and take a fresh full-flash
  backup before any flash. Physical motor pulses remain gated on the documented
  interface, wheel clearance, operator readiness, visible countdown, and
  one-motor-at-a-time stop evidence.

## Historical pulse frame encoding cross-check (2026-12-03)

- The 2026-11-27 physical log records moteus mode 9, Q current 1.2 A, D current
  0 A, a 100 ms watchdog refreshed about every 50 ms, then two mode-0 stop
  frames and a status query. That log does not preserve the raw CAN bytes or
  prove which exact bytes were sent by the old host tool.
- Added a golden unit assertion for the same command values in the current
  `motor_transport::current()` encoder. With the recorded node 1 / host 0
  address, it produces extended CAN ID `0x00000001`, 24 data bytes:
  `01 00 09 0d 1c 9a 99 99 3f 0d 1d 00 00 00 00 0d 27 cd cc cc 3d 50 50 50`.
  The current encoder's mode-0 stop is ID `0x00000001`, data
  `01 00 00`; the expanded read-only diagnostics query is ID `0x00008001`,
  data `11 00 1d 02 11 0f 1e 03 1e 0d 1d 0a`.
- Rebuilt and ran `control.motor_transport`; it passed. These are deterministic
  outputs of our source encoder and its tests, not a capture from the colleague
  binary or proof that the colleague TCP parser uses the same CAN-ID/FD/BRS
  flags. Do not send these frames until a harmless live query has verified the
  selected bridge's text syntax, response format, addressing, and flags.
- No hardware was available to perform that live query; the Cube remains absent
  from `/dev/ttyACM*`. The next safe hardware action is still live interface
  validation followed by a fresh full-flash backup before any firmware write.

## USB one-shot software contract audit (2026-12-03)

- Re-read the current Ground Station command specification, TMTC pulse handler,
  Cube profile gate, `SingleMotorPulse` state machine, and Moteus output adapter.
  `MOTOR_PULSE_START` contains no host-selected slot/current/duration; the Cube
  profile chooses them. The pulse state machine fixes duration at 1,000 ms,
  refreshes at 50 ms, and caps each controller watchdog at 100 ms. Its profile
  is disabled unless profile, slot mapping, battery, output-limit, and stop
  verification flags and all fresh-feedback limits are valid.
- Link loss, abort, timeout, invalid feedback, or output failure initiates a
  stop path; completion waits for fresh stopped feedback. The configured
  current is still a profile value bounded to 2.5 A by code. No profile has
  been approved or enabled for this Cube, so the feature remains unavailable
  on hardware until its real bus/node mapping, current basis, battery range,
  speed/voltage bounds, and stop behavior are evidenced.
- Ran `control.single_motor_pulse` and
  `control.single_motor_pulse_runtime` from `chat_outputs/usb-motor-host`;
  both passed. These host tests prove state-machine/runtime logic, not the
  Cube’s physical CAN wiring or motor response.
- The saved user-authorized 1.2 A historic command is independently represented
  in the encoder golden test added above; this audit did not issue it. A fresh
  hardware backup and live harmless bridge/status exchange remain pending.

## Live host access recheck (2026-12-03)

- Rechecked `/dev/ttyACM*` and `lsusb -d 303a:1001`: no tty device is exposed;
  `lsusb` reports `unable to initialize libusb: -99`.
- Tried read-only Windows host queries (`Get-NetConnectionProfile`, Wi-Fi
  interface listing, and HTTP port checks) through `powershell.exe`. WSL
  interop failed before those commands ran with
  `UtilBindVsockAnyPort: socket failed 1`. `ip addr` / `ip route` are also
  unavailable inside this execution sandbox because netlink access is denied.
  These failures do not establish whether the Cube or hotspot is reachable;
  they establish only that this session cannot inspect Windows network state.
- No state-changing Windows, USB, Wi-Fi, flash, or motor command was run. Next
  live check must use a functioning Windows PowerShell session to inspect the
  joined SSID and Cube address, or restore WSL interop first; then run the
  documented read-only HTTP capture. USB must separately be attached before
  taking a fresh full-flash backup or flashing firmware.

## Colleague reference image flashed and boot-verified (2026-12-03)

- Windows `usbipd.exe list` reported BUSID `1-1` Attached; elevated WSL saw
  `303a:1001` at `/dev/ttyACM0`. No serial reader or project process owned the
  port at preflight. The normal sandbox shell could not see the forwarded USB
  node, so hardware operations used the approved elevated device context.
- Took a new full-flash readback with ESP-IDF-bundled esptool v5.7.0:
  `chat_outputs/usb-single-pulse-evidence/cube-before-colleague-flash-2026-12-03.bin`,
  exactly 8,388,608 bytes, mode 0600, SHA-256
  `cab1c77ef23fb9a64460f8d405a77b343f080f913fe008110496fe9b9a81fafc`.
  This matches the earlier saved image byte-for-byte, establishing that the
  prior timeout-retry image was still present before the reference flash.
- Extracted the current partition table and NVS to the owner-only folder
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/`.
  The table parser verified NVS `0x9000`/24 KiB, otadata `0xf000`/8 KiB,
  factory `0x20000`/2560 KiB, OTA0 `0x2a0000`/2560 KiB, and OTA1
  `0x520000`/2560 KiB. Current table SHA-256 is
  `681085911a1f67535f67e2e47a8298fda39568246a6fbf42c57acfd525473105`; the
  separate 24 KiB NVS copy SHA-256 is
  `31ecce390911fb9d61bdb94513e5dd6a04a0feb78fd93fefdfc6910bb4f6899b`.
- Verified all four colleague package hashes against its manifest. The first
  write attempt was rejected by esptool argument parsing before opening serial;
  it did not alter flash. The corrected command was:

  ```bash
  chat_outputs/toolchains/esp-idf-v6.1/chat_outputs/toolchains/espressif-tools/python_env/idf6.1_py3.14_env/bin/esptool \
    --chip esp32s3 --port /dev/ttyACM0 --baud 460800 \
    --before default-reset --after hard-reset write-flash \
    --flash-mode dio --flash-freq 80m --flash-size 8MB \
    0x0 chat_outputs/reference-firmware-65b2a8f/firmware/bootloader.bin \
    0x8000 chat_outputs/reference-firmware-65b2a8f/firmware/partition-table.bin \
    0xf000 chat_outputs/reference-firmware-65b2a8f/firmware/ota_data_initial.bin \
    0x20000 chat_outputs/reference-firmware-65b2a8f/firmware/cubo.bin
  ```

  esptool reported `Hash of data verified` for every region. No `erase-flash`
  was used and no write targeted NVS at `0x9000`.
- Read back `0x20000` for the package app length (1,341,744 bytes). The saved
  `cubo-readback.bin` exactly matches `cubo.bin`; both SHA-256 values are
  `61eddbbbcb751899e5f3d31f82fc6a4bcee8f7da91522062b38c24404db8307d`.
- Read the USB boot console at 115200 baud with DTR/RTS held low. The owner-only
  10,624-byte capture (after redacting the credential-related diagnostic line) is
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/boot-console.txt`.
  It confirms app `cubo` version `65b2a8f`, ESP-IDF v6.1, compiled 2026-11-23;
  AP+station startup with AP DHCP address `192.168.4.1`; HTTP routes `/info`,
  `/log`, `/ota`, `/reiniciar`, `/demo`, `/nome`, `/ws`; and bridge ports
  5560/5561/5562. Runtime reports CAN0 CS GPIO2, CAN1 CS GPIO3, CAN2 CS GPIO4
  initialized, X/Y/Z on CAN0/1/2, node IDs 1/1/1, arbitration/data rates
  1,000,000/5,000,000 bit/s, and velocity mode. This is runtime initialization
  evidence for this image; it does not prove controller replies or physical
  movement.
- The saved station SSID `GUEST-EVOLEO` is not found on 2.4 GHz; the app logs
  repeated reason 201 retries. Windows remains on `Vodafone-54A5E8`; a scan
  from this host did not show an `EVOLEO@...` SSID. Thus the AP is reported
  started by firmware but has not yet been reached from the PC. No motor/CAN
  command has been sent.
- Next: have the operator connect Windows to the Cube's advertised AP using the
  operator-held password (do not retrieve or copy embedded credentials). Then
  run the bounded read-only HTTP capture against the confirmed AP address and
  validate `/info` and `/log`. Only after logger validation and operator
  readiness may one historical pulse be considered.
- After flashing and booting, saved another full flash readback at
  `chat_outputs/usb-single-pulse-evidence/cube-after-colleague-flash-2026-12-03.bin`,
  exactly 8,388,608 bytes, mode 0600, SHA-256
  `2cf6248929342975c4f400aa1c852bbcf80a1cdcfad0fd6861df2475ea7f8cd2`.
  The partition table still verifies identically, and the app extracted from
  this full readback matches `cubo.bin` byte-for-byte with SHA-256
  `61eddbbbcb751899e5f3d31f82fc6a4bcee8f7da91522062b38c24404db8307d`.
- Important NVS observation: although the flash write list did not include
  `0x9000`, a post-boot NVS readback differs from the pre-flash readback. The
  pre-flash NVS SHA-256 is `31ecce390911fb9d61bdb94513e5dd6a04a0feb78fd93fefdfc6910bb4f6899b`;
  the later NVS extracted from the post-flash full backup is
  `243bd2d71869d7df4da3e7ff33a5d9ebf0b2534cd45692a60e3f7579203e086c`.
  The binary comparison counts 8,192 differing bytes across pages 0, 2, and 5.
  A privacy-preserving NVS comparison reports the same 55 key names before and
  after, no added/removed keys, and only one changed key name:
  `nvs.net80211:opmode`. No stored values were printed. This is consistent
  with the boot log reporting station+softAP mode, but does not prove which
  code path wrote it. Both pre-flash and post-flash full images and NVS copies
  are preserved; do not restore or overwrite NVS without first identifying
  the settings affected.

## Fixed one-frame Wi-Fi controller query prepared (2026-12-03)

- Rechecked Windows network status after the colleague flash: it remains on
  `Vodafone-54A5E8`. A scan found neither an `EVOLEO@...` name nor the Cube
  softAP BSSID `1C-DB-D4-5C-4B-A5`. USB remains attached. The Cube serial log
  says the AP DHCP server started on `192.168.4.1`; this is not yet a working
  PC-to-Cube network path.
- Added `tools/cubo_moteus_readonly_probe.py`. It accepts only the Cube IPv4,
  one of ports 5560–5562, a bounded timeout, and a new log path. It sends one
  hard-coded diagnostics read query from the source-tested encoder and stores
  the raw response bytes in a mode-0600 JSONL file. It cannot accept arbitrary
  CAN IDs, payloads, motor current, or duration. It requires an explicit
  bridge-ownership acknowledgement because opening the bridge may transfer
  control away from the onboard task.
- The fixed candidate line is `can send 32769 11001d02110f1e031e0d1d0a`; ID
  32769 is extended ID `0x8001`, node 1 / host 0, with read-only register
  queries for mode/velocity/fault and diagnostic measurements. The frame bytes
  are confirmed by the current C++ encoder test, but the colleague TCP text
  parser's ID interpretation and actual response remain unverified. No query
  has been sent to the Cube.
- Added `Tests/test_cubo_moteus_readonly_probe.py`; its three tests pass for
  exact fixed request, bounded reply capture, no-overwrite, owner-only file
  permissions, and rejection of invalid host/port/timeout. The query procedure
  and limitations are documented in
  `Docs/integration/COLLEAGUE_WIFI_PASSIVE_CAPTURE.md`.
- Next physical step: connect Windows to the Cube AP using the operator-held
  password and report the network name. Then capture sanitized HTTP status,
  run one read query on a single bridge port, and verify its raw response before
  considering any motor command.

## Follow-up serial capture and current access state (2026-12-03)

- Completed the previously started bounded, read-only UART follow capture and
  saved it at
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/serial-follow-01.txt`
  (10,454 bytes after redaction, mode 0600). It repeats the firmware's startup reports for
  CAN0/1/2, node IDs 1/1/1, the advertised AP at `192.168.4.1`, and bridge
  ports 5560/5561/5562. It also shows battery ADC `23.59 V` at that historical
  capture time. These are firmware logs, not current live measurements. The
  capture contains no controller reply, no CAN query, and no motor command.
- A fresh attempt from the current restricted WSL shell to invoke Windows
  PowerShell failed at WSL interop (`UtilBindVsockAnyPort`); local `lsusb` and
  `/dev/ttyACM*` checks also cannot access the forwarded USB device in this
  shell. This is a tooling-context limitation, not evidence that the physical
  USB cable or Cube is disconnected. Earlier escalated hardware-context
  checks did confirm attachment; verify again in that context before flashing
  or opening serial.
- Next action remains to make the colleague AP reachable from Windows (or
  report that the phone cannot see it), then collect read-only HTTP and one
  controller diagnostic reply. No pulse is authorized by this serial capture.
- A fresh read-only scan from the hardware-capable Windows context now sees
  `EVOLEO@Cygnus` at the expected BSSID `1c:db:d4:5c:4b:a5`, 91% signal on
  2.4 GHz channel 6. `usbipd list` reports Cube BUSID 1-1 as Attached. Windows
  remains connected to `Vodafone-54A5E8` at `192.168.1.201`; `netsh wlan
  connect` reports there is no saved profile for `EVOLEO@Cygnus`. No password
  was retrieved or displayed. Thus the AP is now confirmed visible, but the
  host is not yet connected and HTTP/controller tests remain blocked on an
  operator-entered Wi-Fi connection.
- Rechecked after that scan: Windows is still connected to `Vodafone-54A5E8`
  and `usbipd list` still reports BUSID 1-1 (`303a:1001`) Attached. No HTTP
  request or controller query has been made because the host is not on the
  Cube network. The next required action is unchanged: join the visible Cube
  AP from Windows using the owner's locally held password.
- Rechecked the official moteus configuration reference during this follow-up.
  It defines `servo.max_voltage` as an input-bus overvoltage fault threshold,
  `servo.max_power_W` as an output-power cap bounded by the board profile, and
  `servo.max_current_A` as phase-current limiting. None is documented as an
  independently enforced 12 V phase-voltage ceiling. Fixed-voltage mode
  disables the current limit and is not an acceptable replacement. Therefore
  the 12 V enforcement gate for our separate USB firmware remains unresolved;
  the user's acceptance for the historically tested reference-firmware pulse
  is not carried over to a different firmware image. Source:
  [official moteus configuration reference](https://github.com/mjbots/moteus/blob/main/docs/reference/configuration.md).

## Connection and read-only review (2026-12-04)

- Windows read-only status confirms the Wi-Fi adapter is connected to
  `Vodafone-54A5E8` (`192.168.1.201`). A scan sees the Cube AP
  `EVOLEO@Cygnus` at BSSID `1c:db:d4:5c:4b:a5`; Windows is not associated with
  it. `usbipd list` reports Cube BUSID 1-1 (`303a:1001`) Attached.
- WSL sees the USB JTAG/serial device as `/dev/ttyACM0`, mode `crw-rw----`,
  owner root/group dialout. Before capture, no process owned the device. A
  bounded eight-second UART read ran at 115200 baud with DTR and RTS low, sent
  no bytes, and then closed the port. The owner-only capture is
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/serial-follow-02.txt`,
  10,431 bytes, mode 0600, SHA-256
  `28bc768b9e69e096cbb9e88c02b5b1c711944faf88b13dba65c148c5ab89fb72`.
- This UART capture identifies the running colleague `cubo` demonstrator as
  app version `65b2a8f` (ESP-IDF v6.1, built Nov 23 2026). It reports
  CAN0/1/2 initialized with CS GPIO2/3/4, node IDs 1/1/1, arbitration/data
  timing 1/5 Mbit/s, velocity mode, and its AP at `192.168.4.1`; it also
  reports the three Wi-Fi bridge ports. These are firmware startup messages,
  not successful moteus replies. The boot log reports an ADC battery sample of
  22.74 V, compared with its logged 22.2 V alarm threshold. Treat 22.74 V as
  the value from that startup capture, not a continuously refreshed live
  reading. No motor speed/current sample, CAN diagnostic reply, or physical
  movement was observed.
- One credential-related diagnostic line was removed from each local serial
  capture (`boot-console.txt`, `serial-follow-01.txt`, and `serial-follow-02.txt`)
  to avoid retaining or disclosing the embedded Wi-Fi credential. Their modes
  remain 0600. The evidence files are now sanitized; do not treat them as byte-
  for-byte raw UART dumps.
- Re-ran focused host checks from the correct Python import context: 64 tests
  passed, 2 optional network tests skipped. The earlier attempt from the wrong
  working directory failed on test import paths and was not a code failure.
  The existing native CTest build passed 82/82. `git diff --check` passed.
- The Ground Station is not running and owns no serial port at this check. No
  firmware was flashed, no CAN query was sent, and no motor command was sent.
  The live Cube remains the colleague Wi-Fi image; the project's output-
  disabled USB image is a separate, unflashed artifact.
- Next: join the visible AP from Windows using the operator-held password.
  Then run bounded `/info` and `/log` reads; if those work, use one fixed
  read-only controller query on one bridge port and validate the reply. Do not
  pulse until feedback and all applicable hardware gates are established.

## Ethernet + Cube Wi-Fi and live HTTP diagnostics (2026-12-04)

- Confirmed both PC links are up simultaneously. Ethernet is up at 1 Gbit/s
  with IPv4 `192.168.1.234` and gateway `192.168.1.1`. Wi-Fi is up on
  `EVOLEO@Cygnus` (BSSID `1c:db:d4:5c:4b:a5`), IPv4 `192.168.4.2`, gateway
  `192.168.4.1`. Windows can therefore keep internet over Ethernet while
  reaching the Cube over Wi-Fi. Windows HTTP returned 200 for Cube `/info`
  and GitHub over HTTPS.
- WSL does not route directly to `192.168.4.1` in its normal process context
  (`urllib` reports `URLError`); the unprivileged Windows PowerShell interop
  bridge also failed. In the hardware-capable context the existing
  sanitized PowerShell bridge worked. The first attempt to run the documented
  helper directly exposed a missing project-root `sys.path` bootstrap. Fixed
  `tools/cubo_http_capture.py` to support the documented invocation and its
  focused tests pass 3/3.
- The first bounded attempt (`colleague-wifi-http-2026-12-04-01.jsonl`) saved
  five transport errors without response bodies. The successful retry is
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/colleague-wifi-http-2026-12-04-02.jsonl`:
  five of five samples succeeded, mode 0600. It contains only allowlisted
  `/info` fields and sanitized `/log` lines.
- All five samples identify `65b2a8f`, ESP-IDF v6.1, IP `192.168.4.1`, and
  uptime increasing from 1265 to 1272 seconds. `/info` reports RSSI as 0; this
  field is not interpreted as a valid link-strength measurement. The
  allowlisted `/log` returned recent camera counters (latest: 12,682 images,
  zero camera failures, 12,674 with target, zero transmitted) and stationary
  gyro-bias diagnostics near `+0.98,+0.91,-1.09 deg/s`. It returned no CAN
  diagnostic or battery diagnostic lines. These are HTTP application logs,
  not controller replies or an independent image stream.
- The Cube web service and internet coexist; no network settings were changed
  by the capture. No Ground Station was launched, no raw-CAN bridge was
  opened, no controller query or motor command was sent, and no flash occurred.
  Next motor-investigation step is the fixed read-only controller query on one
  port, but first confirm the Cube is idle because opening that bridge can
  transfer CAN ownership from the onboard task. This query does not command a
  motor, but its bridge-side effect remains a documented consideration.

## Single fixed controller query (2026-12-04)

- The operator confirmed the Cube was idle and approved one read-only query.
  Ran `tools/cubo_moteus_readonly_probe.py` once on bridge port 5560, using
  only its hard-coded query: extended CAN ID `0x8001`, payload
  `11 00 1d 02 11 0f 1e 03 1e 0d 1d 0a` (node 1 / host 0 diagnostics read).
- The TCP bridge returned exactly three bytes, ASCII `OK\n`. This is a bridge
  acknowledgement that it accepted the text command; there was no CAN frame
  or decoded controller status in the reply. Therefore it does not prove that
  the controller replied, and no feedback, fault, speed, current, voltage, or
  temperature value can be claimed from this query.
- Owner-only raw response record:
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/colleague-can-query-5560-2026-12-04-01.jsonl`
  (235 bytes, mode 0600, SHA-256
  `0aa9b127d939c62ca0465ad6af3204b530b1d30eb8310f21e02a6911f83773f7`).
  No additional bridge port or CAN query was tried. No motor setpoint, pulse,
  stop frame, flash, or Ground Station command was sent.
- The captured bridge ACK does not settle whether the query frame reached a
  moteus controller or how this firmware streams CAN receive frames to a
  `moteus_tool` client. Resolve the bridge receive/response contract from
  authoritative source or an independently documented client before another
  query; do not treat a TCP `OK` as controller telemetry.

## Read-only demonstrator WebSocket telemetry and control review (2026-12-04)

- The PC maintained Ethernet internet and Wi-Fi access to the Cube AP at the
  same time. A metadata-only GET of the demonstrator page and inspection of its
  served JavaScript identified the manual wheel controls. No page button or
  slider was operated.
- The page defines Velocity and Torque modes for each wheel. It clamps velocity
  requests to 6000 rpm and torque requests to 0.5 Nm. The first `+` step is
  therefore 600 rpm in Velocity mode or 0.05 Nm in Torque mode. The command
  sends `SET_WHEEL_MODES` (17), selects manual link mode with `SET_MODE` (2),
  then sends a three-element normalized `SET_PWM` (5) vector. While nonzero,
  the page refreshes that setpoint every 200 ms. STOP sends `STOP` (8) and
  returns to mode 0. The browser has a 1.5-second deadman, but the control is
  not intrinsically a one-second pulse: an active page can keep refreshing it.
- A read-only WebSocket `PING` (command 1) received an ACK status 0 and 80
  `CBTM` telemetry snapshots over 3.16 seconds. This is the first live
  demonstrator telemetry evidence in this record; it supersedes earlier entries
  saying no motor-speed/current sample had been observed. Every snapshot
  reported all three slots in mode 0 and fault 0. CAN TX/RX counters advanced
  with zero reported drops. The firmware-reported wheel speeds remained close
  to zero (maximum absolute values by slot: 1.03, 1.44 and 0.97 rpm), with
  near-zero q-current. These are idle telemetry values, not evidence that a
  motor moved, and the stream does not expose a per-slot sample-valid flag.
- The battery telemetry was approximately 22.688 V. Slot 1 controller-reported
  bus voltage reached 22.165 V, slightly below the firmware's 22.2 V alarm
  threshold. This leaves little margin; recharge and recheck before any powered
  motion test.
- Evidence is owner-only at
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/colleague-demo-ws-ping-2026-12-04-01.jsonl`
  (mode 0600, SHA-256
  `88994842a4e1e3c864bc694022747bc1d3acec13947b683b566af3b7a6703951`). It
  contains a PING and returned ACK/telemetry, not a wheel setpoint. No motor
  command, STOP command, or buzzer command was sent in this capture.
- The page also defines `SET_BUZZER` command 11 and exposes buzzer controls.
  The command argument mapping and relationship to the physical buzzer circuit
  have not yet been verified. The current UART reports GPIO44 for its buzzer,
  while the supplied C8 design assigns GPIO2 to an active-high buzzer and GPIO44
  is unassigned. This pin conflict means neither pin may be driven based on the
  current evidence. Earlier GPIO2 pulse attempts produced no audible sound.
- At this checkpoint, no demo wheel command had been sent. This was superseded
  by the user's later explicit request and the physical test below. For future
  tests using this colleague demo, follow the demo's own Torque/Velocity,
  normalized setpoint, keepalive and STOP semantics; the separate historical
  q-current test's 12 V phase-voltage assumption is not a gate for the demo API.

## Supervised demo wheel and buzzer tests (2026-12-04)

- The user confirmed the battery was charged, connected and on, was beside the
  Cube to observe movement, and explicitly requested a Wheel X test at 0.05 Nm
  Torque for one second, followed by STOP/mode 0. The earlier stale telemetry
  was invalid (zeros and growing CAN drops); a receive-only UART capture showed
  a 24.77 V pack reading. The serial capture coincided with an ESP-ROM boot
  sequence, so opening the USB console may have reset the Cube despite DTR/RTS
  being held low. The user reconfirmed Wi-Fi after that reboot.
- The active image remained colleague demo `65b2a8f`, ESP-IDF 6.1. Test was
  sent over the Cube's Wi-Fi WebSocket, not USB and not the local USB firmware.
  Preflight WebSocket telemetry then showed 24.74 V battery, all three wheel
  slots near zero speed, faults 0, and CAN TX/RX advancing with zero drops.
- Exact wire sequence (all commands received ACK status 0): `SET_WHEEL_MODES`
  (17) `[1,0,0]` (Torque on logical Wheel X/slot 0; other slots Velocity but
  zero setpoint); `SET_MODE` (2) `[2]` (manual); `SET_PWM` (5) `[0.1,0,0]`
  refreshed at 200 ms intervals; `STOP` (8); then `SET_MODE` (2) `[0]`.
  The normalized Wheel X value is `0.05 Nm / 0.5 Nm = 0.1`. The interval from
  first setpoint to STOP was 0.980 s. All other normalized wheel setpoints were
  zero. This exercises the demo control as implemented; it does not prove that
  our USB firmware implements the same path yet.
- The operator identified the moving physical motor as X, matching logical
  Wheel X / slot 0, and later reported it visibly stopped. The operator
  considers the remaining logical Y/Z labels correct; those motors were not
  separately spun in this session. Live telemetry for Wheel X rose from near zero to a
  reported peak of 5,570 rpm during/just after the pulse. In the first 0.79 s
  following STOP, samples ranged 3,374–5,570 rpm even as mode returned to 0;
  no fault was reported. This conflicts with the visual stop observation and
  must remain flagged. A later read-only PING 48-sample window showed all wheel
  speeds near zero (Wheel X range -1.12 to +0.82 rpm), mode 0, fault 0, battery
  24.73 V and CAN drops 0. Thus the later telemetry settled, but the exact
  immediate mechanical coast-down time was not captured.
- Wheel command evidence is owner-only at
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/demo-wheel-x-0p05Nm-1s-2026-12-04-01.jsonl`
  (mode 0600, SHA-256
  `1efc3ab096b7327094b51da91b6b4b489eba19674e063d94fd1e98464318e87c`). The
  later read-only 48-sample file is
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/demo-ws-readonly-poststop-2026-12-04-01.jsonl`
  (mode 0600, SHA-256
  `2a24c09d92cc1a6c7003d91091492a83717cb79d8a4d1c8a662c2a77104391d4`). The
  user confirmed the physical X motor moved, matching logical Wheel X/slot 0.
  Y/Z names are accepted by the user but were not individually verified by
  motion in this session.
- The page source showed buzzer UI pulse maps to `SET_BUZZER` (11) `[1,0.5]`.
  Three separate requests were acknowledged with status 0; the user confirmed
  hearing all three half-second beeps. UART reported `buzzer: no GPIO 44` (the
  log says the buzzer is on GPIO44), so this is successful audible evidence for
  the buzzer command/output on this running unit. It confirms the operational
  path; the supplied drawing's GPIO44 “unassigned” label is a documentation or
  board-revision mismatch. No direct GPIO writes were issued.
- Buzzer ACK evidence:
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/demo-buzzer-3x0p5-2026-12-04-01.jsonl`
  (mode 0600, SHA-256
  `5f7c009f253af49b5e3dce983ec6a541299b38f85e42b06e2b646dde1106d39c`). The
  sanitized UART evidence is
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/serial-live-before-motor-2026-12-04-01.txt`
  (mode 0600, SHA-256
  `c617eb0fe639351cafc88f3f1b22349db82c44f331fcd3c5946ef2449b6bfe0e`).
- The first post-charge WebSocket capture returned zero-initialized battery and
  motor fields and a rising CAN-drop counter; it is retained at
  `chat_outputs/usb-single-pulse-evidence/colleague-preflash-2026-12-03/demo-ws-pretest-2026-12-04-02.jsonl`
  (mode 0600, SHA-256
  `71ee2d72ab4ed7a8326006246da12197c5cdeaad9a2c6ec98b03231dfd4e9884`). After a fresh boot,
  subsequent samples had live voltage and advancing CAN replies. The first
  bounded post-UART probe timed out while the Cube AP was restarting; Windows
  reconnected through its saved profile. The AP and `/info` are currently
  reachable again, with no further firmware or network configuration change.
- Do not repeat a motor pulse until the immediate post-STOP telemetry behavior
  has been reviewed. The X mapping is now user-confirmed. No further motor
  command has been sent. Next implementation work can now model
  the observed Wi-Fi command sequence and map these semantics into the local
  USB-TMTC feature without claiming that the current USB image drove this test.
