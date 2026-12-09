# Development difficulties and recovery guide

**Snapshot:** 3 axis motor manual control - 6.12.26
**Last consolidated:** 2026-12-06
**Purpose:** Preserve the problems encountered, the evidence that resolved or narrowed them, and repeatable recovery steps so future contributors do not repeat failed assumptions.

This document is a guided index, not a replacement for source or the dated
engineering log. Each issue links to the retained files where the implementation
or chronology can be checked. Historical results are labeled as such. Operator
observations, source facts, measured telemetry, and hypotheses are not
interchangeable.

## How to read the evidence

- **Source-confirmed** means the checked-in implementation or configuration
  contains the behavior. It does not by itself prove the behavior on a physical
  Cube.
- **Recorded measurement** means a timestamped log/telemetry observation. It is
  historical and applies only to the recorded firmware/profile and session.
- **Operator-confirmed** means the operator reported what they saw or heard.
- **Unresolved/inference** means evidence was insufficient to establish a cause.

The main chronological source is
[`integration/USB_MOTOR_CHECK_PROGRESS.md`](integration/USB_MOTOR_CHECK_PROGRESS.md).
It is intentionally long: use its headings to follow the timeline, and use this
guide to find the relevant stages. The current snapshot is not a live Cube
connection. See [`integration/CURRENT_STATUS.md`](integration/CURRENT_STATUS.md).

## 1. Snapshot, source, and firmware identity were easy to confuse

### What happened

The project has several historically named folders and more than one Cube
firmware path. The colleague's prebuilt Wi-Fi demo and this project's ESP-IDF
firmware are separate applications with different command protocols and
transport paths. A working motor movement on the colleague demo does not prove
that the project firmware's USB or Wi-Fi commands work. A Ground Station window
opening also does not prove it connected to the expected Cube image.

### Evidence and current rule

- The distinction between the recovered demo and project runtime is recorded
  in [`integration/RECOVERED_WIFI_MOTOR_FIRMWARE.md`](integration/RECOVERED_WIFI_MOTOR_FIRMWARE.md)
  and the Wi-Fi/demo entries in the chronological motor log.
- The current architecture and image/profile caveats are summarized in
  [`../HANDOFF.md`](../HANDOFF.md).
- Before interpreting any reading, identify the running firmware, transport,
  Cube endpoint, and Ground Station process. Label results as demo, project
  firmware, simulator, or source-only.
- Do not use a binary string, demo web page, or prior screenshot as proof that a
  feature exists in the currently flashed project image.

## 2. WSL USB attachment was mistaken for a usable device

### What happened

Windows `usbipd list` sometimes showed the ESP32-S3 as **Attached**, while the
agent's WSL environment had no corresponding device node. BUSIDs changed after
re-enumeration. In one recovery episode the device appeared as `0000:0002` and
failed descriptor requests; trying to attach a stale BUSID failed. Linux
commands such as `lsusb` and `/dev/ttyACM0` were also pasted into PowerShell,
where they are not valid commands.

### Repeatable checks

1. In **Administrator PowerShell**, run `usbipd list` and identify the current
   row by VID:PID `303a:1001` (Espressif USB JTAG/serial debug unit). Do not
   assume the previous BUSID is still correct and do not attach an unknown
   `0000:0002` descriptor-error row.
2. Attach the current matching BUSID with `usbipd attach --wsl --busid <BUSID>`.
3. In **Ubuntu/WSL**, check `lsusb -d 303a:1001`, then `ls -l /dev/ttyACM*`.
   Confirm the active user belongs to `dialout` if permissions deny access.
4. Close any application that already owns the serial port before opening a
   probe. A successful USB attach is not proof that the Ground Station can
   open that port; only one process can own it at a time.
5. If the device re-enumerates with an error after power removal, refresh
   `usbipd list`, use the new matching BUSID, and re-check in WSL. Never infer
   attachment from a stale terminal transcript.

The live operator transcripts and USB ownership/recovery chronology are in
[`integration/USB_MOTOR_CHECK_PROGRESS.md`](integration/USB_MOTOR_CHECK_PROGRESS.md)
and [`integration/USB_SINGLE_MOTOR_PULSE_PROGRESS.md`](integration/USB_SINGLE_MOTOR_PULSE_PROGRESS.md).
The supported project runtime currently uses Wi-Fi/TCP; USB is for flashing and
read-only probes. See [`../README.md`](../README.md) and
[`SETUP_ALL_PLATFORMS.md`](SETUP_ALL_PLATFORMS.md).

## 3. USB, Wi-Fi, AP mode, and the old demo used different doors

### What happened

The early Ground Station could open a USB serial connection yet display no
telemetry or camera frames. That was not proof of working sensor/motor TMTC.
The older demo provided HTTP status/log pages and a distinct raw Moteus bridge;
the project Ground Station speaks its own TCP/NDJSON TMTC protocol. In some
WSL sessions, Windows could reach the Cube access point while WSL itself could
not route to `192.168.4.1`.

### Recovery and interpretation

- For project operation, connect the host Wi-Fi to the Cube's configured AP
  (historically observed as `Cube-ADCS-XCheck`) and use the configured TMTC
  endpoint (historically `192.168.4.1:5000`). Treat these as this board/profile's
  values, not universal defaults. The password and private local board profile
  must stay out of Git.
- WSL may need the documented Windows relay when mirrored networking cannot
  route to the AP. Follow the platform steps in
  [`SETUP_ALL_PLATFORMS.md`](SETUP_ALL_PLATFORMS.md); do not change the Cube's
  network settings merely because WSL has a routing problem.
- The colleague-demo Wi-Fi ports and HTTP endpoints are not the project TMTC
  protocol. Do not send project JSON to an undocumented demo port or assume the
  demo's controller settings apply to the project image.
- Record the exact transport and endpoint with each capture. “Connected” means
  socket/serial opened; separately confirm valid messages and fresh samples.

Implementation entry points include
[`../Ground_Station/ground_station/transports/wifi_tcp_tmtc.py`](../Ground_Station/ground_station/transports/wifi_tcp_tmtc.py),
[`../Ground_Station/ground_station/transports/usb_serial_tmtc.py`](../Ground_Station/ground_station/transports/usb_serial_tmtc.py),
and the firmware TMTC/runtime components under
[`../Cube_Firmware/components/adcs_runtime/`](../Cube_Firmware/components/adcs_runtime/).

## 4. Camera said “live” while the view waited for frames

### What happened

The Ground Station initially displayed “waiting for camera frames over USB”
even while the camera feature appeared enabled. The actual project camera data
path was Wi-Fi/TCP TMTC; the USB wording reflected a misleading/old UI
expectation. In the older demo, camera capture counters advanced but logs
showed zero images sent, which is a different failure from the project GS
frame display issue.

### Recovery and evidence

- Check the project Cube's emitted camera-frame messages and the GS frame
  assembler/display path, not only a “camera live” status label.
- The project frame reassembly/display was corrected and the operator later
  confirmed that the image was working. See the camera entries in
  [`integration/USB_MOTOR_CHECK_PROGRESS.md`](integration/USB_MOTOR_CHECK_PROGRESS.md).
- Current implementation locations are
  [`../Cube_Firmware/components/adcs_runtime/src/features/camera/camera_capture.cpp`](../Cube_Firmware/components/adcs_runtime/src/features/camera/camera_capture.cpp),
  [`../Ground_Station/ground_station/features/camera/frame_assembler.py`](../Ground_Station/ground_station/features/camera/frame_assembler.py),
  and [`../Ground_Station/ground_station/ui/features/camera_stream.py`](../Ground_Station/ground_station/ui/features/camera_stream.py).
- Do not claim that a camera works because frames are captured, sequence IDs
  advance, or the UI says “live”; confirm frames arrive and render.

## 5. Motor values went blank, appeared stale, or looked implausibly sparse

### What happened

Early read-only images did not provide the independent motor-speed message the
Ground Station expected. Later images supplied readings but X/Y/Z feedback was
intermittent, with Z particularly unreliable. A plot going blank was initially
misdiagnosed as a scale problem; the operator clarified the actual fault was
stale channels. Clearing a FIFO too aggressively and retrying all three
controllers after one timeout were investigated as contributors, but do not
assume either is the sole root cause.

### Changes and remaining limits

- The current model stores per-axis measured values, freshness/age, and gaps.
  Missing data must remain a gap; never draw zero or interpolate across a stale
  interval as though it were a measurement.
- Firmware retry logic was changed to retry a controller that missed its CAN
  response without needlessly disturbing successful X/Y updates. This improves
  isolation but does not prove Z wiring or guarantee no future gaps.
- The Control view uses a fixed ±3,000 RPM display scale by current project
  decision. This is a display/request range, not a verified controller-side
  speed clamp or factory limit.
- Earlier sample windows showed materially fewer Z replies than X/Y; the
  operator accepted Z's current readings as sufficient for a limited check.
  That was a temporary test decision, not a declaration that Z telemetry is
  fully reliable.

See the telemetry and motor-check timeline in
[`integration/USB_MOTOR_CHECK_PROGRESS.md`](integration/USB_MOTOR_CHECK_PROGRESS.md),
especially the entries on read-only sessions, the Z stale window, retry
behavior, RPM plotting, and the nine-check plan. Code entry points:
[`../Cube_Firmware/components/adcs_runtime/src/tasks/motor_poll.cpp`](../Cube_Firmware/components/adcs_runtime/src/tasks/motor_poll.cpp),
[`../Ground_Station/ground_station/features/motors/telemetry_model.py`](../Ground_Station/ground_station/features/motors/telemetry_model.py),
[`../Ground_Station/ground_station/features/motors/rpm_plot_model.py`](../Ground_Station/ground_station/features/motors/rpm_plot_model.py),
and [`../Ground_Station/ground_station/ui/features/motor_readings.py`](../Ground_Station/ground_station/ui/features/motor_readings.py).

## 6. “NOT_ALLOWED_NOW” hid several different reasons

### What happened

The Ground Station reported `NOT_ALLOWED_NOW`, which looked like an arbitrary
invisible wall. It was a generic command rejection category, not one single
failure. The detailed X-only investigation found time-dependent freshness and
command sequencing issues, mode/fault/current conditions, and CAN arbitration
or lock failures as distinct possible causes. An early request could be rejected
because its feedback timestamp was not newer than the command; waiting for the
next fresh sample or fixing sequencing resolved that particular startup race.
It did not mean every rejection was harmless or that all checks could be
removed.

### Correct debugging method

1. Read the adjacent `COMMAND_REJECTED` reason and timestamps, not only the
   generic `NOT_ALLOWED_NOW` label.
2. Identify which axis the gate applies to. The X-only investigation explicitly
   separated the X gate from unrelated Z freshness; do not make a single-axis
   test wait on Z unless the current source actually has that dependency.
3. Check sample age, controller mode, fault, current, battery state, lease,
   busy/active check state, and transport result at the same time.
4. Fix a demonstrated race or reporting defect. Do not bypass stale-feedback,
   fault, battery, or stop interlocks just because a previous screen looked
   normal.

The source investigation and bounded rejection diagnostics are indexed by the
`NOT_ALLOWED_NOW`, X-only gate, and startup-refresh headings in
[`integration/USB_MOTOR_CHECK_PROGRESS.md`](integration/USB_MOTOR_CHECK_PROGRESS.md).
Relevant code includes
[`../Cube_Firmware/components/adcs_runtime/src/features/motor_check/motor_check_runtime.cpp`](../Cube_Firmware/components/adcs_runtime/src/features/motor_check/motor_check_runtime.cpp)
and [`../Ground_Station/ground_station/ui/features/wheel_rpm_control.py`](../Ground_Station/ground_station/ui/features/wheel_rpm_control.py).

## 7. Acknowledgement, target RPM, measured RPM, and physical motion are different

### What happened

Several attempts were accepted or acknowledged but did not immediately produce
the expected RPM or visible movement. Conversely, X later moved physically
while the measured response lagged the target. An accepted command only proves
the receiver accepted that message. A target plot is the requested setpoint,
not controller feedback. A STOP acknowledgement does not prove zero speed.

### Verified model and reporting rules

- Project control uses a direct RPM request through the project's Wi-Fi/TCP
  TMTC command path. The Cube translates it to the moteus velocity mode; target
  RPM and measured RPM are separate signals. The older `power_percent` wire
  field is retained for compatibility and is misleadingly named; it does not
  mean direct PWM in the current timed RPM check.
- Operator-confirmed X tests recorded three successful +1,200 RPM / 1-second
  runs with measured peaks around 1,198–1,208 RPM and approximately 2.10–2.16 s
  to settle by fresh feedback. This is historical evidence for X, not a claim
  that every axis or current build passed every check.
- The operator subsequently confirmed movement of Y and Z in manual checks.
  The detailed Z +1,200 RPM / 1-second entry records `STOP UNCONFIRMED` after
  stale Z feedback. A later operator summary says the third wheel hit a current
  threshold; the exact link between those observations remains unresolved.
- The +3,000 RPM upper request/display range was selected by the project. The
  older demo's 6,000 RPM UI value and assumed current/torque caps are not proof
  of factory settings. Do not report unverified controller limits as active.

### Stop and coast-down

Continue to distinguish command sent, command acknowledged, controller mode,
measured speed, and physical stop. The old demo log once showed high reported
RPM after STOP even though the operator saw the wheel stopped; later samples
were near zero. The project firmware has its own readings and stop behavior.
For future tests, retain a timestamped measured coast-down curve and mark
`STOP UNCONFIRMED` if fresh independent feedback cannot establish settling.
See `Colleague-demo raw command and coast-down evidence recheck` and the X/Y/Z
test entries in [`integration/USB_MOTOR_CHECK_PROGRESS.md`](integration/USB_MOTOR_CHECK_PROGRESS.md).

## 8. Battery warning mismatch and the accidental sleep/recovery loop

### What happened

An early test image produced SOS and then disappeared from USB/Wi-Fi. The
source had a critical-battery path that entered ESP deep sleep after telemetry;
this required BOOT/RESET recovery and was unacceptable for routine low-battery
handling. Investigation found the test profile omitted the board ADC gain
`1.8459822`: an ADC pin sample around 1.5705 V could then be interpreted as
about 13.65 V pack, falsely below the 21 V critical threshold even though the
operator's actual pack was about 25.2 V. This is a documented diagnosis for
that test-profile incident, not permission to assume every warning mismatch
has the same cause.

### Current policy and non-negotiable recovery lessons

- 22.8 V pack (3.8 V average/cell equivalent for 6S) is warning-only and
  requests SOS. It does not by itself inhibit motor operation.
- 21.0 V pack (3.5 V average/cell equivalent) is a separate critical condition
  that stops/inhibits configured motor paths. The pack ADC cannot measure each
  cell individually; “per-cell” is an average.
- Deep sleep was removed. The ESP must remain awake and recoverable; do not
  reintroduce light sleep, deep sleep, or low-battery reboot as a polishing
  detail. Do not discharge a real battery to test thresholds.
- Validate ADC scale against a known meter/pack measurement and the exact active
  board profile before diagnosing threshold logic. Preserve raw ADC pin voltage,
  scale, pack voltage, sample age, and warning/critical flags together.
- A GS warning that remains latched after the Cube alert clears may be a host
  alert-lifecycle/freshness issue. Inspect source and timed telemetry; do not
  “fix” it merely by adding an arbitrary one-second delay without proving the
  mismatch mechanism.

Sources: [`Cube_Firmware/components/adcs_core/include/adcs/battery_monitor.hpp`](../Cube_Firmware/components/adcs_core/include/adcs/battery_monitor.hpp),
[`../Cube_Firmware/components/adcs_runtime/src/features/battery/low_battery_buzzer.cpp`](../Cube_Firmware/components/adcs_runtime/src/features/battery/low_battery_buzzer.cpp),
[`../Ground_Station/ground_station/features/sensors/battery_monitor.py`](../Ground_Station/ground_station/features/sensors/battery_monitor.py),
[`../Docs/firmware/S5_BATTERY.md`](firmware/S5_BATTERY.md), and the detailed
battery/critical recovery entries in
[`integration/USB_MOTOR_CHECK_PROGRESS.md`](integration/USB_MOTOR_CHECK_PROGRESS.md).

## 9. Buzzer output pin was disputed by source drawings

The firmware test used GPIO44 and an operator reported hearing the project's
SOS pattern. The available schematic labels GPIO2 for the buzzer and does not
assign GPIO44, so the drawing and runtime evidence do not agree. The audible
test confirms sound occurred during that test configuration; it does not prove
the schematic is correct, the exact electrical route, or that GPIO44 is the
universal board pin. Keep the hardware-map discrepancy open until the assembled
board is traced or measured. See the buzzer entries in
[`integration/USB_MOTOR_CHECK_PROGRESS.md`](integration/USB_MOTOR_CHECK_PROGRESS.md),
[`integration/PHYSICAL_HARDWARE_BASELINE.md`](integration/PHYSICAL_HARDWARE_BASELINE.md),
and the local profile notes in [`../HANDOFF.md`](../HANDOFF.md).

## 10. Board profile and CAN facts were partly inferred

The project uses three logical wheel/controller routes, but exact physical
module wiring, chip-select, interrupt, clock jumper, and per-axis CAN behavior
must come from the assembled board and active profile. A successful MCP SPI
register/RAM probe on one chip-select proves SPI access there; it does not prove
all three CAN buses or motor controllers. Public Click documentation and a
colleague's firmware can guide investigation but do not replace measurements on
this Cube.

The current active hardware profile and credentials are intentionally not in
the public snapshot. The tracked default profile is inert. Reconstruct the
active profile from reviewed evidence before building a physical image; do not
copy guessed pin maps, clock values, bitrate, node IDs, or safety caps into
defaults. See [`integration/PHYSICAL_HARDWARE_BASELINE.md`](integration/PHYSICAL_HARDWARE_BASELINE.md),
[`integration/USB_SINGLE_MOTOR_PULSE_PROGRESS.md`](integration/USB_SINGLE_MOTOR_PULSE_PROGRESS.md),
and [`../HANDOFF.md`](../HANDOFF.md).

## 11. ESP-IDF build instructions pointed to the wrong project root

An old guide referred to a root `firmware/` path that does not exist in this
repository and treated Windows as the only supported workflow. The actual
ESP-IDF project root is `Cube_Firmware/`; the project requires ESP-IDF 6.1.x.
The default tracked board profile is intentionally inert, and the active local
profile contains credentials and hardware configuration. A clean clone cannot
recreate the exact flashed physical image until that profile is reconstructed
without publishing secrets.

Use [`firmware/BUILDING.md`](firmware/BUILDING.md) and
[`SETUP_ALL_PLATFORMS.md`](SETUP_ALL_PLATFORMS.md). Host CMake/CTest and Python
tests were verified from a fresh WSL clone; an ESP-IDF 6.1 runtime build and
native Windows/Linux/macOS end-to-end runs were not verified in this snapshot.
Do not treat host tests as firmware build or hardware validation.

## 12. What is still open

The snapshot's board is not live-connected during this documentation pass.
The exact cause of the reported third-wheel current-threshold block remains
unresolved; Z telemetry remains less reliable than X/Y; and no complete,
instrumented 0.5/1/2-second test matrix for every wheel is claimed. No
attitude-stabilization result is claimed. The authoritative next actions are in
[`integration/COMMISSIONING_KANBAN.md`](integration/COMMISSIONING_KANBAN.md).

When adding new evidence, append it chronologically to
[`integration/USB_MOTOR_CHECK_PROGRESS.md`](integration/USB_MOTOR_CHECK_PROGRESS.md),
update this guide only when a repeatable lesson has been established, and
include source paths, firmware/profile identity, transport, timestamps, and
whether the claim is measured, operator-reported, or inferred.
