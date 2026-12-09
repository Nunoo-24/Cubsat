# C7 software preparation: SPI / MCP2518FD / moteus

The cube hardware is available and the supplied board design is recorded in
[`../integration/PHYSICAL_HARDWARE_BASELINE.md`](../integration/PHYSICAL_HARDWARE_BASELINE.md).
This document prepares and tests the software layers; **physical C7 acceptance
remains open**. No motor is enabled by startup, no C6 Hardware arming permission
is added, and no device IDs, oscillator frequency, signs, torque constants or
mechanical ratios are invented.

## Components

`Cube_Firmware/components/motor_transport` is separate from adcs_core:

- `moteus.hpp/.cpp`: bounded CAN-FD frames, explicit-node query/stop/torque
  encoding, strict reply profile and a three-wheel feedback bank using canonical
  S1 metadata. Output velocity is converted from shaft turns/s to relative wheel
  rad/s with an explicitly configured signed scale. No implicit identity mapping.
- `mcp_bus.hpp/.cpp`: upstream MCP251XFD driver, initialization, 1 Mbit/s arbitration
  and 5 Mbit/s data, TX/RX FIFOs (four 64-byte messages each), reception filter,
  normal CAN-FD mode, bounded sends/receives, Busy/Empty/error outcomes. FIFO
  overflow is an error, not an empty receive. Initialization failures remain
  NotReady. A successful enqueue is not proof of motor execution or bus ACK.
- `esp_spi.hpp/.cpp`: explicit ESP-IDF SPI2 ownership, SPI mode 0, synchronous
  CS-delimited transfers and a monotonic-millisecond callback. No constructors
  initialize peripherals. No ISR is installed; reception is polled. C8 owns
  scheduling, priority and measured latency. The object must outlive the bus.
- `adcs_runtime/moteus_motor_check_output.hpp/.cpp`: explicit three-node
  sequential-check output adapter. A missing/unverified board profile, mapping,
  Q-current rating or stop behavior disables it. When configured, percentage
  maps linearly to the declared per-wheel continuous Q-current rating, with a
  separate safe-current ceiling that may not exceed 50% of that rating. This
  is a current proxy, not measured mechanical power or a torque limit. Each
  request is limited to a one-second moteus watchdog, and the active node receives a Mode=0 stop before
  the next node is commanded. A successful MCP FIFO enqueue is still not proof
  of controller ACK or motor motion. The portable TMTC
  `Session` now accepts an explicitly injected `MotorCheckHandler`, validates
  `MOTOR_CHECK_START`/`ABORT`, reports `MOTOR_CHECK_STATUS`, and advertises the
  commands only with a handler and bounded percentage ceiling. The default
  session has no handler and rejects motor commands. C8 source contains the USB
  Serial/JTAG TMTC transport, but the sensor-only candidate profile injects no
  motor handler and the Moteus adapter is not wired to a verified board profile.
  A 2026-12-03 read-only diagnostic build was flashed to factory at `0x20000`
  after a full-flash backup; it enables sensor sampling and the MCP scratch
  probe only. Its `read_motors=false` profile does not initialize CAN or enable
  motor output. The previous full-flash capture had identified the older `cubo`
  build `9a1c297-dirty` on OTA0. See the latest [USB motor-check progress](../integration/USB_MOTOR_CHECK_PROGRESS.md)
  for current image and rollback hashes. Physical C8 output remains disabled.
- `third_party`: MIT MCP251XFD runtime source pinned to the recorded commit,
  with license/provenance. Host and target compile the same protocol/driver code.

The supplied board baseline specifies one MCP2518FD: SCK GPIO7, MISO GPIO8,
MOSI GPIO9, CS GPIO3, INT GPIO4, and an external 10 kOhm CS pull-up to 3.3 V.
Treat that as the intended design pinout. The recovered old `cubo` image instead
contains a three-entry CS table on GPIO2/3/4; that is a conflicting firmware
configuration, not this board's pinout (GPIO2 is the buzzer here). SPI frequency
defaults to zero (unconfigured), with an 8 MHz software ceiling; the actual
MCP2518FD oscillator and exact timing segments for this board must still be
verified. Static analysis recovered 1 Mbit/s arbitration and 5 Mbit/s data rates
for the old three-bus firmware, but not the oscillator/segment configuration;
those nominal rates are not automatically transferable to a one-MCP C8 board.
The supplied pinout still assigns the buzzer to GPIO2, but the local firmware's
one-shot SOS on GPIO44 was heard on the assembled Cube on 2026-12-04; the
development profile now uses GPIO44 for this unit. See the latest motor-check
progress log for the test image, backup and remaining trigger/telemetry checks.
`McpBus::begin` accepts the explicit upstream interface/config structures,
which name clock source and frequency.

Before CAN initialization, the optional board-profile MCP probe reads DEVID,
OSC and CiCON and performs a scratch RAM pattern test. The pattern test first
saves the target word, writes/reads the pattern, restores the saved word, and
verifies restoration. `SENSOR_STATUS.mcp_spi.ram_test_status` distinguishes
initial-read, pattern-write/read/mismatch, and restore-write/read/mismatch
failures; the two readbacks expose the pattern and restore results. This probe
does not initialize CAN or transmit CAN frames. Register values that are all
zero remain ambiguous even when the RAM test passes, so they do not authorize
CAN polling or motor output.

## moteus profile and command meaning

Sources: manufacturer [CAN protocol](https://mjbots.github.io/moteus/protocol/can/)
and [register reference](https://mjbots.github.io/moteus/protocol/registers/).
Identifiers use explicit source/destination IDs; broadcast is rejected. Frame
padding is NOP (0x50). Query requests int8 Mode(0), float Velocity(2), int8 Fault(15).
Replies may reorder these three subframes but must contain each exactly once;
wrong ID, truncation, errors, duplicates, nonfinite velocity or unsupported fields
are rejected atomically. This narrow profile must be verified with the actual
device firmware; no generic register-protocol completeness is claimed.

The pure transport layer now also provides a separate `query_diagnostics()` /
`decode_diagnostics()` pair for range characterization. It reads output torque
(0x003), measured Q phase current (0x004), input voltage (0x00d), controller
board temperature (0x00e), and motor temperature (0x00a), alongside the existing
mode, output velocity, and fault. The diagnostic parser requires finite values
for core mode/speed/fault; each diagnostic has its own validity bit, so a
missing, nonfinite, or unsupported diagnostic does not invalidate control
feedback. Motor temperature is unavailable when the device returns NaN or a
read error, as the manufacturer says it is valid only with an attached and
configured NTC. It does not confuse measured Q current (0x004) with commanded
Q current (0x01c). The existing single `MotorPoller` owns the reply FIFO and
now requests the expanded profile, avoiding a competing CAN reader. Its
`FeedbackBank` carries the per-wheel values and masks into the observation
snapshot.

The query/decoder and shared-poller integration are host-tested. Firmware TMTC
now publishes `MOTOR_DIAGNOSTICS` with per-wheel validity masks, and the Ground
Station validates and displays the available values. A live Cube screenshot
currently proves USB IMU/MAG/camera telemetry, but does not show this diagnostic
message; the expanded query has not yet been verified against a physical
moteus. The motor-check and stabilization output adapters retain their existing
narrow status query. Keep physical actuation disabled until the active Cube
image, CAN topology and node mapping are established.

The torque encoder emits Position mode 10 with position/stop-position NaN sentinels,
zero velocity, explicit feedforward/output-shaft torque, zero Kp/Kd/integral-limit
scales, a positive finite maximum torque and watchdog of at most one second.
NaN here is a protocol command sentinel, never a sensor measurement. The float
torque cap is rounded conservatively; out-of-limit/nonfinite demands are rejected.
Torque is **at the moteus output shaft**, so wheel sign/ratio conversion and device
torque calibration must be established before applying a C3 wheel request. The
pure encoder does not authorize transmission. C6 still refuses Hardware arming.

Stop writes Mode=0, which also clears device faults under the manufacturer
protocol; it is not an emergency power cut. Watchdog expiry enters moteus Timeout
mode: its physical behavior depends on device configuration, not this encoder.
No automatic motor calibration, configuration writes or physical retries occur.

## Feedback validity and integration

Feedback configuration defaults to missing IDs/scales/timeout and cannot produce
a valid sample. Each (bus, node) pair must be unique; node IDs are in 1..127
and distinct from the host ID. The default is all wheels on bus 0.
Each signed radians-per-output-turn scale must be finite/nonzero. The owner marks
a query outstanding only after successful send, then delivers received frames.
One query per wheel is allowed. Unknown/unsolicited/late replies do not refresh
feedback. Timeout requires stopping and explicitly resetting the bank before a
new transaction cycle; no automatic retry loop masks a communication failure.

Until all three replies exist, feedback is Unavailable and fault status unknown.
The aggregate timestamp is the **oldest host receive instant**, domain Monotonic,
source Hardware, configured epoch. A stale/future channel makes it Invalid and
faults unknown. Nonzero fault or a mode outside stopped/position marks that wheel
in the fault mask. Invalid readings never become valid zero speed.

There is no on-wire transaction ID or device capture timestamp in this query
profile. Receive timestamps do not prove simultaneous capture or distinguish a
delayed old reply arriving in a newer query window. Timeout/drain/reinitialization
policy and bench evidence must address that limitation before operational use.
All calls are serialized; no task/thread safety is claimed. Partial transmission
to three nodes is not atomic; C8 must handle failures and actual watchdog behavior.

The portable read-only poller accepts up to three distinct bus owners, so
identical node IDs on separate buses are not confused. The supplied physical
design has one MCP2518FD bus shared by its moteus controllers; configure one
bus unless an updated hardware drawing supersedes that baseline.

## Reproduction and evidence

The root [host recipe](BUILDING.md) builds the component and registers
`control.motor_transport`, bringing the GCC/Clang/Python suite to 66 CTest entries.
It checks independent golden protocol bytes, little-endian SPI register transfers,
query/stop/torque limits and padding, reply truncation/nonfinite/wrong-node cases,
all-wheel availability, signed units, oldest timestamp, stale data, fault bits,
reset and SPI initialization failure. These injected tests do not emulate a
complete MCP2518FD or prove positive physical FIFO operation.

The `control.motor_check` host test additionally exercises the guarded output
adapter: unverified profiles issue no frames; a configured 10% request encodes
10% of the declared Q-current ceiling (amperes) with a 100 ms controller
watchdog refreshed during each one-second slot. Every slot sends Mode=0, sends
a moteus status query, and requires a correlated reply with Mode=0 and Fault=0
within 100 ms before advancing. Missing, malformed, non-stopped or faulted
readback fails the run; abort/fault still attempts Mode=0 on all wheels. The
test also runs three complete sequential checks against a synthetic one-bus
map (test node IDs 1, 2, 3 all on bus 0), verifies X/Y/Z order, and exercises
missing/stopped/faulted replies. It uses a fake CAN sender/receiver and does not
identify the installed cube's node IDs or verify physical motor motion.

The stop-confirmation code is not physical evidence. Do not set
`stop_behavior_verified` for the C8 profile from fake-CAN tests or legacy
evidence; verify that a live C8 moteus reply is received and correctly reports
Mode=0/Fault=0 on the supplied shared bus before enabling the motor profile.

To compile the ESP-IDF adapters with a **fresh** output directory, use BUILDING's
target recipe and append `-DADCS_COMPILE_MOTOR_TRANSPORT=ON` to idf.py's CMake
arguments, alongside `-DIDF_TARGET=esp32s3`. Default builds remain minimal Standby.
Inspect compile_commands.json for moteus.cpp, mcp_bus.cpp, esp_spi.cpp and
MCP251XFD.c, each once. This optional selection does not run their initialization.

## Physical acceptance still required

Latest connected-board evidence (2026-11-27): USB sensor and image streaming
works; the recorder reports 13.40–13.43 V on the configured battery divider,
which the user confirms, and the connected pack is 6S. User measured MCP VDD at
3.3 V relative to GND. The recorder's raw MCP SPI probe returned
`DEVID=0x00`, `OSC=0x00000000`, and `CiCON=0x00000000` at both 1 MHz and 100
kHz. `DEVID=0` is the documented MCP2518FD value and is not an SPI presence
test. The observed all-zero OSC/CiCON values do not match the documented
power-on defaults (OSC CLKODIV resets to `11`; CiCON has reset-set mode and
configuration bits). A successful library return code therefore does not
prove that the received register data is valid. The cause remains unresolved;
this does not prove absent hardware or broken wiring. C8 motor output remains
disabled until a follow-up performs a controlled SPI read/write/restore test
and verifies MCP clock/reset state.
This does not invalidate
the seven earlier physical checks documented in
[`MOTOR_CHECK_LOG_2026-11-27.md`](../integration/MOTOR_CHECK_LOG_2026-11-27.md):
those used the recovered legacy firmware's three separate Wi-Fi CAN bridges,
not the C8 one-MCP profile. At 13.4 V total a 6S pack averages about 2.23 V/cell;
check individual cells and pack state against its spec before any further motor
test. The recovered firmware contains a diagnostic
string identifying a TCAN3413 and recommending checks for VCC/V_IO, STB low,
and CAN-H/CAN-L after MCP loopback; these pins have not been physically
verified.

Before motor operation: identify MCU/module revision, oscillator, transceiver,
termination, power/ground and wiring; establish unique servo IDs and actual firmware.
Verify read-only queries first. Turn each wheel manually to verify direction,
relative-speed scale and node order. Confirm motor/encoder/torque calibration,
mechanical ratio, conservative measured current/torque/speed limits, stop and
watchdog/Timeout behavior. Only then define physical activation permission and
perform agreed bounded bench tests. Record actual bus/timing traces and results.

Software preparation is not hardware completion, PIL/HIL, measured motor response
or a completed C7 demonstration. C8-C10 are not implemented by this delivery.
