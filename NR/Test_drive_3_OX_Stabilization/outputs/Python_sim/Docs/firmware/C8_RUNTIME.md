# C8 software preparation: observational runtime over USB and Wi-Fi

28 November 2026. This delivers host-tested transport and an ESP-IDF 6.1.1
ESP32-S3 cross-build; **C8 board execution, timing acceptance, GS GUI
interoperation and PIL remain open**. C7 physical acceptance also remains open.

## Scope

The optional `adcs_runtime` component joins C2 to actual BSD sockets and USB
Serial/JTAG, and provides serialized observation of S2/S3/S4 and C7 using
canonical S1 types. adcs_core is unchanged. Default builds remain Standby with
no network/device initialization; `-DADCS_ENABLE_RUNTIME=ON` explicitly selects
the C8 observational profile.

GET_STATUS and GET_CAPABILITIES are accepted. MOTOR_CHECK_START/ABORT and
MOTOR_CHECK_STATUS are supported by the portable C2 session and both C8 USB and
Wi-Fi/TCP sessions when the same verified `MotorCheckHandler` is injected. The default local
profile has no reviewed CAN configuration, so it injects no handler and
advertises no motor-check command. ARM/mode/reference/configuration commands do not
invoke C6 actions. C6 Hardware arming stays denied. A separately armed device's
state is not changed or guaranteed. Continuous physical C4/C5/C6 actuation still
requires verified kit parameters and a reviewed physical timing/stop policy.
This observer does not reinterpret C6's discrete `[now,now+dt)` contract or
disguise real jitter as exact control periods. C8 includes camera capture and a
bounded JPEG telemetry path, but no C9 visual tracking controller or C10 visual-
inertial estimator is integrated.

## Transport and tasks

- Wi-Fi station/DHCP IPv4, configurable DHCP hostname, TCP server (default 5000),
  one active GS client. GS reconnect is manual. Station association retries at
  most three times, 15 s apart, after startup/loss; reboot after exhaustion.
  Disconnect/IP-loss closes sockets; a new IP generation recreates the listener.
  Sender sequence survives connections for the process lifetime, not reboot.
- `SocketServer` shares source on Windows/POSIX/ESP-IDF lwIP. Nonblocking sockets;
  one poll accepts/rejects at most one peer, reads <=256 and sends <=1025 bytes.
  Partial sends retain the exact suffix. No task waits for a peer to drain data.
- `Connection` owns the C2 session and an 8192-byte queue, pausing reads above
  half occupancy. Partial input and outstanding output have absolute 2 s deadlines.
  Trickle input/partial sends do not renew them; an empty queue starts a new output
  deadline. A continuously nonempty backlog can therefore time out despite progress.
- Protocol failure stops dispatch, drains valid prefix output within its deadline,
  then closes. EOF/half-close drains responses too. Network/reset cannot guarantee
  delivery. Sequence is reserved on enqueue; gaps after loss are possible, automatic
  replay is not. No new input is dispatched while closing.
- C2 publication is offered every 100 ms only with an empty queue. Original S1
  metadata are retained; C2 omits stale/unavailable attitude and full 3D without
  usable same-source wheels. New hardware IMU/MAG samples are published once as
  `IMU_DATA`/`MAG_DATA` for raw Ground Station plots and face calibration. Missing
  samples never become valid zeros. C8 source has an OV5640 camera capture
  producer and a bounded JPEG chunk publisher; the live Ground Station has now
  rendered camera frames over USB and Wi-Fi, although the exact deployed image
  identity still needs readback.
- Observation task: priority 5, 8192-byte stack, 1 ms opportunity; network task:
  priority 3, 16384-byte stack, 10 ms opportunity. These are settings, not measured
  rates/deadlines. S4 data-ready flags determine new samples. Estimation uses actual
  stamped intervals. Synchronous I2C/SPI can exceed periods; bench measurement is required.
- USB TMTC task: USB Serial/JTAG with 4096-byte driver RX/TX queues, priority 3,
  8192-byte stack and 1 ms opportunity. It owns an independent `Connection`, so
  USB and Wi-Fi sessions have separate framing, sender sequences and output
  queues. It uses nonblocking byte reads/writes; Windows host enumeration is not
  proof that this firmware is running or that telemetry is arriving.
- Both transports share the same guarded motor-check runtime. The network task
  advances the watchdog sequencer independently of USB attachment, so TCP-only
  and USB-only sessions do not depend on the other transport's task for progress.
  If either session disconnects during a check, its link-loss callback requests
  an abort/stop; one active check is serialized across both links.
- A mutex protects only coherent snapshot/stat copies, never device I/O, sockets,
  JSON or logs. Failed nonblocking acquisition of the mutex keeps the prior coherent
  snapshot; skipped observation copies are counted. Network loss does not reset
  producers. C2 has a single owner, separate from the producer task.

`Periodic` skips missed opportunities rather than issuing catch-up bursts. It
records real maximum lateness/work duration, missed releases, overruns and clock
faults. Backward/overflowed clocks latch a fault; recreate the runtime to recover.
Five-second serial diagnostics report timing and task stack high-water marks.
Network work duration excludes subsequent logging, which can affect later lateness.
Sample timestamps never become send time; diagnostics are not hidden in the ICD.

## Producers and local profile

Default profile initializes neither I2C nor SPI. Copy
[board_profile.example.hpp](../../Cube_Firmware/runtime/board_profile.example.hpp) to an
ignored `chat_outputs/.../board_profile.local.hpp` and pass its absolute path via
`ADCS_RUNTIME_PROFILE_HEADER`. It defines `adcs_runtime::make_board_profile()`.
Both read flags remain false in the example. Populate fields from accepted kit
evidence; no simulation calibration, oscillator, IDs or signs are substituted.

Sensing needs a Hardware/Monotonic/epoch-0 S2/S3 configuration, an explicit
sensor model/address and I2C speed. Startup initializes the selected MPU-6050 or
MPU-6500-compatible driver and LIS3MDL independently, with a 10 ms I2C
transaction timeout. A failed sensor does not suppress the other sensor's raw
telemetry. Raw readings enter S2 acquisition; calibrated attitude remains
unavailable until valid sensor calibration/mounting is provided. NotReady is
not a new measurement. The C8 camera capture task starts independently of the
I2C/SPI profile when PSRAM allocation and OV5640 initialization succeed. The
current sensor-only local profile selects MPU6500 at address 0x69 and LIS3MDL;
that profile is a commissioning candidate, not physical camera/sensor
acceptance. Camera capture is currently scheduled every 500 ms (nominal 2 Hz),
and black-point detection runs in the Ground Station, not this firmware.

Motor reading needs real unique (bus, node) addresses, signed shaft-to-wheel scales, period,
deadline, SPI speed and MCP oscillator. `MotorPoller` drains RX and requires a
quiet reply-deadline interval before its first query. A poll reads <=8 frames per configured bus and
a cycle sends <=3 queries. Partial send/Busy, bus error/overflow, malformed expected
reply, missing reply or clock regression latches a fault and invalidates feedback.
No blind retry masks a partial three-node send. Explicit reset requires a greater
epoch and restarts drainage; onboard has no remote reset, so reinitialize/reboot.

Portable testing and the ESP adapter support up to three MCP2518FD devices on
one SPI2 owner, with separate bus contexts and explicit per-wheel bus indices.
`profile.spi.cs` remains bus 0; buses 1 and 2 use `additional_can_cs` and
`can_bus_count`. The runtime fails closed if a requested controller cannot be
registered or initialized. This source support does not identify or authorize
the kit's physical controllers without a reviewed local profile.

The conditional USB motor-check output now matches the recovered original
firmware's tested moteus command format: current mode 9, Q-current command,
D-current zero, explicit node and bus, and a 100 ms controller watchdog. The
sequencer refreshes every 50 ms during each one-second wheel slot, stops the
active wheel before moving to the next, and requests all-wheel stop on abort,
disconnect, late refresh, or output error. The Moteus adapter accepts a
profile ceiling up to 50% only when each motor's documented continuous
Q-current rating and a per-motor safe current ceiling are provided. It maps the
requested percentage to that percentage of each rating and rejects requests
above the configured safe current. The configured safe ceiling itself must be
no more than 50% of each rating. This is a current/torque command proxy, not a
measurement of mechanical motor power; moteus controller ratings are not motor
ratings. All four review flags and all profile values still default false or
zero. The current profile has not
identified which MCP devices/CS pins belong to this board or recovered a
verified oscillator/timing configuration, so USB actuation remains disabled.
The C7 lack of an on-wire transaction ID remains: draining reduces queued-old data
but cannot prove that a late reply belongs to the current query window.

## Reproduce

Use [BUILDING](BUILDING.md)'s host recipe with a fresh output root in chat_outputs.
GCC/Clang + Python currently registers 80 CTest entries, with no new external dependency.
`control.runtime` tests transport bounds/deadlines/partial sends, real S3-to-C2
observation and injected CAN failures. `control.runtime_tcp` launches the C++
loopback endpoint and uses the common Python ICD codec over real sockets: fragments,
concatenation, negative ACK, single-peer rejection, prefix drain, malformed/oversize/
wrong-direction input, timeout, sender continuity, partial-state reset and half-close.
It closes peers and terminates its own endpoint in `finally`. The endpoint has no
producers; this is host TCP evidence, not board, Wi-Fi, GS GUI or PIL evidence.

From the repository root in an activated ESP-IDF 6.1 environment, use a local
sensor-only profile (no CAN/motor output configured) to reproduce the current
C8 commissioning candidate:

```bash
export IDF_TOOLS_PATH="$PWD/chat_outputs/toolchains/esp-tools"
source chat_outputs/toolchains/esp-idf-v6.1.1/export.sh
idf.py -C Cube_Firmware -B "$PWD/chat_outputs/c8-runtime-verified-rebuild" \
  -DIDF_TARGET=esp32s3 \
  "-DSDKCONFIG=$PWD/chat_outputs/c8-dual-link-verified-sdkconfig" \
  -DADCS_ENABLE_RUNTIME=ON \
  "-DADCS_RUNTIME_PROFILE_HEADER=$PWD/chat_outputs/board_profile_cube_sensor_capture.hpp" \
  build
```

The local `board_profile_cube_sensor_capture.hpp` enables raw IMU/MAG
acquisition and leaves all motor/CAN profile values at their fail-closed
defaults. When the build-time SSID is empty, firmware attempts to load a station
profile from the ESP-IDF Wi-Fi NVS namespace; compatibility with the Cube's
existing legacy profile has not been verified. Keep the generated sdkconfig and
binary in ignored `chat_outputs` storage. This image has not been flashed or
accepted on hardware.

For the generic runtime build, from the repository root in an activated ESP-IDF 6.1 environment:

```powershell
$Build = Join-Path (Get-Location) 'chat_outputs/desenvolvimento_Cube_Firmware/C8/reproduction/build'
idf.py -C Cube_Firmware -B $Build -DIDF_TARGET=esp32s3 "-DSDKCONFIG=$Build/sdkconfig" -DADCS_ENABLE_RUNTIME=ON build
```

Use a new directory: authored C8 defaults set `CONFIG_FREERTOS_HZ=1000`; a stale
100 Hz sdkconfig is rejected. For the local profile also supply
`-DADCS_RUNTIME_PROFILE_HEADER=<absolute ignored header path>`. Inspect
compile_commands.json for all five runtime sources, C7 and Sensing adapters.
Default/minimal Standby should exclude these optional components. No flash action
is included in this software-only procedure.

With the same build path/arguments, use `menuconfig` for C8 SSID/password, hostname
and TCP port. Empty/invalid credentials disable association while observations
continue. Initial profile requires WPA2-or-stronger with an 8–63-byte passphrase.
Credentials live in ignored sdkconfig/generated headers/binaries: keep them under
chat_outputs and do not share them. Driver Wi-Fi storage is RAM; no automatic NVS
erase occurs. This is the local laboratory unauthenticated GET_STATUS endpoint,
without internet dependency. GS uses the DHCP address in ESP-NETIF's normal log;
the hostname is not an mDNS advertisement or guarantee of name resolution.

Primary API references: [ESP-IDF 6.1 BSD sockets](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s3/api-guides/lwip.html)
and [Wi-Fi station APIs](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32s3/api-reference/network/esp_wifi.html).

The 27 November IDF 6.1.1 runtime build with conditional motor transport and USB
TMTC is `chat_outputs/idf6.1-runtime-build/cube_adcs.bin` (0x83600 bytes); the
selected 1 MiB app partition leaves 0x7ca00 bytes. This build was not flashed. Verify the
physical board flash size/partition policy and inspect credentials/profile
settings before any later image is considered for flashing.

## Acceptance still open

### Local attitude stabilization control seam (2026-11-28)

`adcs/local_attitude_stabilizer.hpp` now composes the existing face-to-world
target math, the active named `PidConfiguration` mapping, and `control_attitude`
into a Cube-owned deterministic tick coordinator. START validates calibration,
fresh hardware attitude, fresh fault-aware wheel feedback, active preset name,
and a separately verified actuator profile. It holds the requested quaternion,
emits only a guarded `WheelTorqueRequest`, and reports `STABILIZED` only after
configured attitude/rate bounds persist for the configured dwell. Stale feedback,
bad timing and STOP signal an explicit all-wheel stop to the owner. The helper
performs no bus writes and has no permissive physical defaults.

The runtime now also contains `MoteusStabilizationOutput`, a reusable physical
adapter. It uses an explicit wheel-to-(bus,node) map, validates hardware
provenance/freshness/epoch, enforces per-wheel hard torque bounds, and sends
moteus mode-10 commands with a controller watchdog no longer than 100 ms.
Before it reports a successful all-wheel stop, it sends mode 0 and requires a
correlated status response from every wheel showing mode 0 and fault 0. A
partial torque send triggers best-effort all-wheel stop. The hard torque bound
must be no more than half the configured rated maximum; the runtime also
requires the controller's own per-wheel limits and feedback map to match this
adapter profile. All verification flags and numeric limits default invalid.

The native `control.local_attitude_stabilizer` test covers profile/calibration
refusal, face-axis target construction, preset-to-controller mapping, guarded
requests, settle dwell, stale-data stop, STOP status and attempts to replace an
active run. `esp_runtime.cpp` constructs the portable runtime and passes its
handler to both USB `Connection` and Wi-Fi `SocketServer`; the shared network
owner polls it at 100 Hz. The runtime requires a device-applied calibration,
fresh hardware attitude and motor feedback, an active stored preset, a verified
torque writer and verified all-wheel stop behavior. Link loss requests stop.
The generic Moteus adapter is now available through `BoardProfile` and is
enabled only when its separately verified profile is complete. No accepted
board profile currently supplies the MCP/CAN timing, shared-bus node mapping,
wheel direction/scale, motor-rated torque limits or physical stop evidence.
The adapter and test fixtures therefore do not prove a running Cube's actuator
behavior; the default build still advertises no stabilization command and
cannot issue a motor write. Keep physical output disabled until the hardware
profile is measured and reviewed. Native USB and TCP command forwarding tests
exercise the shared handlers, but deployment/readback tests are still pending.

After kit/C7 acceptance, record boot/version, association/loss/recovery, GS-to-board
GET_STATUS/ACK/status ordering, fragmentation/errors/reconnect, sequences and
sensor provenance. Measure lateness, work/transfer latency, queues, stack/heap,
sample ages and query deadlines under load. Confirm no unintended motor writes.
Agree the processor-in-loop plant/time mapping and perform that separate experiment
before claiming PIL or active onboard control. C9/C10 remain separate deliveries.
