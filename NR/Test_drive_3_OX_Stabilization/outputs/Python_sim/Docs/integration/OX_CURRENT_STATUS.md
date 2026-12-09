# +OX stabilization snapshot: profile and current status

Updated 2026-12-09. This file records the state of the isolated progress copy
and distinguishes a successful compile from a tested hardware image.

## Build artifact

- Target: ESP32-S3; toolchain: ESP-IDF 6.1.1.
- Selected board profile: `Cube_Firmware/runtime/board_profile_cube_ox.hpp`.
- Selected build settings: `Cube_Firmware/sdkconfig.ox.defaults` (SHA-256
  `281e1e81b4ed958a956f89dd118e66c65ef2acb13b8ff7dacb721a5f80447263`).
- Application image: attached as the `.bin` asset to this snapshot's GitHub
  release; local build directories are excluded from the archive.
- Application size: 1,207,408 bytes; SHA-256
  `28564f7d013f3dc00bb74c53978bcdc6fb9577046c2340770dacc8c171ac9659`;
  factory app partition: 0x280000 bytes.
- This build is a candidate. It has not passed the live CAN/output checks
  below. It is not the image identified by the operator's latest capture.
- The build uses a private, ignored `sdkconfig` with empty Wi-Fi credential
  fields; the tracked `.defaults` file was checked for non-empty credential
  fields. The runtime reuses network settings in NVS. Do not publish private
  build outputs, captures, recovery images, or NVS data.

Rebuild with ESP-IDF 6.1.x activated:

```bash
idf.py -C Cube_Firmware \
  -B Cube_Firmware/build/ox-stabilization \
  -DIDF_TARGET=esp32s3 \
  -DSDKCONFIG="$PWD/Cube_Firmware/sdkconfig" \
  -DSDKCONFIG_DEFAULTS="$PWD/Cube_Firmware/sdkconfig.defaults;$PWD/Cube_Firmware/runtime/sdkconfig.defaults;$PWD/Cube_Firmware/sdkconfig.ox.defaults" \
  -DADCS_ENABLE_RUNTIME=ON \
  -DADCS_COMPILE_SENSING_DRIVERS=ON \
  -DADCS_COMPILE_MOTOR_TRANSPORT=ON \
  -DADCS_RUNTIME_PROFILE_HEADER="$PWD/Cube_Firmware/runtime/board_profile_cube_ox.hpp" \
  build
```

## Current Cube image and telemetry

The operator's latest 60.013 s capture is
`chat_outputs/ox-rpm-candidate/manual-feedback-latest.jsonl` (SHA-256
`eb3471b3e2a5514136c0ee54f50025cdb7fbf999a5f1a833e9e6cab15eb934a4`). Its
capabilities identify the manual-reference image: it advertises
`SET_WHEEL_RPM`, `STOP_WHEELS`, and ±3,000 RPM, but no stabilization START or
status commands. The saved matching app image hash is
`bccd4bf4c4279d857a525e49c003c75755b93fac7f669b9b9c77d3287db0ff7c`; the
latest telemetry capture itself does not report an app hash.

In that capture, X and Y each had 575/575 valid speed frames. X accepted 551
of 562 queries and Y 570 of 570. Z had 28/575 valid frames, accepted 6 of 115
queries, and timed out 109 times. This shows a substantial Z feedback problem;
the capture was read-only and did not measure motor response to commands.

The +OX candidate's earlier read-only captures had 0/90 valid wheel samples on
all three axes. CAN initialization reached ready mask 7, but each controller
then reached TX error-passive / TX FIFO error with no accepted replies. A
previous supervised +OX start faulted on `CAN_TX_FIFO_FULL`; stop transmission
also failed. These results identify a communication/output-path problem, not
a measured PID-performance failure. No one-minute characterization or
four-second acceptance run has passed.

The prior candidate sensor window measured approximately 200.1 IMU, 77.0
magnetometer, and 9.9 battery samples per second. Its observer loop reported
substantial overruns against the configured 1 ms period. Those rates belong
to that candidate capture; the latest manual-feedback capture is not an IMU
sampling test.

## Board profile

The profile source is tracked at
`Cube_Firmware/runtime/board_profile_cube_ox.hpp`. It configures hardware,
feature gates, wheel routing, and limits at build time. It contains no Wi-Fi
credentials; AP settings are reused from NVS.

| Profile setting | Current value | Evidence/status |
|---|---|---|
| Sensor input | I2C GPIO5/6 at 400 kHz; MPU-6500 at 0x69; LIS3MDL configured | IMU identity/address recorded from live probe; calibration is operator-confirmed |
| Battery input | ADC GPIO1; gain 1.8459822 | Gain comes from a single full-pack reference point, not multi-point calibration |
| SPI | SCK/MISO/MOSI GPIO7/8/9; CS GPIO2/3/4; 1 MHz, mode 3 | Pins/CS are recorded in the local hardware baseline; exact original motor-image SPI clock/mode are not recovered |
| MCP2518FD | Three buses; 40 MHz; nominal 1 Mbit/s, data 5 Mbit/s | Module 40 MHz jumper and transceiver-on positions were operator-confirmed; effective CAN timing of the reference app is not known |
| Moteus routing | Node 1 on buses 0/1/2; host 0 | Used by the reconstructed profile; reference X/Y replies work, but Z replies are intermittent |
| Wheel scale and mapping | 2π radians per output turn; X/Y/Z; ±3,000 RPM | Operator confirms virtual calibration and wheel mapping; profile signs/conversion have not been revalidated in a successful +OX run |
| Velocity command ceiling | 0.05 N·m; 50 turns/s² acceleration | 0.05 N·m is the operator-approved command ceiling; acceleration is a reconstructed setting |
| Feedback/stop settings | 100 ms poll period; 50 ms reply timeout; 500 ms freshness; profile stop bands/dwells/timeouts | Reconstructed software values; the candidate's failed CAN output/stop means behavior is not hardware-verified |
| Stabilization target | +X to +OX; 100 Hz local task; RPM-domain PID; ≤1° error and ≤2°/min for 2 s by 4 s | Agreed controller objective; not yet demonstrated on hardware |

This profile matches the earlier **reconstructed** all-axis manual-RPM profile
for its sensor, SPI, CAN, wheel-routing, and manual-output fields. It adds
stabilization settings. It is not proven to be the exact original profile used
to build the saved manual app.

## Immediate work

1. Compare the reference image and candidate CAN initialization, query frames,
   and effective controller settings; do not assume the reconstructed profile
   reproduces the reference image.
2. Restore sustained read-only feedback, especially on Z, and make the
   candidate's all-wheel RPM output and stop path communicate successfully.
3. Then perform supervised characterization and iterate the RPM PID from
   measured Cube attitude and wheel telemetry.

Before another energized trial, obtain the fresh physical stopped-state
confirmation required by the active commissioning objective. App-only flash
must preserve NVS/calibration, bootloader, partition table, and OTA data.
