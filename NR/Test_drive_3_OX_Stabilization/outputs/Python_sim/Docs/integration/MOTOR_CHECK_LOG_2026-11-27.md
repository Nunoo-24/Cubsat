# Cube motor-check log — 2026-11-27

## Path and command

The Cube was booted into its preserved original `cubo` firmware (ESP-IDF 6.1,
build `9a1c297-dirty`) by restoring the saved OTA boot metadata. The original
firmware exposed its three CAN bridges at X=`192.168.137.136:5560`,
Y=`:5561`, and Z=`:5562`; its live startup mapping identifies node 1 on each
of CAN0/CAN1/CAN2. Before each run, read-only moteus queries reported all
controllers stopped, no faults, 22.5–23.0 V input, and 21–24 °C board
temperature.

Each one-second pulse requested moteus current mode (mode 9), Q phase current
1.2 A, D phase current 0 A, and a 100 ms command watchdog. The host refreshed
the command about every 50 ms, then sent mode 0 twice and queried the
controller. Every completed motor slot returned to mode 0 with fault 0.
Sequence 4 used a 0.5 second stopped interval. Sequence 5 used 2 seconds with
all motors stopped between X, Y, and Z. Sequences 6 and 7 had no planned dwell
between motors (only stop and status verification).

The controller's 1.2 A request is a low current setpoint; it is **not** a
verified “10% power” value. First-run measured Q current was 0.99–1.57 A,
showing that measured current does not exactly equal the request. No level
increase was made. Direct visual wheel identity/order still requires the
operator's observation.

## Completed sequences

| Sequence | Axis | Pulse | Refreshes | Mode during | Measured Q current | Bus voltage | Board temp | Post mode / fault |
|---:|:---:|---:|---:|---:|---:|---:|---:|:---:|
| 1 | X | 1.013 s | 20 | 9 | 1.490 A | 22.5 V | 22 °C | 0 / 0 |
| 1 | Y | 1.005 s | 20 | 9 | 1.310 A | 22.5 V | 24 °C | 0 / 0 |
| 1 | Z | 1.007 s | 20 | 9 | 1.455 A | 23.0 V | 22 °C | 0 / 0 |
| 2 | X | 1.002 s | 20 | 9 | 1.566 A | 23.0 V | 22 °C | 0 / 0 |
| 2 | Y | 1.001 s | 20 | 9 | 0.989 A | 22.5 V | 22 °C | 0 / 0 |
| 2 | Z | 1.011 s | 20 | 9 | not captured | 23.0 V | 22 °C | 0 / 0 |
| 3 | X | 1.005 s | 20 | 9 | not captured | 23.0 V | 21 °C | 0 / 0 |
| 3 | Y | 1.003 s | 20 | 9 | not captured | 22.5 V | 22 °C | 0 / 0 |
| 3 | Z | 1.045 s | 21 | 9 | not captured | 23.0 V | 22 °C | 0 / 0 |
| 4 (operator repeat) | X | 1.005 s | 20 | 9 | not captured | 22.5 V | 22 °C | 0 / 0 |
| 4 (operator repeat) | Y | 1.009 s | 20 | 9 | not captured | 22.5 V | 21 °C | 0 / 0 |
| 4 (operator repeat) | Z | 1.003 s | 20 | 9 | not captured | 23.0 V | 22 °C | 0 / 0 |
| 5 (2 s gap) | X | 1.000 s | 20 | 9 | not captured | 22.5 V | 22 °C | 0 / 0 |
| 5 (2 s gap) | Y | 1.045 s | 21 | 9 | not captured | 22.5 V | 22 °C | 0 / 0 |
| 5 (2 s gap) | Z | 1.007 s | 20 | 9 | not captured | 23.0 V | 22 °C | 0 / 0 |
| 6 (no planned gap) | X | 1.000 s | 20 | 9 | not captured | 22.5 V | 22 °C | 0 / 0 |
| 6 (no planned gap) | Y | 1.000 s | 20 | 9 | not captured | 22.5 V | 22 °C | 0 / 0 |
| 6 (no planned gap) | Z | 1.009 s | 20 | 9 | not captured | 23.0 V | 21 °C | 0 / 0 |
| 7 (no planned gap) | X | 1.009 s | 20 | 9 | not captured | 22.5 V | 22 °C | 0 / 0 |
| 7 (no planned gap) | Y | 1.026 s | 20 | 9 | not captured | 22.5 V | 22 °C | 0 / 0 |
| 7 (no planned gap) | Z | 1.002 s | 20 | 9 | not captured | 23.0 V | 22 °C | 0 / 0 |

Sequence 4 had 0.5 s stopped intervals; sequence 5 had 2 s intervals; sequences
6 and 7 had no programmed dwell between motors (only stop and status
verification). The operator confirmed visible motor motion and identified the
physical order as **X → Y → Z**, matching the commanded bridge order. Sequence
7 repeated that axis order at the same 1.2 A request. All three sequence-7
preflight statuses were mode 0, fault 0, 22.5–23.0 V, and 21–22 °C. All three
one-second pulses completed, and every post-stop query returned mode 0/fault 0.
No current measurement was captured for sequence 7. The raw int16 position
value was `32767` at both preflight and post-stop, a sentinel rather than usable
position evidence. All controllers passed mode, voltage, temperature, and
fault checks. During sequence 2, a host parser
mismatch rejected Z's status reply before the Z command; X and Y had already
completed, and Z was then run successfully with a corrected parser. During
sequence 4, a stale status reply rejected the X preflight before any motor
command; the parser was fixed, preflight repeated, and all three motors then
completed. No controller fault or failed stop was observed in the completed
sequences.

## Limits and follow-up

These runs used the recovered firmware's Wi-Fi TCP/CAN bridge, not a USB motor
command endpoint. The Ground Station USB Serial TMTC command path and C8
conditional motor-check handler, current-mode adapter, three-bus routing, and
watchdog refresh logic now exist in source. The default C8 board profile is
still unverified and advertises no motor-check capability; no USB physical
motor command has been sent or accepted. Seven complete checks were exercised
through the original firmware only.

The output-mode/readback evidence shows that each assigned CAN bus entered
current mode and was returned to stopped mode. The operator identified the
visible physical order as X → Y → Z. No PID calibration or stabilization test
was part of these open-loop pulses.

## IMU and magnetometer visibility during motor tests

During sequences 6 and 7, passive USB capture received no `IMU`, `MAG`, `BATT`,
or `IMAGE` records from the active original firmware. The post-sequence HTTP
`/log` contained stationary gyroscope-bias diagnostics only (latest about
+0.89, +0.93, -1.14 deg/s), not live accelerometer/gyro samples, and no
magnetometer samples. Windows also reported no serial ports in this session.
Those bias lines are periodic baseline diagnostics, not pulse-synchronous
measurements, so no IMU/magnetometer motion correlation is claimed. Live sensor
correlation requires the USB recorder or a new sensor telemetry path to run
alongside this motor-control firmware.

The CAN frame uses the moteus register protocol: mode 9, register 0x1c Q
current, register 0x1d D current, and register 0x27 watchdog; stop writes mode
0. See the primary [moteus CAN protocol](https://mjbots.github.io/moteus/protocol/can/)
and [register reference](https://mjbots.github.io/moteus/protocol/registers/).
