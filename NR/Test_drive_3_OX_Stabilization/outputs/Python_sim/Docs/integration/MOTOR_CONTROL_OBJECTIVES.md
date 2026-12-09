# Motor control — current objectives

This short file preserves the historical link but defers current status to the
canonical [handoff](../../HANDOFF.md) and
[Kanban](COMMISSIONING_KANBAN.md). The detailed timestamped implementation
record remains in [`USB_MOTOR_CHECK_PROGRESS.md`](USB_MOTOR_CHECK_PROGRESS.md);
the colleague's separate Wi-Fi demo evidence is in
[`RECOVERED_WIFI_MOTOR_FIRMWARE.md`](RECOVERED_WIFI_MOTOR_FIRMWARE.md).

## Current state

- The project Ground Station exposes manual signed-RPM controls and separate
  target/measured plots for Wheel X, Y, and Z over Wi-Fi/TCP TMTC.
- The Cube firmware has a one-wheel-at-a-time path, measured speed feedback,
  command lease/watchdog, and output/fault/battery/feedback checks.
- The operator reported seeing all three physical wheels move. The third wheel
  had a current-threshold block; exact cause and complete test evidence remain
  open. Do not mark the third-axis test as an uninterrupted pass.
- Z's telemetry has had more timeouts/errors than X/Y. Keep this as an
  improvement item; don't falsify stale readings.
- No attitude stabilization acceptance is implied by manual wheel movement.

## Work sequence

1. Establish the exact third-wheel current-threshold reason from the event log,
   telemetry, local board profile and controller readback. Keep the existing
   interlock until its source and meaning are understood.
2. Measure and improve per-axis CAN freshness, especially Z, while retaining
   stable X/Y updates and independent measured/target traces.
3. Make the physical board profile reproducible without publishing credentials.
4. Run software tests and a reviewed ESP-IDF 6.1.x build; record image hashes.
5. Continue supervised physical commissioning only when the Cube is awake,
   the operator is present, fresh feedback and battery are acceptable, and the
   wheel area is clear. No stabilization test belongs in this sequence.

## Values that remain provisional

The 12 V motor-phase limit, 5 A basis, 2.5 A tripwire, and 0.05 N·m velocity
torque cap were guesses and were withdrawn as verified requirements. The
±3,000 RPM project request bound is not a verified moteus hardware speed clamp.
The 3.8/3.5 V-per-cell-equivalent battery warning/critical thresholds are pack
averages for a 6S pack, not individual-cell measurements. See HANDOFF for the
exact current handling and non-sleep/recovery requirement.
