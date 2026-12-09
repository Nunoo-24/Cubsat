# Battery sensing and low-voltage behavior

## Current policy

The operator-requested thresholds apply to a 6S pack and use pack voltage to
estimate average voltage per cell. The ADC does **not** read individual cells.

| State | Pack threshold | Code behavior |
|---|---:|---|
| Warning | 22.8 V (3.8 V average/cell), inclusive | Must remain at/below threshold for 1 s of fresh accepted samples. Ground Station receives warning; Cube requests its local SOS. Warning alone does not inhibit motors. Clear after 3 s of fresh samples at/above 23.4 V. |
| Critical | 21.0 V (3.5 V average/cell), inclusive | A fresh accepted sample requests stop on enabled output paths and inhibits new motor commands. Clear only after fresh continuous samples stay above 21.0 V for 1 s and output stop has completed. |

At 10 Hz battery acquisition, invalid, out-of-order, or widely spaced samples
break the continuous warning/critical dwell. The Ground Station displays an
average-cell equivalent, never individual cell values. The physical low-voltage
transition has not been tested by discharging the pack; do not discharge it for
testing.

## Recovery requirement

The Cube remains awake and continues telemetry during warning and critical
inhibit. **Do not add ESP deep sleep, light sleep, deliberate restart, or a
battery-triggered reboot.** Critical is an actuator-inhibit state, not an
electrical power cut. The ESP remains available for diagnosis and recovery.

The buzzer implementation was tested separately: the operator heard an SOS
from this project's firmware on the assembled Cube using GPIO44. That verifies
the buzzer-output path, not the normal ADC threshold transition. The supplied
board drawing labels GPIO2; keep this board-documentation discrepancy visible
until resolved. Do not copy GPIO44 to another Cube revision without verifying
its hardware.

## Measurement and calibration

- ADC input: GPIO1 / D0. The pack divider and the board-specific one-point gain
  are set in a local hardware profile. The latest local profile used gain
  `1.8459822`, derived from a full-pack reference of 25.20 V and an ADC-pin
  reading of about 1570.5 mV.
- That is a one-point calibration, not proof of accuracy across the discharge
  curve. Compare with a multimeter at a second safe pack voltage before
  claiming multi-point calibration.
- Filtering uses accepted readings, median-of-three, and a first-order low-pass
  configured in `adcs::BatteryConfig`. The profile's configured sample count and
  acquisition cadence must match the hardware build.
- A zero/disconnected or out-of-range ADC reading is invalid; it does not
  fabricate a 0 V battery value.

## Source ownership

| Code | Responsibility |
|---|---|
| `components/adcs_core/include/adcs/battery_monitor.hpp` | Pack conversion, sample validity/filtering, warning/critical state machines and constants. |
| `components/sensing_drivers/battery/` | ESP-IDF ADC adapter. |
| `components/adcs_runtime/src/features/sensing/observation.cpp` | Update battery state and publish battery/warning/critical telemetry. |
| `components/adcs_runtime/src/esp_runtime.cpp` | Dispatch local SOS and retry output-stop requests while keeping runtime alive. |
| `components/adcs_runtime/src/features/battery/low_battery_buzzer.cpp` | Nonblocking Cube-local SOS task. |
| `Ground_Station/ground_station/features/sensors/battery_monitor.py` | Validate telemetry, wait for the warning dwell and display warning/critical UI. |

## Important distinctions

- The warning is not the critical inhibit. A 3.8 V/cell-equivalent warning
  leaves motor controls available while the pack is above the critical
  threshold.
- Critical inhibition stops configured outputs but does not shut off Cube
  power, sleep the MCU, or intentionally reboot.
- Battery current, motor-bus voltage, and each individual cell are not inferred
  from the pack ADC reading.
- A popup or buzzer test alone does not prove the full battery measurement
  chain. Verify with a safe meter reference and source-level/software tests.

## Verification state

Host tests cover battery conversion, validity, warning timing, critical
inhibit/recovery, and Ground Station popup/command-gating behavior. The SOS
sound was heard on the assembled Cube using a test-only request. No physical
low-voltage transition or battery discharge test has been performed. The Cube
was not flashed for this documentation review.
