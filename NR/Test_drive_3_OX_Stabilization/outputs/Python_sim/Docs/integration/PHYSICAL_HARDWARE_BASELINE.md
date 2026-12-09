# Physical hardware baseline — current, evidence-qualified

## Operator-confirmed diagnostic baseline — 2026-12-07

For this recovery, use the operator's stated hardware facts as authoritative:
MCP2518FD Click CAN interfaces use SPI SCK/MISO/MOSI on GPIO 7/8/9; the Cube
has three CAN buses (indices 0/1/2), with moteus node 1 on each; the configured
clock is 40 MHz and CAN timing is 1 Mbit/s nominal plus 5 Mbit/s data. The
driver supports SPI modes 0 and 3 up to its 8 MHz software ceiling. The
sensor-capture profile's mode-3/100-kHz setting is evidence for that separate
capture build, not a confirmed motor-build setting. The Click's JP clock
selection is JP1-JP2: Right = 40 MHz and Left = 20 MHz; factory setting is
Right. The separate JP4 selector controls the CAN transceiver: Right = ON and
Left = STBY. Thus every module must have JP4 in its ON position for CAN traffic
and JP1-JP2 set to match the firmware's oscillator setting. The current
firmware profile assumes 40 MHz for all three buses, so all three clock
selectors must be Right unless per-bus clock configuration is added.

Do not use the generic example's shared-bus drawing to override this baseline.
The operator now reports all three modules are JP1-JP2 Right (40 MHz) and JP4
Right (transceiver ON). No photographs have been added to the recovery bundle;
retain this as the operator's physical inspection report. The diagnostic will
test SPI mode 0 against the existing mode-3 result while holding the GPIO,
1-MHz SCK, 40-MHz clock, CAN rates, three-bus topology and node IDs fixed.
Moteus mode 0 (stopped) and
mode 10 (position control) are controller telemetry values, not SPI modes; the
read-only diagnostic will observe them only and will not issue a mode-10
command.

This file replaces earlier statements that mislabeled guessed motor limits as
user-confirmed. The [HANDOFF](../../HANDOFF.md) is the general current status;
this page records hardware facts and where confidence differs.

## Equipment

The course material and project history identify an XIAO ESP32-S3 Sense,
camera, MPU-family IMU, LIS3MDL magnetometer, three MJ5208 5208 Kv330 wheels,
three moteus r4.11 controllers, MCP2518FD Click CAN-FD adapters, and a 6S pack.
The professor's PDF has SKU/capacity discrepancies (1350/1400 mAh and camera
variants); inspect labels on the actual hardware before turning those BOM
entries into constraints. The assembly and wheel axes are user confirmed as
three X/Y/Z wheels.

## Current firmware/profile evidence

The active local all-axis profile used for the last manual-control image
records:

- SPI: GPIO7 SCK, GPIO8 MISO, GPIO9 MOSI; CS GPIO2, with extra CS GPIO3 and
  GPIO4. Three CAN buses are enabled in the local profile.
- CAN controller setup: 40 MHz oscillator setting; nominal bitrate 1 Mbit/s;
  data bitrate 5 Mbit/s; moteus node 1 on each of buses 0, 1, and 2.
- IMU identity was previously read at address 0x69 with WHO_AM_I `0x70`,
  consistent with MPU-6500 rather than the MPU-6050 name on the original BOM.
- Battery ADC is GPIO1. The local profile gain `1.8459822` came from a single
  full-pack point (6 × 4.20 V reference); a multi-point calibration is still
  required before treating the whole discharge curve as calibrated.
- The assembled unit produced an audible SOS using the project buzzer task on
  GPIO44. The supplied drawing labels GPIO2 for buzzer; preserve this
  board/documentation discrepancy and do not copy GPIO44 to another revision
  without verification.

This is evidence about the local profile/image and this assembly. The board
profile is stored under ignored local build output and embeds a Wi-Fi password;
it is not in the public snapshot. The checked-in `board_profile.example.hpp`
is inert and intentionally does not prove a physical route. The published
firmware source is not enough to recreate the exact image until an owner reviews
and supplies a sanitized profile plus local network credentials.

## Motor behavior and limits

For this recovery, accept the operator-supplied manufacturer ratings as the
component reference: MJ5208 Kv 330, 7,500 RPM maximum, 1.7 N·m peak torque,
600 W peak power; moteus r4.11 input range 10–44 V, 100 A peak phase current,
and 12 A / 32 A continuous phase current depending on thermal management.
These are component ratings, not a thermal or mechanical qualification of the
assembled wheel stack. Earlier guessed 12 V, 5 A, 2.5 A and 0.05 N·m values are
not manufacturer ratings and must not be presented as confirmed device specs.

- The operator manually rotated each wheel and confirmed the X/Y/Z readout
  mapping. The operator also reports that each physical wheel moved with the
  project Ground Station; the third movement encountered a current-threshold
  block. Exact threshold reason remains open.
- The local profile uses bus 0/1/2, node 1, one wheel active at a time, and
  velocity-mode RPM requests. Keep measured controller feedback separate from
  the target. Read the current profile/code before applying these mappings to
  another Cube.
- ±3,000 RPM is the firmware/project request ceiling. It has not been proven
  to be an independent moteus-side clamp.
- 12 V motor-phase limit, 5 A basis, 2.5 A tripwire, and 0.05 N·m velocity
  torque value were guesses, not validated motor ratings, controller settings,
  or current requirements. Do not treat them as safe limits or confirmed
  factory settings. The third-wheel current threshold is a separate open
  profile/interlock issue; diagnose before changing it.
- The Cube's pack sensor computes average-cell equivalents only. It cannot
  report actual individual cell voltages.

## Board-drawing conflicts and caution

The professor's page 17 pinout is an original design baseline, not a wiring
survey of the assembled cube. In particular, its GPIO2 buzzer label conflicts
with the working GPIO44 buzzer observation. Later CAN profile mapping is based
on local runtime/physical tests, but does not make all revisions identical.
Never probe arbitrary GPIOs while motor controllers are connected or alter
clocks/pins to find a working configuration during normal operation.

## Battery policy and recoverability

- Warning: 3.8 V/cell-equivalent average (22.8 V pack for 6S), audible SOS and
  Ground Station warning popup; warning alone is not critical shutdown.
- Critical: 3.5 V/cell-equivalent average (21.0 V pack), stop/inhibit motor
  outputs and report critical state.
- The ESP remains awake and recoverable. Do not implement deep sleep, light
  sleep, or battery-driven restart. A user should not need BOOT/RESET to escape
  a battery-triggered sleep loop.

For new hardware or a board revision, verify identity, physical routing, clock
jumpers, termination, controller IDs/configuration, battery divider, buzzer
interface, and stop/readback behavior as separate items before changing the
profile.
