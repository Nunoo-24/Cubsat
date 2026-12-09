# C10 software regression and remaining board acceptance

This is a software checkpoint, not a declaration of hardware-complete firmware.
C9 is integrated through PR #36. The C10 regression composes actual S8/C9/C6/C5
code with explicitly synthetic S1 inputs; it is not a dynamics-performance test.

## Reproduce the software gate

Follow BUILDING.md with a fresh chat_outputs output root. The current
GCC/Clang-and-Python native tree registers 80 CTest entries.
`control.release_scenarios` checks explicit arm, extended occlusion/degraded
hold, bounded torque, device-fault latch, no restart
from healthy data alone, explicit clear/select/re-arm, invalid inertial state,
timing gaps and continued Hardware denial. Existing tests independently cover
S2/S3, delayed synthetic S7/S8, C4/C5/C6 plant simulations and actual host TCP.
Those evidence categories remain separate; passing one does not prove another.

The optional C8 build compiles the joint target components; default startup is
Standby. `adcs/visual_control.hpp` is parsed by the target coverage translation
unit. Neither observation tasks nor GET_STATUS enable active motors.

## Readiness matrix

| Path | Delivered software | Remaining evidence or implementation |
|---|---|---|
| S1/S2/S3 -> C4/C5/C6 | Shared types, acquisition/calibration/estimation and control; host simulations | Real mounting, calibration, gains/limits and board timing |
| S7/S8 -> C9 -> C6/C5 | Local typed composition, world-up roll, bounded reference speed and degraded hold; C8 OV5640 capture/JPEG framing | Onboard target detector-to-reference adapter, camera calibration/latency, moving-target and pointing acceptance |
| ESP32 -> C7 -> moteus | SPI/CAN-FD framing and read-only polling | Actual oscillator/transceiver/IDs, fault/stop/watchdog behavior, signed mechanical/torque conversion |
| C2 -> C8 -> GS | Bounded codec, host-tested Wi-Fi TCP and USB Serial/JTAG transports; C8 source injects the guarded motor-check handler into both sessions; ESP-IDF 6.1.1 ESP32-S3 build | Flash/run and verify telemetry/GS GUI; the default local profile is unconfigured and advertises no motor-check capability. Review the wheel map, voltage/current bounds, and stop behavior before enabling it |
| Active onboard actuation | Portable controller/guards and pure command encoders | Board control scheduling/stop policy, physical safety acceptance and final driver-to-controller activation path |
| Camera and battery | Portable image/vision plus a C8 OV5640 capture/JPEG framing adapter | Verify camera pins, PSRAM budget, frame rate, USB/TCP delivery, and GUI rendering on the actual board; actual battery conversion and justified thresholds |
| PIL/HIL/final demonstrations | Reproducible software tests | Agreed plant/time mapping, equipment and measured experiments |

Do not count C7/C8/C10 physical acceptance as completed, or describe the default
application as a running physical ADCS. There is no approved remote arm command.
Frame capture, active board actuation and battery policy are real outstanding
work, not silently covered by host tests or header compilation.

## Board commissioning order

1. Identify MCU/module/camera revisions, real flash/PSRAM, pinout, power and buses;
   record motor IDs, firmware, wheel order/axes/signs and mechanical conversion.
2. Read sensors/motor queries only. Record identity/config readbacks and raw data;
   obtain S3 calibration, camera intrinsics/extrinsics, capture latency and battery
   ADC conversion. Preserve source/domain/epoch/capture-time metadata.
3. Define conservative current/torque/speed/battery/thermal limits, stopping and
   watchdog behavior from measured/accepted hardware information. Implement/review
   the physical control owner and frame-capture adapter against that profile.
4. Measure scheduling jitter, transfer/sample ages, queue failures, stack/heap and
   image budget. Configured-network Debug C8 currently leaves about 5% of the
   assumed 1 MiB application partition; do not assume a larger board without evidence.
5. Validate GS queries/reconnect, then bounded motor tests, coupled control and
   visual pointing. Perform separate agreed PIL/HIL/final demonstrations and retain
   raw logs, configuration, commit IDs, failures and acceptance decisions.

The kit is unavailable at this checkpoint. No missing measurements or device
identities are invented to turn this matrix green.
