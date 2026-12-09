# Offline commissioning — phases 2–7

24 November 2026. The physical kit is unavailable. This increment prepares
and validates the software without moving the hardware, flashing firmware,
or creating permissions for active physical control.

## Phase 2: communication

The [phase 2 record](COMMUNICATION_PHASE2.md) and PR #39 establish real
host TCP interoperability of the Ground Station with the simulator and
C++ runtime. The prior physical USB bridge result is separate evidence.
Actual board Wi-Fi, exact installed image, and physical telemetry remain
open. No change to the adopted ICD 0.4 is made here.

## Phases 3–4: sensors and estimation

The 23 November local bench identified MPU-6500 at 0x69. The official
driver now permits explicit model selection while retaining strict MPU-6050
defaults; the portable fake bus tests both variants, wrong identity,
readback errors, bus errors, units, and data-ready handling. The sources
are InvenSense [register map RM-MPU-6500A-00 rev 2.1](https://www.ic-components.se/files/5b/MPU-6500.pdf)
and [product specification PS-MPU-6500A-01 rev 1.1](https://www.infinite-electronic.kr/datasheet/7f-MPU-6500.pdf).
The board configuration is still explicitly local and unconfigured.

Recorded evidence is audited without creating fake raw samples:

```text
python -B tools/bench_evidence.py --attitude-log <usb-runtime.log> --gyro-calibration <gyro-calibration.json>
```

| Recorded bench result | Observation |
| --- | --- |
| Stationary gyro bias (sensor axes) | [0.0649524991, 0.0664092459, 0.0397280571] rad/s; 6000 samples |
| Independent stationary validation | 3000 samples, worst absolute corrected mean 0.0001697439 rad/s; recorded limit 0.005 rad/s |
| Qualitative static mounting | Body = (-sensor X, -sensor Z, -sensor Y); proper rotation, not a precision calibration |
| Diagnostic attitude messages | 1606 total: 20 unavailable, 380 valid, 1206 invalid, none rejected by the audit |
| Valid period | First valid marker at 2.264 s; last at 54.057 s; first subsequent invalid at 54.162 s (board uptime) |
| Valid quaternion norm | Maximum absolute norm error 5.954e-10; this is a representation check, not an accuracy measurement |

The diagnostic log's SHA-256 is
`42054b5bc11f8e06f2437c2d81f1d638095c7f0c9682465b1f897da1cbbdd435`;
gyro summary SHA-256 is
`98f3fee10c04df6ee039b2f1250329ba732af61999c6f42a428f79c1fc1623b2`.
Both are local bench artifacts under `chat_outputs/bench_20261123/`, not
tracked raw logs. A diagnostic emitted at its sample timestamp is not
evidence of zero USB or GUI latency.

The loss of full attitude validity is consistent with the MEKF's growing
unobservable yaw uncertainty without magnetic aiding; the diagnostic
does not include covariance, so the exact cause must be confirmed on
the board. A new host assertion checks that ideal stationary no-magnetometer
input eventually loses full attitude validity. Do not relax the threshold
to make those frames look valid. Real calibration, magnetometer health
and heading reference, stationary and motion tests and time/accuracy
measurements remain open. The existing ICD 0.3 full packet still requires
wheel feedback; no wheel speeds are synthesized.

## Phase 5: read-only wheel measurements

The previous single-bus software assumed unique node IDs. The portable
feedback bank and poller now distinguish explicit bus/node pairs, support
three independent bus owners and reject duplicate owners or missing
adapters. Host tests use three separate fake buses with the same node ID,
verify each channel remains independent, and check a missing reply invalidates
the aggregate. The single-bus ESP adapter still refuses a multi-bus profile.
Actual board SPI/CS/controller ownership, IDs, scale, signs, power, timing,
limits, and stop/watchdog behavior remain to be physically identified.
No physical torque or mode command path was added.

## Phases 6–7: software-only control and vision validation

Use the existing portable native and Python plant tests, with simulated
provenance explicitly selected. The existing physical Hardware denial,
reference, fault, and freshness guards are not changed. A successful
simulation is not a physical performance measurement, and the C9 visual
fixtures do not validate a physical camera. No physical control or vision
activation is part of this increment.

| Phase | Software gate (CTest names) | Outstanding physical gate |
| --- | --- | --- |
| 2 | control.runtime_tcp, control.runtime_ground_station | intended board Wi-Fi and actual installed image |
| 3 | sensing.imu_mag_drivers, sensing.sensor_acquisition, sensing.sensor_calibration, sensing.battery_monitor | real mounting, calibrated accel/mag, battery conversion and sample timing |
| 4 | sensing.attitude_estimator, sensing.level2_scenarios, sensing.offline_pipeline, control.estimation_pipeline | continuous valid measured estimate with known heading and reference accuracy |
| 5 | control.motor_transport, control.runtime, control.wheel_speed, control.wheel_speed_plant | actual three-bus integration and measured wheel feedback/limits |
| 6 | control.body_control, control.application, control.attitude_plant, control.application_plant, control.release_scenarios | accepted hardware and bounded commissioning plan |
| 7 | sensing.image_contract, sensing.target_detection, sensing.visual_inertial, sensing.robustness, control.visual_control | real camera identification, frame capture/ownership/latency, calibration and pointing acceptance |

Run the complete host suite using [BUILDING.md](../firmware/BUILDING.md);
the CI jobs additionally check actual TCP and Tk interoperability.
Local Clang Release build registered 71 CTest entries: 69 passed in the
offline run, one network test was excluded and one display/loopback test
was explicitly skipped. The portable control, wheel plant, estimation,
sensor acquisition, visual and robustness tests all ran.
Do not close any physical gate based solely on this offline increment.
