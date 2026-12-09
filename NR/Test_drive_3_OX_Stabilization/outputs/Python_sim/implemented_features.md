# Implemented features

This inventory reports source-level implementation separately from deployment
and physical acceptance. “Implemented” means the behavior exists in this
repository; it does not by itself mean it is enabled in the current Cube image.

## Ground Station

- TCP/NDJSON and direct USB serial/NDJSON transports share the session and
  telemetry path. USB malformed-record recovery and capped reconnect scheduling
  are implemented.
- Legacy `cubo` USB console and Wi-Fi HTTP diagnostics are separate,
  read-only transports; they do not translate diagnostic text into TMTC motor
  commands.
- Six tabs compose reusable views: Overview, Control, Command Console,
  Telemetry, Cube Diagnostics and Event Log.
- Reusable views cover 3D attitude, sensor charts, camera frames and target
  overlays, battery status, virtual Cube alignment, estimator sources, PID
  gains/presets, three-motor check and stabilization preview.
- Source now has a shared model and two views for independently reported wheel
  speed, with RPM conversion and unavailable/stale states. No live CAN feedback
  has yet verified this path on the Cube.
- Cube Diagnostics has an isolated one-shot pulse control gated on a
  Cube-advertised USB TMTC profile. It uses the shared measured speed/current
  model and exposes no slot, current or duration controls. No physical pulse is
  yet accepted.
- Telemetry and command payload validation, availability/staleness states,
  sensor traces, capability discovery and device-capability gating are present.
- Low-battery popup handling is implemented and was shown in a fake-low-voltage
  live test. The actual pack did not enter the warning threshold in that test.

## Cube firmware

- Portable C++ data types, sample validation, sensing/estimation, attitude and
  wheel-control models, camera/target contracts and startup status are present.
- A bounded TMTC session implements message validation, ACK behavior,
  capabilities and telemetry mapping. USB/TCP runtime adapters are available
  in the optional ESP-IDF runtime.
- Runtime components include IMU/MAG/I²C and battery ADC drivers, camera capture
  and JPEG publication, sensor diagnostics, battery warning/hysteresis, a
  dedicated three-pulse GPIO task, PID preset persistence, and optional motor
  check/stabilization adapters.
- TMTC source publishes an additive `MOTOR_SPEEDS` record without requiring a
  valid attitude estimate; Cube abort waits for fresh idle feedback before
  reporting an aborted check. These changes have host test coverage but have
  not been flashed or physically accepted.
- A separate `SingleMotorPulse` runtime accepts empty start/abort commands over
  USB TMTC. The board profile supplies one fixed slot and current; Cube code
  owns the one-second deadline, watchdog refresh, fresh battery/controller
  preflight, abort and stop confirmation. It shares the existing MotorPoller
  and actuator locks, advertises nothing while the profile is incomplete, and
  has not been enabled or physically exercised.
- Battery warning is Cube-local in source and reports a 21.0 V pack threshold
  with 21.6 V recovery hysteresis. The Ground Station popup passed a live fake
  reading. The operator heard no buzzer sound; GPIO pulse counters are not
  acoustic evidence.
- The active physical board profile and acceptance status are described in
  [`Docs/integration/CURRENT_STATUS.md`](Docs/integration/CURRENT_STATUS.md)
  and [`Docs/integration/PHYSICAL_HARDWARE_BASELINE.md`](Docs/integration/PHYSICAL_HARDWARE_BASELINE.md).
  Motor output remains fail-closed until board mapping, limits, feedback and
  stop behavior are reviewed.

## Simulator and shared interfaces

- The Python simulator supplies a Level 0 TCP/NDJSON endpoint, reproducible
  sensor/attitude fixtures, and separate dynamics/webcam demonstration
  profiles.
- `Native_Bridge/` exposes selected portable C++ models to the host simulator.
- `Shared/protocol/TMTC_ICD.md` is the current draft interface source;
  `Shared/python/` contains common protocol and command definitions.

## Not established by source presence

Source code and host tests do not establish that a feature is selected in the
flashed Cube profile, that physical hardware is wired correctly, or that a
motor/buzzer actuated. The design report and commissioning records preserve
those distinctions.
