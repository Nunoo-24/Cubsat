# Ground Station implemented features

“Implemented” describes checked-in software. Physical Cube support still
depends on the connected firmware, its advertised capabilities and validated
board configuration.

## Connections and protocol

- TCP/NDJSON and USB serial/NDJSON share one session-controller and telemetry
  lifecycle.
- USB parsing can skip a malformed record and resume at the next newline; USB
  transport loss uses capped automatic retry. A manual disconnect stops retry.
- Legacy USB console and Wi-Fi HTTP diagnostics are separate read-only
  transports. Their records are not converted into command messages.
- Shared envelope, capability, message-direction and telemetry validation are
  implemented in the Ground Station, using command definitions from `Shared/`.

## Views and operator features

- **Overview:** device/link status, 3D attitude, battery warning, sensor charts,
  camera panel and local virtual Cube alignment.
- **Control:** capability-gated motion, target, PID and stabilization controls;
  local preview and UI controls do not prove physical actuation.
- **Command Console:** inspect events and compose protocol messages with
  validation.
- **Telemetry:** inspect received data and availability.
- **Cube Diagnostics:** sensor, battery, link, firmware and supported diagnostic
  reports.
- **Measured motor feedback:** independent W1/W2/W3 speed records are validated
  and rendered as RPM in both Overview and Cube Diagnostics. Missing and stale
  values remain unavailable; this source feature awaits a live CAN feed.
- **Event Log:** bounded structured event history and sensor traces.
- Reusable feature views handle camera frame assembly/target overlays, attitude
  readouts, sensor plots, calibration controls, PID sliders/presets, motor-check
  controls, estimator-source selection, mission commands and stabilization
  preview.
- Low-battery handling displays a popup on the first received warning
  transition. It was demonstrated with a false low voltage; actual battery
  voltage was above the warning threshold.

## Boundaries

- A positive ACK indicates only the semantics defined by the device/ICD; it does
  not prove command completion or physical motion.
- The current TMTC v0.5 text is a draft. The UI enables optional controls only
  when the connected device advertises their command/status capabilities.
- See [`../Docs/integration/CURRENT_STATUS.md`](../Docs/integration/CURRENT_STATUS.md)
  for the dated physical connection evidence and limitations.
