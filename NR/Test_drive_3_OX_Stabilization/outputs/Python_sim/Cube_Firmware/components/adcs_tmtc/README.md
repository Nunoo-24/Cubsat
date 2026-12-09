# TMTC Session Calibration Command

`APPLY_SENSOR_CALIBRATION` accepts the version 1 flat payload documented in
[`TMTC_ICD.md`](../../../Shared/protocol/TMTC_ICD.md#apply_sensor_calibration-payload-schema-1).
The SAX parser requires every field exactly once, rejects unknown fields and wrong scalar types, and validates the
schema marker, frame and units, correction coverage, finite values, sensor-to-body proper rotation, gyro bias, and
magnetic reference before dispatch.

`Session`, `Connection`, and `SocketServer` accept an optional `ApplyCalibrationHandler`. The default is empty, and
the runtime does not install one. `CAPABILITIES.commands` advertises the upload only when the callback is present.
With no callback, valid requests receive `ACK accepted=false` and `COMMAND_REJECTED` (`UNSUPPORTED`). Invalid payloads
are rejected as `BAD_PAYLOAD` without invoking the callback.

The callback is an owner-task handoff seam. Returning success means only that the validated record was queued; the
session responds with `ACK accepted=true` and `SENSOR_CALIBRATION_STATUS` (`QUEUED_FOR_OWNER_TASK`,
`control_authorized=false`). It does not imply the estimator has applied the record and does not enable or authorize
actuator control. The TMTC layer performs no hardware writes and has no default calibration callback.
