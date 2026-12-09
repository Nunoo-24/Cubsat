# Code organization

This document explains where to add or debug behavior in the restructured
project. The complete snapshot-to-current path audit is in
[`SNAPSHOT_FILE_MAP.md`](SNAPSHOT_FILE_MAP.md).

## Ground Station

- `Ground_Station/run.py` and `ground_station/__main__.py` are launchers.
- `ground_station/app.py` composes the services and starts the application.
- `ui/main_window.py` owns the Tk window, shared application state, and tab
  composition. Files in `ui/tabs/` arrange feature views into display areas.
- `ui/features/` contains display components. A view can be composed into more
  than one tab; it does not own transport or protocol state.
- `features/` contains behavior grouped by capability: calibration, camera,
  estimator, event log, mission, motor check, PID, sensors, and stabilization.
- `application/session_controller.py` owns asynchronous connection setup and
  connection lifecycle behavior. `transports/` owns USB/TCP and legacy
  diagnostics I/O; `protocol/` defines message capabilities and validation.
- `telemetry/` owns sample validation and telemetry constants. `visualization/`
  and `ui/widgets/` hold reusable rendering pieces.

## Cube firmware

- `main/app_main.cpp` is the ESP-IDF composition/startup point.
- `components/adcs_core/` contains portable types, algorithms, and models.
- `components/adcs_tmtc/` owns framing and shared request parsing/validation.
  Feature folders own Cube-side decisions for decoded commands, including the
  dedicated sensor-calibration queue/apply handler under
  `components/adcs_tmtc/.../features/calibration/`.
- `components/adcs_runtime/` owns board startup, tasks, transports, and runtime
  feature adapters. Sensor and motor drivers remain in their dedicated
  components.
- Public C++ types and declarations go in headers; implementations go in
  `.cpp` files. Header-only templates and compile-time constants remain beside
  their declarations because C++ requires their definitions at the call site.

## File ordering

For Python modules, put constants, configuration, and data definitions first;
then define classes and functions; keep startup side effects inside `main()`
and the `if __name__ == "__main__"` guard. Do not add fake prototypes.

Tk views and controllers are event-driven exceptions to a strictly linear
“functions, then code” layout: class state is initialized in `__init__`, and
callbacks remain methods on the object that owns that state. Module import
must still be safe; creating a window, opening a serial port, or starting a
thread belongs in an explicit startup or user action.

Tests follow the test runner's discovery convention. Documentation and
configuration files are declarative, so they do not have a runtime ordering.
