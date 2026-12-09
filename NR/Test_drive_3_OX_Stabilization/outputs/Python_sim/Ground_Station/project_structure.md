# Ground Station project structure

Ground Station responsibilities are split into application lifecycle, feature behavior, transport/protocol logic, telemetry, reusable views, tabs and widgets.

## Folder map

```text
Ground_Station/
  ground_station/
    application/
    features/
      calibration/
      camera/
      commands/
      estimator/
      event_log/
      mission/
      motor_check/
      pid/
      sensors/
      stabilization/
    protocol/
    telemetry/
    transports/
    ui/
      features/
      tabs/
      widgets/
    visualization/
```

## Source-file responsibilities

| File | Purpose |
|---|---|
| `__init__.py` | Marks the Ground Station import package; contains no runtime feature logic. |
| `ground_station/__init__.py` | Documents the application package and its reusable modules. |
| `ground_station/__main__.py` | Parses options and starts the desktop application. |
| `ground_station/app.py` | Composes application services, the window and session controller. |
| `ground_station/application/__init__.py` | Provides package exports support for the Ground Station. |
| `ground_station/application/session_controller.py` | Owns connection setup, transport events, reconnection and UI-facing actions. |
| `ground_station/features/__init__.py` | Marks the reusable Ground Station features package. |
| `ground_station/features/calibration/__init__.py` | Implements package exports Ground Station feature behavior. |
| `ground_station/features/calibration/virtual_cube_calibration.py` | Computes local sensor-to-Cube alignment and gyro bias from stationary face samples. |
| `ground_station/features/calibration/workflow.py` | Coordinates Ground Station calibration captures. |
| `ground_station/features/camera/__init__.py` | Implements package exports Ground Station feature behavior. |
| `ground_station/features/camera/frame_assembler.py` | Reassembles and validates chunked camera frames. |
| `ground_station/features/camera/geometry_controller.py` | Converts image detections into camera-frame geometry readouts. |
| `ground_station/features/camera/target_detection.py` | Detects the dark target in a camera frame for display. |
| `ground_station/features/commands/__init__.py` | Implements package exports Ground Station feature behavior. |
| `ground_station/features/estimator/__init__.py` | Implements package exports Ground Station feature behavior. |
| `ground_station/features/estimator/source_controller.py` | Applies and tracks estimator-source selections advertised by the device. |
| `ground_station/features/estimator/source_selection.py` | Validates and models estimator input selections. |
| `ground_station/features/event_log/__init__.py` | Implements package exports Ground Station feature behavior. |
| `ground_station/features/event_log/sensor_trace.py` | Builds bounded sensor traces for logs and plots. |
| `ground_station/features/mission/__init__.py` | Implements package exports Ground Station feature behavior. |
| `ground_station/features/mission/command_controller.py` | Validates and sends mission-level commands through the active session. |
| `ground_station/features/motor_check/__init__.py` | Implements package exports Ground Station feature behavior. |
| `ground_station/features/motor_check/three_motor_check.py` | Models the guarded Ground Station three-motor check workflow. |
| `ground_station/features/motor_check/controller.py` | Tracks Cube-confirmed motor check progress and pending start/abort requests. |
| `ground_station/features/motors/__init__.py` | Declares the measured motor telemetry feature package. |
| `ground_station/features/motors/telemetry_model.py` | Shares measured wheel values and freshness across Ground Station tabs. |
| `ground_station/features/pid/__init__.py` | Implements package exports Ground Station feature behavior. |
| `ground_station/features/pid/gain_control.py` | Validates PID gain and limit values before sending. |
| `ground_station/features/pid/ground_station_controller.py` | Coordinates Ground Station PID or stabilization interactions. |
| `ground_station/features/pid/presets.py` | Loads, validates and stores named PID presets. |
| `ground_station/features/sensors/__init__.py` | Implements package exports Ground Station feature behavior. |
| `ground_station/features/sensors/battery_monitor.py` | Parses battery telemetry and tracks low-voltage warning transitions. |
| `ground_station/features/sensors/imu_monitor.py` | Validates and retains recent IMU samples. |
| `ground_station/features/sensors/magnetometer_monitor.py` | Validates and retains recent magnetometer samples. |
| `ground_station/features/stabilization/__init__.py` | Implements package exports Ground Station feature behavior. |
| `ground_station/features/stabilization/ground_station_controller.py` | Sends target selection and START/STOP requests; displays Cube-reported stabilization state. |
| `ground_station/features/stabilization/trials.py` | Evaluates physical stabilization runs from fresh hardware telemetry; never sends actuator commands. |
| `ground_station/protocol/__init__.py` | Defines package exports protocol handling. |
| `ground_station/protocol/capabilities.py` | Parses device capabilities and gates optional commands. |
| `ground_station/telemetry/__init__.py` | Defines package exports telemetry validation or constants. |
| `ground_station/telemetry/constants.py` | Defines telemetry freshness and display constants. |
| `ground_station/telemetry/sample_validation.py` | Validates common telemetry shapes and ranges. |
| `ground_station/telemetry/sensor_validation.py` | Validates sensor telemetry before display. |
| `ground_station/telemetry/motor_validation.py` | Strictly validates independent MOTOR_SPEEDS telemetry. |
| `ground_station/transports/__init__.py` | Implements the package exports communication transport. |
| `ground_station/transports/legacy_usb_console.py` | Reads legacy USB diagnostic records and recovers after malformed lines. |
| `ground_station/transports/legacy_wifi_http.py` | Reads legacy Wi-Fi HTTP diagnostics in read-only mode. |
| `ground_station/transports/usb_serial_tmtc.py` | Implements the USB serial transport for TMTC NDJSON sessions. |
| `ground_station/transports/wifi_tcp_tmtc.py` | Implements the TCP transport for TMTC NDJSON sessions. |
| `ground_station/ui/__init__.py` | Provides package exports support for the Ground Station. |
| `ground_station/ui/features/__init__.py` | Renders the reusable package exports display feature. |
| `ground_station/ui/features/attitude_readouts.py` | Renders attitude and availability readouts. |
| `ground_station/ui/features/attitude_view.py` | Renders the reusable 3D attitude view. |
| `ground_station/ui/features/battery_monitor.py` | Renders battery voltage, cell estimate and warning state. |
| `ground_station/ui/features/calibration_controls.py` | Renders local virtual Cube alignment controls. |
| `ground_station/ui/features/camera_geometry_controls.py` | Renders camera face and field-of-view controls. |
| `ground_station/ui/features/camera_stream.py` | Displays decoded camera frames and target overlays. |
| `ground_station/ui/features/estimator_source_controls.py` | Renders capability-gated estimator-source controls. |
| `ground_station/ui/features/mission_controls.py` | Renders mission command controls. |
| `ground_station/ui/features/motor_check.py` | Renders guarded motor-check controls and status. |
| `ground_station/ui/features/motor_readings.py` | Renders compact and detailed motor feedback from one model. |
| `ground_station/ui/features/motor_pulse.py` | Presents the Cube-advertised USB one-shot pulse and live shared motor feedback. |
| `ground_station/ui/features/panel_support.py` | Provides shared layout and formatting helpers. |
| `ground_station/ui/features/pid_controls.py` | Renders PID sliders and preset controls. |
| `ground_station/ui/features/sensor_charts.py` | Renders reusable sensor charts. |
| `ground_station/ui/features/stabilization_controls.py` | Renders capability-gated stabilization controls. |
| `ground_station/ui/main_window.py` | Builds the Tk window, tabs, shared state and event routing. |
| `ground_station/ui/tabs/__init__.py` | Implements the package exports tab layout and feature composition. |
| `ground_station/ui/tabs/command_console.py` | Builds the protocol command-console tab. |
| `ground_station/ui/tabs/control.py` | Composes the Control tab from feature views. |
| `ground_station/ui/tabs/cube_diagnostics.py` | Builds the Cube Diagnostics tab. |
| `ground_station/ui/tabs/event_log.py` | Builds the structured event-log tab. |
| `ground_station/ui/tabs/overview.py` | Composes the Overview tab from reusable views. |
| `ground_station/ui/tabs/telemetry.py` | Builds the raw telemetry inspection tab. |
| `ground_station/ui/theme.py` | Defines shared colors, fonts and visual styles. |
| `ground_station/ui/widgets/__init__.py` | Provides package exports support for the Ground Station. |
| `ground_station/ui/widgets/chip.py` | Renders a compact status-chip widget. |
| `ground_station/ui/widgets/strip_chart.py` | Renders bounded streaming chart data. |
| `ground_station/visualization/__init__.py` | Implements package exports visualization support. |
| `ground_station/visualization/attitude_math.py` | Provides quaternion and attitude conversion helpers. |
| `ground_station/visualization/camera_geometry.py` | Provides camera projection and field-of-view helpers. |
| `ground_station/visualization/charts.py` | Provides plotting and bounded chart history. |
| `ground_station/visualization/cube_scene.py` | Defines attitude-cube geometry and transforms. |
| `ground_station/visualization/scene_renderer.py` | Renders the attitude scene into a Tk canvas. |
| `run.py` | Launches the Ground Station application from a checkout. |

## Reading order

- Start at the package or firmware application entry point.
- Follow the owning feature/controller into its protocol or transport boundary.
- UI tabs compose reusable display features; they do not own device I/O.
- Use the subsystem README and feature inventory for build/run and acceptance limits.
