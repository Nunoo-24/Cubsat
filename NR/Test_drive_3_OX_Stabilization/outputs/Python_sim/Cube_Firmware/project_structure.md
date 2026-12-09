# Cube Firmware project structure

Firmware responsibilities are split into portable algorithms, TMTC handling, ESP-IDF runtime adapters, sensor drivers and motor transport.

## Folder map

```text
Cube_Firmware/
  components/
    adcs_core/
      include/
        adcs/
      src/
    adcs_runtime/
      include/
        adcs_runtime/
      src/
        features/
        tasks/
        transports/
    adcs_tmtc/
      include/
        adcs_tmtc/
      src/
        features/
      third_party/
        nlohmann/
    motor_transport/
      include/
        motor_transport/
      src/
      third_party/
    sensing_drivers/
      include/
        sensing_drivers/
      src/
        battery/
        bus/
        diagnostics/
  main/
  runtime/
  tools/
    sensing_recorder/
      main/
```

## Source-file responsibilities

| File | Purpose |
|---|---|
| `components/adcs_core/include/adcs/actuator.hpp` | Declares the portable actuator model or API. |
| `components/adcs_core/include/adcs/attitude_estimator.hpp` | Declares attitude estimation state and update interfaces. |
| `components/adcs_core/include/adcs/attitude_history.hpp` | Declares the portable attitude history model or API. |
| `components/adcs_core/include/adcs/attitude_initialization.hpp` | Declares the portable attitude initialization model or API. |
| `components/adcs_core/include/adcs/attitude_projection.hpp` | Declares the portable attitude projection model or API. |
| `components/adcs_core/include/adcs/battery_monitor.hpp` | Validates pack-voltage readings and applies the low-battery warning policy. |
| `components/adcs_core/include/adcs/body_control.hpp` | Declares bounded body-rate and attitude-control inputs, gains and outputs. |
| `components/adcs_core/include/adcs/camera_model.hpp` | Declares camera geometry and image-coordinate conversion types. |
| `components/adcs_core/include/adcs/command_dispatch.hpp` | Declares the portable command dispatch model or API. |
| `components/adcs_core/include/adcs/control_application.hpp` | Declares the portable control application model or API. |
| `components/adcs_core/include/adcs/data_types.hpp` | Defines shared firmware samples, telemetry, configuration and diagnostics types. |
| `components/adcs_core/include/adcs/deterministic_random.hpp` | Declares the portable deterministic random model or API. |
| `components/adcs_core/include/adcs/estimation_pipeline.hpp` | Combines calibrated sensor inputs into attitude estimates. |
| `components/adcs_core/include/adcs/ground_station_calibration_transfer.hpp` | Declares the portable ground station calibration transfer model or API. |
| `components/adcs_core/include/adcs/i2c_bus.hpp` | Declares the portable i2c bus model or API. |
| `components/adcs_core/include/adcs/image_frame.hpp` | Declares the portable image frame model or API. |
| `components/adcs_core/include/adcs/lis3mdl.hpp` | Declares the portable lis3mdl model or API. |
| `components/adcs_core/include/adcs/local_attitude_stabilizer.hpp` | Declares the portable local attitude stabilizer model or API. |
| `components/adcs_core/include/adcs/mpu6050.hpp` | Declares the portable mpu6050 model or API. |
| `components/adcs_core/include/adcs/operating_mode.hpp` | Declares the portable operating mode model or API. |
| `components/adcs_core/include/adcs/pid_application_mapping.hpp` | Declares the portable pid application mapping model or API. |
| `components/adcs_core/include/adcs/pid_configuration.hpp` | Declares the portable pid configuration model or API. |
| `components/adcs_core/include/adcs/pid_control_mapping.hpp` | Declares the portable pid control mapping model or API. |
| `components/adcs_core/include/adcs/pid_preset_catalog.hpp` | Declares the portable pid preset catalog model or API. |
| `components/adcs_core/include/adcs/rotation_math.hpp` | Declares the portable rotation math model or API. |
| `components/adcs_core/include/adcs/sample_validation.hpp` | Defines common validity and bounds checks for timestamped samples. |
| `components/adcs_core/include/adcs/sensing_consumer.hpp` | Declares the portable sensing consumer model or API. |
| `components/adcs_core/include/adcs/sensor_acquisition.hpp` | Declares the portable sensor acquisition model or API. |
| `components/adcs_core/include/adcs/sensor_calibration.hpp` | Defines mounting, bias and sensor calibration data and transforms. |
| `components/adcs_core/include/adcs/simulated_sensors.hpp` | Declares the portable simulated sensors model or API. |
| `components/adcs_core/include/adcs/small_linear_algebra.hpp` | Declares the portable small linear algebra model or API. |
| `components/adcs_core/include/adcs/stabilization_command.hpp` | Declares the portable stabilization command model or API. |
| `components/adcs_core/include/adcs/startup_status.hpp` | Declares the portable startup status model or API. |
| `components/adcs_core/include/adcs/synthetic_image.hpp` | Declares the portable synthetic image model or API. |
| `components/adcs_core/include/adcs/target_attitude.hpp` | Declares the portable target attitude model or API. |
| `components/adcs_core/include/adcs/target_detection.hpp` | Defines target image detection contracts and results. |
| `components/adcs_core/include/adcs/telemetry_snapshot.hpp` | Defines immutable telemetry snapshots shared across runtime tasks. |
| `components/adcs_core/include/adcs/visual_control.hpp` | Defines visual-target control and reference interfaces. |
| `components/adcs_core/include/adcs/visual_observation.hpp` | Declares the portable visual observation model or API. |
| `components/adcs_core/include/adcs/visual_target_tracker.hpp` | Tracks visual target observations over time. |
| `components/adcs_core/include/adcs/wheel_speed_control.hpp` | Implements bounded wheel-speed feedback control. |
| `components/adcs_core/src/actuator.cpp` | Implements the portable actuator model. |
| `components/adcs_core/src/body_control.cpp` | Implements body-rate and attitude control calculations. |
| `components/adcs_core/src/control_application.cpp` | Implements the portable control application model. |
| `components/adcs_core/src/estimation_pipeline.cpp` | Combines calibrated sensor inputs into attitude estimates. |
| `components/adcs_core/src/sensing_consumer.cpp` | Implements the portable sensing consumer model. |
| `components/adcs_core/src/startup_status.cpp` | Implements the portable startup status model. |
| `components/adcs_core/src/wheel_speed_control.cpp` | Implements bounded wheel-speed feedback control. |
| `components/adcs_runtime/include/adcs_runtime/board_profile.hpp` | Declares the runtime board profile interface or configuration. |
| `components/adcs_runtime/include/adcs_runtime/connection.hpp` | Owns runtime connection state and shared transport delivery. |
| `components/adcs_runtime/include/adcs_runtime/esp_runtime.hpp` | Composes board drivers, observation, TMTC, network and optional control tasks. |
| `components/adcs_runtime/include/adcs_runtime/features/battery/low_battery_buzzer.hpp` | Schedules three active-high GPIO pulses on low-battery warning. |
| `components/adcs_runtime/include/adcs_runtime/features/camera/camera_capture.hpp` | Captures camera frames and publishes bounded JPEG telemetry. |
| `components/adcs_runtime/include/adcs_runtime/features/estimator/estimator_config_gate.hpp` | Declares the runtime estimator config gate interface or configuration. |
| `components/adcs_runtime/include/adcs_runtime/features/motor_check/moteus_motor_check_output.hpp` | Adapts motor-check requests to configured moteus transport. |
| `components/adcs_runtime/include/adcs_runtime/features/motor_check/motor_check.hpp` | Runs the guarded Cube-local motor-check state machine. |
| `components/adcs_runtime/include/adcs_runtime/features/motor_pulse/single_motor_pulse.hpp` | Runs an isolated one-shot, fixed-slot one-second motor pulse and confirms stopping. |
| `components/adcs_runtime/include/adcs_runtime/features/motor_pulse/single_motor_pulse_runtime.hpp` | Adapts the isolated pulse to USB TMTC, shared CAN feedback and exclusive actuator locks. |
| `components/adcs_runtime/include/adcs_runtime/features/pid/pid_preset_nvs_store.hpp` | Persists validated PID presets in ESP-IDF NVS. |
| `components/adcs_runtime/include/adcs_runtime/features/stabilization/moteus_stabilization_output.hpp` | Adapts verified stabilization torque requests to moteus CAN-FD. |
| `components/adcs_runtime/include/adcs_runtime/features/stabilization/stabilization_runtime.hpp` | Coordinates Cube-local stabilization preflight, state and control updates. |
| `components/adcs_runtime/include/adcs_runtime/motor_poll.hpp` | Polls configured motor feedback without enabling unreviewed output. |
| `components/adcs_runtime/include/adcs_runtime/observation.hpp` | Samples local sensors, updates attitude/battery state and snapshots telemetry. |
| `components/adcs_runtime/include/adcs_runtime/periodic.hpp` | Declares the runtime periodic interface or configuration. |
| `components/adcs_runtime/include/adcs_runtime/socket_server.hpp` | Runs the TCP socket server for the optional TMTC runtime. |
| `components/adcs_runtime/src/esp_runtime.cpp` | Composes board drivers, observation, TMTC, network and optional control tasks. |
| `components/adcs_runtime/src/features/battery/low_battery_buzzer.cpp` | Schedules three active-high GPIO pulses on low-battery warning. |
| `components/adcs_runtime/src/features/camera/camera_capture.cpp` | Captures camera frames and publishes bounded JPEG telemetry. |
| `components/adcs_runtime/src/features/motor_check/moteus_motor_check_output.cpp` | Adapts motor-check requests to configured moteus transport. |
| `components/adcs_runtime/src/features/motor_check/motor_check.cpp` | Runs the guarded Cube-local motor-check state machine. |
| `components/adcs_runtime/src/features/motor_pulse/single_motor_pulse.cpp` | Enforces the fixed current, local one-second deadline, watchdog refresh and stop confirmation. |
| `components/adcs_runtime/src/features/motor_pulse/single_motor_pulse_runtime.cpp` | Binds USB commands, battery preflight, existing CAN snapshots and output locks to the pulse state machine. |
| `components/adcs_runtime/src/features/motor_check/motor_check_runtime.cpp` | Binds USB commands and Cube task polling to the motor-check state machine using the existing CAN snapshot owner and output locks. |
| `components/adcs_runtime/src/features/pid/pid_preset_nvs_store.cpp` | Persists validated PID presets in ESP-IDF NVS. |
| `components/adcs_runtime/src/features/sensing/observation.cpp` | Samples local sensors, updates attitude/battery state and snapshots telemetry. |
| `components/adcs_runtime/src/features/stabilization/moteus_stabilization_output.cpp` | Adapts verified stabilization torque requests to moteus CAN-FD. |
| `components/adcs_runtime/src/features/stabilization/stabilization_runtime.cpp` | Coordinates Cube-local stabilization preflight, state and control updates. |
| `components/adcs_runtime/src/tasks/motor_poll.cpp` | Polls configured motor feedback without enabling unreviewed output. |
| `components/adcs_runtime/src/transports/connection.cpp` | Owns runtime connection state and shared transport delivery. |
| `components/adcs_runtime/src/transports/socket_server.cpp` | Runs the TCP socket server for the optional TMTC runtime. |
| `components/adcs_tmtc/include/adcs_tmtc/features/calibration/sensor_calibration_command.hpp` | Validates and queues sensor-calibration TMTC requests. |
| `components/adcs_tmtc/include/adcs_tmtc/session.hpp` | Parses TMTC requests, validates payloads, dispatches handlers and serializes responses. |
| `components/adcs_tmtc/src/features/calibration/sensor_calibration_command.cpp` | Validates and queues sensor-calibration TMTC requests. |
| `components/adcs_tmtc/src/session.cpp` | Parses TMTC requests, validates payloads, dispatches handlers and serializes responses. |
| `components/adcs_tmtc/third_party/nlohmann/json.hpp` | Vendored third-party implementation, declaration or license; see the adjacent README. |
| `components/motor_transport/include/motor_transport/esp_spi.hpp` | Implements ESP-IDF SPI transactions for the motor transport. |
| `components/motor_transport/include/motor_transport/mcp_bus.hpp` | Adapts the MCP2518FD driver to runtime SPI/CAN transport. |
| `components/motor_transport/include/motor_transport/moteus.hpp` | Encodes and decodes moteus CAN-FD motor messages. |
| `components/motor_transport/include/motor_transport/spi_device_map.hpp` | Maps configured SPI chip-selects to transport devices. |
| `components/motor_transport/src/esp_spi.cpp` | Implements ESP-IDF SPI transactions for the motor transport. |
| `components/motor_transport/src/mcp_bus.cpp` | Adapts the MCP2518FD driver to runtime SPI/CAN transport. |
| `components/motor_transport/src/moteus.cpp` | Encodes and decodes moteus CAN-FD motor messages. |
| `components/motor_transport/third_party/Conf_MCP251XFD.h` | Vendored third-party implementation, declaration or license; see the adjacent README. |
| `components/motor_transport/third_party/ErrorsDef.h` | Vendored third-party implementation, declaration or license; see the adjacent README. |
| `components/motor_transport/third_party/MCP251XFD.c` | Vendored third-party implementation, declaration or license; see the adjacent README. |
| `components/motor_transport/third_party/MCP251XFD.h` | Vendored third-party implementation, declaration or license; see the adjacent README. |
| `components/sensing_drivers/include/sensing_drivers/battery/battery_adc.hpp` | Reads and scales the board battery-voltage ADC input. |
| `components/sensing_drivers/include/sensing_drivers/bus/esp_i2c_bus.hpp` | Implements the ESP-IDF I²C adapter used by sensor drivers. |
| `components/sensing_drivers/include/sensing_drivers/diagnostics/raw_log_printer.hpp` | Prints structured diagnostic records for the sensing recorder. |
| `components/sensing_drivers/src/battery/battery_adc.cpp` | Reads and scales the board battery-voltage ADC input. |
| `components/sensing_drivers/src/bus/esp_i2c_bus.cpp` | Implements the ESP-IDF I²C adapter used by sensor drivers. |
| `components/sensing_drivers/src/diagnostics/raw_log_printer.cpp` | Prints structured diagnostic records for the sensing recorder. |
| `main/app_main.cpp` | Starts ESP-IDF and invokes the selected firmware runtime. |
| `main/sensing_compile_check.cpp` | Declares or implements the sensing compile check firmware component. |
| `runtime/board_profile.example.hpp` | Declares or implements the board profile.example firmware component. |
| `runtime/board_profile_cube_sensor_capture.hpp` | Declares or implements the board profile cube sensor capture firmware component. |
| `tools/sensing_recorder/main/recorder_main.cpp` | Implements the recorder main firmware utility. |

## Reading order

- Start at the package or firmware application entry point.
- Follow the owning feature/controller into its protocol or transport boundary.
- UI tabs compose reusable display features; they do not own device I/O.
- Use the subsystem README and feature inventory for build/run and acceptance limits.
