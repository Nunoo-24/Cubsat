// Interpretation aids reviewed against integrated main; task states remain the implementation authority.
window.ADCS_GUIDANCE = {
  "flowTypes": {
    "command": "Commands",
    "telemetry": "Telemetry",
    "data": "Internal data",
    "physical": "Physical relation"
  },
  "interfaces": {
    "gs-cube": {
      "flows": [
        "command",
        "telemetry"
      ],
      "medium": "TCP over Wi-Fi station mode; cube server / GS client",
      "encoding": "ICD 0.3 additive full-state profile; UTF-8 NDJSON v1; embedded and GS consumers pending",
      "forward": "GS requests → future firmware endpoint",
      "reverse": "Status and attitude telemetry → GS",
      "frequency": "Configurable initial usable-only 10 Hz; GS stale at >=500 ms; source max age 250000 us",
      "signals": [
        {
          "name": "GET_STATUS",
          "unit": "—",
          "meaning": "Initial status request; does not activate a motor."
        }
      ]
    },
    "gs-sim": {
      "flows": [
        "command",
        "telemetry"
      ],
      "medium": "TCP server endpoint / GS client; configurable port, initial 5000",
      "encoding": "Implemented Python host ICD 0.2 / selected ICD 0.3 profile; GS app adoption pending",
      "forward": "GET_STATUS: GS → Cube Simulator",
      "reverse": "ACK, SYSTEM_STATUS, ATTITUDE_DATA and selected ATTITUDE_3D_DATA: simulator -> GS",
      "frequency": "Configurable initial usable-only 10 Hz; GS local stale threshold >=500 ms; reconnect resets availability",
      "signals": [
        {
          "name": "yaw_rad",
          "unit": "rad",
          "meaning": "Yaw angle."
        },
        {
          "name": "yaw_rate_rad_s",
          "unit": "rad/s",
          "meaning": "Euler-Yaw derivative in webcam3d; body-Z equality only in aligned DYN1, not general 3D."
        },
        {
          "name": "uptime_ms",
          "unit": "ms",
          "meaning": "Time since application startup."
        },
        {
          "name": "quaternion_wxyz",
          "unit": "unitless",
          "meaning": "Hamilton body-to-world unit quaternion; selected webcam3d profile only."
        },
        {
          "name": "body_rate_rad_s / wheel_speed_relative_rad_s",
          "unit": "rad/s",
          "meaning": "Separate length-three body angular-rate and relative wheel-spin vectors."
        }
      ]
    },
    "plant-coupling": {
      "flows": [
        "data"
      ],
      "medium": "Python-orchestrated coupled three-wheel simulation; DYN1 retained as scalar regression",
      "encoding": "Implemented coupled quaternion/three-wheel equations and explicit step/reset; hypothetical parameters",
      "forward": "Plant evolution and ground truth → simulator",
      "reverse": null,
      "frequency": "Initial RK4 plant step 1 ms; verify convergence, not a physical-capacity claim",
      "signals": [
        {
          "name": "dt_s",
          "unit": "s",
          "meaning": "Positive integration step; initial software test value 0.001 s, configurable."
        }
      ]
    },
    "target-light": {
      "flows": [
        "physical"
      ],
      "medium": "Optical observation",
      "encoding": "Not a message protocol",
      "forward": "Target appearance → cube camera",
      "reverse": null,
      "frequency": "Depends on future image acquisition; not fixed here.",
      "signals": []
    },
    "sensor-input": {
      "flows": [
        "data"
      ],
      "medium": "Hardware adapter boundary; bus mapping unverified",
      "encoding": "Normalized sample types",
      "forward": "Inertial measurements → firmware",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "gyro_rad_s",
          "unit": "rad/s",
          "meaning": "Angular rate in body coordinates."
        },
        {
          "name": "specific_force_m_s2",
          "unit": "m/s²",
          "meaning": "Accelerometer specific force."
        },
        {
          "name": "field_T",
          "unit": "T",
          "meaning": "Magnetic field in body coordinates."
        }
      ]
    },
    "camera-input": {
      "flows": [
        "data"
      ],
      "medium": "Camera adapter boundary",
      "encoding": "Prospective onboard metadata/ownership contract; implemented host input is a separate context",
      "forward": "Frames / target observations → firmware",
      "reverse": null,
      "frequency": "Host virtual image: 160x120 at 20 Hz; physical camera timing/format unverified",
      "signals": []
    },
    "battery-input": {
      "flows": [
        "data"
      ],
      "medium": "ADC monitoring path; input conditioning pending",
      "encoding": "Future BatteryStatus contract",
      "forward": "Measured voltage and validity → firmware",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "measured voltage",
          "unit": "V",
          "meaning": "Numeric storage and physical scaling still to be agreed."
        }
      ]
    },
    "actuator-output": {
      "flows": [
        "command",
        "telemetry"
      ],
      "medium": "Firmware-to-actuator boundary",
      "encoding": "Explicit command/status contracts: pending",
      "forward": "Actuation request → actuator assembly",
      "reverse": "Available motor/wheel status → firmware",
      "frequency": "To be defined",
      "signals": [
        {
          "name": "torque request",
          "unit": "N·m",
          "meaning": "Body reaction torque and motor torque must have explicit signs."
        },
        {
          "name": "relative wheel speed",
          "unit": "rad/s",
          "meaning": "Wheel rotation relative to the body."
        }
      ]
    },
    "acq-est": {
      "flows": [
        "data"
      ],
      "medium": "Internal software boundary",
      "encoding": "ImuSample / MagnetometerSample + SampleMeta",
      "forward": "Normalized samples → estimator",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "gyro_rad_s",
          "unit": "rad/s",
          "meaning": "Body-frame angular velocity."
        },
        {
          "name": "specific_force_m_s2",
          "unit": "m/s²",
          "meaning": "Body-frame specific force."
        },
        {
          "name": "field_T",
          "unit": "T",
          "meaning": "Body-frame magnetic field."
        }
      ]
    },
    "est-control": {
      "flows": [
        "data"
      ],
      "medium": "Internal software boundary",
      "encoding": "Prospective source contract 0.2; no delivered S1 types",
      "forward": "Usable attitude estimate → controller",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "quaternion_wxyz",
          "unit": "unitless",
          "meaning": "Prospective estimated Hamilton body-to-world unit quaternion."
        },
        {
          "name": "body angular velocity XYZ",
          "unit": "rad/s",
          "meaning": "Body vector, not Euler derivatives or wheel speeds."
        }
      ]
    },
    "vision-ref": {
      "flows": [
        "data"
      ],
      "medium": "Internal software boundary",
      "encoding": "Adopted timestamped target-bearing/reference strategy",
      "forward": "Target bearing + capture-time attitude -> held Yaw target direction",
      "reverse": null,
      "frequency": "Initial simulated camera 20 Hz with IMU-based tracking between frames",
      "signals": [
        {
          "name": "signed angular error",
          "unit": "rad",
          "meaning": "Logical meaning specified; concrete field/layout pending."
        }
      ]
    },
    "ref-control": {
      "flows": [
        "data"
      ],
      "medium": "Internal software boundary",
      "encoding": "Prospective full-attitude reference semantics; canonical native type not delivered",
      "forward": "Active mode and reference → controller",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "attitude/reference quaternion",
          "unit": "unitless",
          "meaning": "Prospective coherent pointing attitude with explicit inertial/world-up roll reference."
        },
        {
          "name": "body-rate reference XYZ",
          "unit": "rad/s",
          "meaning": "Body vector reference, not independent Euler derivatives."
        }
      ]
    },
    "control-motor": {
      "flows": [
        "command"
      ],
      "medium": "Internal software boundary",
      "encoding": "Body reaction torque -> A*u=-tau_body -> per-wheel limiter; prospective S1 vector contract",
      "forward": "Body torque vector -> three motor-on-wheel torque requests",
      "reverse": null,
      "frequency": "Initial software algorithm profile 100 Hz; physical timing unverified",
      "signals": [
        {
          "name": "body reaction torque XYZ",
          "unit": "N m",
          "meaning": "Body demand maps through A*u=-tau_body in the host demo; physical axes/signs/limits remain unverified."
        }
      ]
    },
    "est-tm": {
      "flows": [
        "data"
      ],
      "medium": "Internal producer-to-aggregator boundary",
      "encoding": "AttitudeEstimate",
      "forward": "Estimate with source/time/validity → telemetry manager",
      "reverse": null,
      "frequency": "To be defined",
      "signals": []
    },
    "tmtc-modes": {
      "flows": [
        "command"
      ],
      "medium": "Internal dispatch boundary",
      "encoding": "Future approved application request",
      "forward": "Accepted future command → reference / mode selection",
      "reverse": null,
      "frequency": "To be defined",
      "signals": []
    },
    "tm-tmtc": {
      "flows": [
        "data"
      ],
      "medium": "Internal snapshot boundary",
      "encoding": "TelemetrySnapshot",
      "forward": "Coherent producer snapshot → TMTC service",
      "reverse": null,
      "frequency": "Initial telemetry max source age 250000 us and usable-only 10 Hz; configurable",
      "signals": [
        {
          "name": "uptime_ms",
          "unit": "ms",
          "meaning": "Application uptime, not sensor acquisition time."
        },
        {
          "name": "attitude",
          "unit": "rad; rad/s",
          "meaning": "Estimate and validity remain explicit internally."
        }
      ]
    },
    "imu-samples": {
      "flows": [
        "data"
      ],
      "medium": "Internal software boundary",
      "encoding": "ImuSample",
      "forward": "Normalized IMU values → shared data contract",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "gyro_rad_s",
          "unit": "rad/s",
          "meaning": "Body-frame angular rate."
        },
        {
          "name": "specific_force_m_s2",
          "unit": "m/s²",
          "meaning": "Body-frame specific force."
        }
      ]
    },
    "mag-samples": {
      "flows": [
        "data"
      ],
      "medium": "Internal software boundary",
      "encoding": "MagnetometerSample",
      "forward": "Normalized magnetic field → shared data contract",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "field_T",
          "unit": "T",
          "meaning": "Body-frame magnetic field."
        }
      ]
    },
    "samples-validation": {
      "flows": [
        "data"
      ],
      "medium": "Internal pure validation boundary",
      "encoding": "AttitudeEstimate + caller-supplied timing",
      "forward": "Attitude and timing context → validity/age check",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "now_us / max_age_us",
          "unit": "µs",
          "meaning": "Caller supplies a common clock domain and age bound."
        }
      ]
    },
    "samples-snapshot": {
      "flows": [
        "data"
      ],
      "medium": "Internal snapshot construction",
      "encoding": "TelemetrySnapshot",
      "forward": "Explicit state and estimate → coherent snapshot",
      "reverse": null,
      "frequency": "To be defined",
      "signals": []
    },
    "transport-codec": {
      "flows": [
        "data"
      ],
      "medium": "Byte-stream / test boundary; no socket supplied by the codec",
      "encoding": "Implemented strict Python integer/finite JSON and bounded ordered NDJSON; no socket or dispatcher",
      "forward": "Received bytes → common-envelope decoder",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "JSON message",
          "unit": "bytes",
          "meaning": "Maximum 1024 JSON bytes excluding the one LF delimiter."
        }
      ]
    },
    "codec-dispatch": {
      "flows": [
        "command"
      ],
      "medium": "Future internal C2 adapter boundary",
      "encoding": "Adopted exact-empty GET_STATUS / strict envelope and direction rules",
      "forward": "Known command request → dispatcher",
      "reverse": null,
      "frequency": "To be defined",
      "signals": []
    },
    "snapshot-dispatch": {
      "flows": [
        "data"
      ],
      "medium": "Internal S1 consumer boundary",
      "encoding": "TelemetrySnapshot",
      "forward": "Current snapshot → status-query logic",
      "reverse": null,
      "frequency": "To be defined",
      "signals": []
    },
    "dispatch-map": {
      "flows": [
        "telemetry"
      ],
      "medium": "Future internal C2 result boundary",
      "encoding": "Accepted ACK then status; negative ACK only for command rejection",
      "forward": "ACK / SYSTEM_STATUS inputs → response mapping",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "ref_seq",
          "unit": "—",
          "meaning": "References the received command seq."
        },
        {
          "name": "accepted",
          "unit": "—",
          "meaning": "Boolean acceptance; not physical completion."
        }
      ]
    },
    "map-transport": {
      "flows": [
        "telemetry"
      ],
      "medium": "Future output-byte boundary",
      "encoding": "UTF-8 JSON / NDJSON v1",
      "forward": "Encoded ACK / status / attitude → transport",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "t_ms",
          "unit": "ms",
          "meaning": "Sender monotonic timestamp; devices are not assumed synchronized."
        }
      ]
    },
    "startup-modes": {
      "flows": [
        "data"
      ],
      "medium": "Local startup diagnostic",
      "encoding": "StartupStatus; not a mutable mode machine",
      "forward": "Standby identity / disabled-actuation diagnostic → application context",
      "reverse": null,
      "frequency": "Logged at startup; not a controller update rate.",
      "signals": []
    },
    "service-adapter": {
      "flows": [
        "command",
        "telemetry"
      ],
      "medium": "Internal hardware-adaptation boundary",
      "encoding": "Future explicit command/status mapping",
      "forward": "Motor request → physical adapter",
      "reverse": "Available status → motor service",
      "frequency": "To be defined",
      "signals": []
    },
    "adapter-moteus": {
      "flows": [
        "command",
        "telemetry"
      ],
      "medium": "CAN-FD; MCP2518FD bridge referenced by the guide",
      "encoding": "moteus command mapping: IDs/scales/timing to be specified",
      "forward": "Commands → moteus",
      "reverse": "Available controller feedback → adapter",
      "frequency": "To be defined",
      "signals": []
    },
    "moteus-wheel": {
      "flows": [
        "physical"
      ],
      "medium": "Electrical / mechanical actuation",
      "encoding": "Not a TMTC message protocol",
      "forward": "Controller drive → motor / reaction wheel",
      "reverse": null,
      "frequency": "To be defined",
      "signals": []
    },
    "wheel-feedback": {
      "flows": [
        "telemetry"
      ],
      "medium": "Functional feedback path; physical source to confirm",
      "encoding": "Future MotorStatus",
      "forward": "Available wheel status → motor service",
      "reverse": null,
      "frequency": "To be defined",
      "signals": [
        {
          "name": "wheel_speed_relative_rad_s [W1,W2,W3]",
          "unit": "rad/s",
          "meaning": "Three relative-to-body wheel spin rates along declared axes; not body XYZ rate or Euler derivatives."
        }
      ]
    },
    "runtime-plant": {
      "flows": [
        "data"
      ],
      "medium": "Simulation orchestration boundary",
      "encoding": "Explicit dt/reset to coupled ThreeWheelPlant; DYN1 scalar regression retained",
      "forward": "Applied motor torque vector / external body torque / dt -> physical quaternion and vector rates",
      "reverse": null,
      "frequency": "Initial RK4 1 ms plant / 100 Hz algorithms / 20 Hz camera; configurable software tests",
      "signals": [
        {
          "name": "dt",
          "unit": "s",
          "meaning": "Explicit positive interval; initial plant test step 0.001 s, configurable."
        }
      ]
    },
    "plant-io": {
      "flows": [
        "data"
      ],
      "medium": "Simulation-only boundary",
      "encoding": "Future simulated measurement interface",
      "forward": "Ground truth → simulated sensor generation",
      "reverse": null,
      "frequency": "To be defined",
      "signals": []
    },
    "io-core": {
      "flows": [
        "data",
        "command"
      ],
      "medium": "Python ctypes -> native C ABI (selected; implementation pending)",
      "encoding": "Versioned fixed-width ABI adapter over canonical S1 types",
      "forward": "Simulated samples → portable algorithms",
      "reverse": "Actuation demand → simulated actuator",
      "frequency": "Synchronous caller-owned time; initial algorithms 100 Hz test setting",
      "signals": [
        {
          "name": "clock_domain",
          "unit": "—",
          "meaning": "Simulation time is explicit and separate from wall time."
        }
      ]
    },
    "runtime-core": {
      "flows": [
        "data"
      ],
      "medium": "Simulation orchestration boundary",
      "encoding": "Adopted versioned C ABI create/destroy/reset/step contract",
      "forward": "Explicit time, references and reset → portable algorithms",
      "reverse": null,
      "frequency": "Explicit simulation scheduling; no wall-clock dependency",
      "signals": []
    },
    "io-runtime": {
      "flows": [
        "data"
      ],
      "medium": "Bounded local scene metadata / Python demo boundary",
      "encoding": "Same-origin HTTP input and synthetic virtual capture; not TMTC or C ABI",
      "forward": "Validated scene/detection events -> Python host orchestration",
      "reverse": null,
      "frequency": "Input freshness <=250 ms; host virtual capture 20 Hz / demo control 100 Hz; clocks explicitly associated",
      "signals": [
        {
          "name": "target direction / detected point",
          "unit": "unitless; pixels",
          "meaning": "Held world direction and timestamped detection metadata; a point does not observe roll."
        }
      ]
    }
  },
  "walkthroughs": [
    {
      "id": "status",
      "title": "Request system status",
      "summary": "Follow the planned firmware GET_STATUS path using the existing external message baseline.",
      "steps": [
        {
          "title": "GS issues the request",
          "view": "system",
          "nodes": [
            "gs",
            "cube"
          ],
          "edges": [
            "gs-cube"
          ],
          "description": "The GS sends exactly empty GET_STATUS data to the selected future TCP/Wi-Fi cube server. Port defaults to 5000 and is configurable; endpoint implementation remains pending.",
          "data": [
            "GET_STATUS.data = {}",
            "Each sender has its own seq and monotonic t_ms."
          ],
          "tasks": [
            "GS-CLIENT",
            "HW-TRANSPORT",
            "C2"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "external",
            "icd",
            "c2"
          ]
        },
        {
          "title": "Decode the common envelope",
          "view": "communications",
          "nodes": [
            "transport",
            "codec"
          ],
          "edges": [
            "transport-codec"
          ],
          "description": "The integrated Python codec implements strict integer/finite/framing rules. The firmware C++ codec/service and canonical S1 integration remain pending; the shared profile is not a C++ implementation.",
          "data": [
            "UTF-8 JSON; one trailing LF",
            "Maximum 1024 JSON bytes excluding LF."
          ],
          "tasks": [
            "TMTC-MIGRATION",
            "TMTC-ENVELOPE",
            "C2"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "protocol",
            "icd"
          ]
        },
        {
          "title": "Interpret the query and obtain state",
          "view": "communications",
          "nodes": [
            "codec",
            "snapshot",
            "dispatcher"
          ],
          "edges": [
            "codec-dispatch",
            "snapshot-dispatch"
          ],
          "description": "The C2 design interprets the request and would consume the S1 snapshot once delivered. The actual S1 API and C2 implementation are pending.",
          "data": [
            "TelemetrySnapshot: mode, uptime and attitude metadata",
            "Do not create duplicate S1 types.",
            "Non-empty object GET_STATUS data / unknown command: negative ACK only; reserved telemetry direction or invalid envelope: close without response."
          ],
          "tasks": [
            "S1",
            "C2"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "c2",
            "contract"
          ]
        },
        {
          "title": "Construct the response",
          "view": "communications",
          "nodes": [
            "dispatcher",
            "wire-mapping",
            "transport"
          ],
          "edges": [
            "dispatch-map",
            "map-transport"
          ],
          "description": "An accepted query returns ACK before SYSTEM_STATUS, with operational mode STANDBY. Command rejection returns only a negative ACK. Attitude availability does not block status. This is implemented in the Python endpoint; native firmware C2 remains pending.",
          "data": [
            "ACK: ref_seq and accepted",
            "SYSTEM_STATUS: mode and uptime_ms"
          ],
          "tasks": [
            "C2"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "c2",
            "external"
          ]
        },
        {
          "title": "Present the result at the GS",
          "view": "system",
          "nodes": [
            "cube",
            "gs"
          ],
          "edges": [
            "gs-cube"
          ],
          "description": "The planned GS displays no attitude until a valid packet in the current connection, stale at >=500 ms of local receive age, and disconnected on close. Reconnect clears current availability.",
          "data": [
            "Usable-only publication opportunity 10 Hz; max source age 250000 us, configurable.",
            "Publication, body control, acquisition and GS receive clocks are distinct."
          ],
          "tasks": [
            "GS-CLIENT",
            "HW-TRANSPORT",
            "C2"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "external",
            "icd",
            "c2"
          ]
        }
      ]
    },
    {
      "id": "measurement",
      "title": "Follow an attitude measurement",
      "summary": "From inertial sensing to a future GS telemetry display.",
      "steps": [
        {
          "title": "Acquire physical measurements",
          "view": "cube",
          "nodes": [
            "inertial",
            "firmware"
          ],
          "edges": [
            "sensor-input"
          ],
          "description": "Future sensor adapters acquire measurements with explicit units, frame, acquisition time and validity.",
          "data": [
            "Angular rate: rad/s; specific force: m/s²",
            "Field: T; hardware mapping still requires verification."
          ],
          "tasks": [
            "SENSORS"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "contract",
            "context"
          ]
        },
        {
          "title": "Estimate the body attitude",
          "view": "firmware",
          "nodes": [
            "acquisition",
            "estimator"
          ],
          "edges": [
            "acq-est"
          ],
          "description": "Normalized samples feed the future estimator. Simulated ground truth must not silently replace estimator input.",
          "data": [
            "Prospective unit quaternion and body XYZ angular velocity, with canonical source/time/validity.",
            "Host physical truth is not an estimator. Scalar Yaw is a separately checked regression/projection."
          ],
          "tasks": [
            "S1",
            "ESTIMATION"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "contract",
            "architecture"
          ]
        },
        {
          "title": "Aggregate a coherent estimate",
          "view": "firmware",
          "nodes": [
            "estimator",
            "telemetry"
          ],
          "edges": [
            "est-tm"
          ],
          "description": "The estimate reaches the telemetry producer/aggregator. Missing data is not a valid zero measurement.",
          "data": [
            "SampleMeta preserves source, clock domain and validity."
          ],
          "tasks": [
            "S1",
            "ESTIMATION"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "contract",
            "architecture"
          ]
        },
        {
          "title": "Map internal state to telemetry",
          "view": "firmware",
          "nodes": [
            "telemetry",
            "tmtc"
          ],
          "edges": [
            "tm-tmtc"
          ],
          "description": "The future publisher maps approved fields to the external contract. Internal validity/source metadata is not automatically added to JSON.",
          "data": [
            "Prospective full attitude maps to ATTITUDE_3D_DATA; legacy Euler-Yaw derivative is independent.",
            "Omit unusable data; initial publisher maximum age 250000 us is caller supplied."
          ],
          "tasks": [
            "S1",
            "C2"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "contract",
            "external"
          ]
        },
        {
          "title": "Deliver and display attitude",
          "view": "system",
          "nodes": [
            "cube",
            "gs"
          ],
          "edges": [
            "gs-cube"
          ],
          "description": "The selected TCP/Wi-Fi endpoint would deliver usable attitude; the GS applies its local >=500 ms stale threshold and resets availability on reconnect. No live data or physical execution is established here.",
          "data": [
            "Wire angle: rad; body angular rate: rad/s",
            "No live data is generated by this walkthrough."
          ],
          "tasks": [
            "HW-TRANSPORT",
            "GS-CLIENT"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "external",
            "icd"
          ]
        }
      ]
    },
    {
      "id": "pointing",
      "title": "Understand visual pointing",
      "summary": "Follow the planned target-to-actuation control chain.",
      "steps": [
        {
          "title": "Capture the target scene",
          "view": "cube",
          "nodes": [
            "camera",
            "firmware"
          ],
          "edges": [
            "camera-input"
          ],
          "description": "Host webcam/replay and virtual-camera code exist separately. This walkthrough describes the prospective onboard chain, still requiring camera acceptance, calibrated geometry and canonical S1.",
          "data": [
            "Implemented host virtual capture defaults to 160x120 at 20 Hz; external acquisition preserves aspect ratio.",
            "Onboard format/exposure/lifetime and measured intrinsics/mounting remain separate acceptance work."
          ],
          "tasks": [
            "HOST-VISION",
            "VISION"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "contract",
            "context"
          ]
        },
        {
          "title": "Detect the target and select a reference",
          "view": "firmware",
          "nodes": [
            "vision",
            "modes"
          ],
          "edges": [
            "vision-ref"
          ],
          "description": "The adopted strategy combines signed target bearing with capture-time estimated full-attitude to update the same held target direction. IMU estimates track motion between images; pixel/body signs require calibration. Use full capture-time attitude; a point does not observe roll.",
          "data": [
            "Lost target differs from zero error. Hold the last direction while inertial estimates and actuator limits remain usable.",
            "Test 2 s occlusion/degraded hold and limited reacquisition; unusable inertial state requests the defined disabled/fault transition."
          ],
          "tasks": [
            "VISION",
            "YAW-CONTROL"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions11",
            "webcam3d",
            "decisions",
            "icd02",
            "contract-current",
            "architecture",
            "contract"
          ]
        },
        {
          "title": "Supply the active reference",
          "view": "firmware",
          "nodes": [
            "modes",
            "controller"
          ],
          "edges": [
            "ref-control"
          ],
          "description": "Reference/mode selection supplies one coherent input to the future controller. Use full capture-time attitude; a point does not observe roll.",
          "data": [
            "Full pointing/reference attitude and body-rate vector; explicit inertial/world-up roll reference."
          ],
          "tasks": [
            "YAW-CONTROL"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions11",
            "webcam3d",
            "decisions",
            "icd02",
            "contract-current",
            "architecture",
            "contract"
          ]
        },
        {
          "title": "Provide estimated feedback",
          "view": "firmware",
          "nodes": [
            "estimator",
            "controller"
          ],
          "edges": [
            "est-control"
          ],
          "description": "The controller also needs a usable estimate of body attitude/rate. This is not wheel-speed feedback. Use full capture-time attitude; a point does not observe roll.",
          "data": [
            "Prospective quaternion and body XYZ angular velocity under source contract 0.2.",
            "Canonical estimated-state validity and sample age remain required; host ideal state is not S1."
          ],
          "tasks": [
            "ESTIMATION",
            "YAW-CONTROL"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions11",
            "webcam3d",
            "decisions",
            "icd02",
            "contract-current",
            "contract",
            "architecture"
          ]
        },
        {
          "title": "Compute the actuation request",
          "view": "firmware",
          "nodes": [
            "controller",
            "motor-service"
          ],
          "edges": [
            "control-motor"
          ],
          "description": "The future full-attitude controller requests body reaction torque; Motor Command & Status converts sign once to motor-on-wheel torque. Gains, limits and physical calibration remain pending. Use full capture-time attitude; a point does not observe roll.",
          "data": [
            "Body reaction torque and motor torque have opposite signs in the ideal aligned case."
          ],
          "tasks": [
            "YAW-CONTROL",
            "ACTUATION"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions11",
            "webcam3d",
            "decisions",
            "icd02",
            "contract-current",
            "contract",
            "external"
          ]
        },
        {
          "title": "Map the request to three wheels",
          "view": "actuation",
          "nodes": [
            "motor-service",
            "motor-adapter",
            "moteus",
            "wheel"
          ],
          "edges": [
            "service-adapter",
            "adapter-moteus",
            "moteus-wheel"
          ],
          "description": "The future physical CAN-FD/moteus adapters must implement verified three-wheel signs/scales and feedback. The Python demo allocation and soft wheel guard do not validate these devices.",
          "data": [
            "Disabled drive differs from a zero-torque request.",
            "Actual scales, feedback and hardware limits must be verified."
          ],
          "tasks": [
            "ACTUATION"
          ],
          "sources": [
            "icd03",
            "contract3d",
            "decisions",
            "icd02",
            "contract-current",
            "external",
            "context"
          ]
        }
      ],
      "description": " Three-wheel successor: a point determines direction only; world-up/inertial state supplies roll. Host demo is not Cube_Firmware/SIL."
    },
    {
      "id": "host-demo",
      "title": "Follow the implemented host demonstration",
      "summary": "Integrated code path, explicitly separate from future portable/onboard algorithms.",
      "steps": [
        {
          "title": "Receive host scene / virtual detections",
          "view": "simulation",
          "nodes": [
            "sim-io",
            "sim-runtime"
          ],
          "edges": [
            "io-runtime"
          ],
          "description": "Browser webcam/replay sends detection metadata, not images; synthetic virtual capture runs separately. Bounded events feed the Python host loop, not the missing native core.",
          "tasks": [
            "HOST-VISION",
            "SIM-3D-DEMO"
          ],
          "data": [
            "A point defines two angular DOF; world-up/ideal state supplies roll.",
            "Capture/receipt/simulation clocks are associated explicitly; real exposure calibration is not proven."
          ],
          "sources": [
            "webcam3d",
            "plant3d",
            "level0",
            "icd03"
          ]
        },
        {
          "title": "Drive the ideal coupled plant",
          "view": "simulation",
          "nodes": [
            "sim-runtime",
            "dynamics"
          ],
          "edges": [
            "runtime-plant"
          ],
          "description": "Python demonstration PD and torque allocation drive ThreeWheelPlant; only integration updates physical pose. Gains/limits/mounting/inertias are hypothetical.",
          "tasks": [
            "SIM-3D-DEMO",
            "PLANT"
          ],
          "data": [
            "1 ms host integration grid; 100 Hz demo control; retained backlog after host delays.",
            "Per-motor torque limits and a soft speed guard are not physical acceptance or a guaranteed speed bound."
          ],
          "sources": [
            "webcam3d",
            "plant3d",
            "level0",
            "icd03"
          ]
        },
        {
          "title": "Produce virtual feedback and diagnostics",
          "view": "simulation",
          "nodes": [
            "dynamics",
            "sim-io"
          ],
          "edges": [
            "plant-io"
          ],
          "description": "Full physical quaternion drives the synthetic image and ideal capture-pose feedback. Ground truth remains labelled and is not silently counted as estimated S1 state.",
          "tasks": [
            "PLANT",
            "HOST-VISION",
            "SIM-3D-DEMO"
          ],
          "data": [
            "Virtual camera defaults to 160x120 at 20 Hz.",
            "Loss/stale/stop holds the last direction; re-acquisition passes through a reference limiter."
          ],
          "sources": [
            "webcam3d",
            "plant3d",
            "level0",
            "icd03"
          ]
        },
        {
          "title": "Publish host telemetry; identify the GS gap",
          "view": "system",
          "nodes": [
            "simulator",
            "gs"
          ],
          "edges": [
            "gs-sim"
          ],
          "description": "The integrated endpoint publishes validated host telemetry and is tested with automated loopback clients. The actual Ground Station application is still a README-only scope.",
          "tasks": [
            "SIM-ENDPOINT",
            "SIM-3D-DEMO",
            "GS-CLIENT"
          ],
          "data": [
            "webcam3d publishes independent full attitude and a separately checked legacy projection.",
            "Default CLI TCP/HTTP: 5000/8000; Windows launcher: 5002/8002. No image channel or new GS control command is added."
          ],
          "sources": [
            "webcam3d",
            "plant3d",
            "level0",
            "icd03"
          ]
        }
      ]
    }
  ],
  "glossary": {
    "codec": {
      "title": "Codec",
      "short": "Converts a message between data structures and bytes.",
      "detail": "The shared Python codec enforces strict integer bounds, finite JSON numbers and bounded ordered NDJSON framing. The separate ICD 0.3 application validator checks quaternion/body-rate/wheel vectors. Host conformance tests do not deliver the C++/embedded or GS consumers. The codec does not create a socket or execute a command; those belong to the endpoint.",
      "blocks": [
        "codec"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "icd",
        "protocol"
      ]
    },
    "dispatcher": {
      "title": "Command dispatcher",
      "short": "Chooses how an interpreted request is handled.",
      "detail": "Python host endpoint dispatch is implemented. Native firmware C2 dispatch remains pending canonical S1; sharing the protocol does not deliver that C++ service.",
      "blocks": [
        "dispatcher"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "c2"
      ]
    },
    "snapshot": {
      "title": "Snapshot",
      "short": "A coherent set of state values supplied to a consumer.",
      "detail": "Prospective canonical S1 snapshots group full attitude, relative wheel feedback, mode and uptime with explicit metadata. Python-local scenario/diagnostic records already exist but are not canonical firmware S1.",
      "blocks": [
        "snapshot",
        "telemetry"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "contract"
      ]
    },
    "telemetry": {
      "title": "Telemetry",
      "short": "Information sent from the endpoint to the Ground Station.",
      "detail": "Host telemetry includes SYSTEM_STATUS, legacy ATTITUDE_DATA and selected ATTITUDE_3D_DATA. Full pose can remain usable when Euler-Yaw projection is singular; GS application adoption remains pending.",
      "blocks": [
        "telemetry",
        "gs"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "external"
      ]
    },
    "telecommand": {
      "title": "Telecommand",
      "short": "A request sent by the Ground Station to an endpoint.",
      "detail": "GET_STATUS is the initial status query. Additional motor or reference commands need an agreed contract before use.",
      "blocks": [
        "gs",
        "dispatcher"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "external"
      ]
    },
    "ndjson": {
      "title": "NDJSON",
      "short": "One JSON message per line.",
      "detail": "Each frame is UTF-8 JSON terminated by one LF. The current protocol limits JSON bytes to 1024 excluding that delimiter. Pretty-printed multi-line JSON is not a single NDJSON frame.",
      "blocks": [
        "codec",
        "transport"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "icd"
      ]
    },
    "body-rate": {
      "title": "Body angular velocity",
      "short": "The three-component angular velocity of the body, distinct from Euler derivatives and wheel spin.",
      "detail": "Body angular velocity XYZ is not the derivative of Euler angles. The webcam3d legacy yaw_rate is an Euler-Yaw projection derivative; body-Z equality holds only for the aligned DYN1 case. Wheel-relative spin is a separate vector.",
      "blocks": [
        "estimator",
        "controller"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "contract"
      ]
    },
    "wheel-speed": {
      "title": "Relative wheel speed",
      "short": "How fast the wheel rotates relative to the cube body.",
      "detail": "Each wheel spin is relative to the body along its declared mounting axis. Absolute axial spin adds the body-rate projection on that axis; it is not an Euler-Yaw derivative.",
      "blocks": [
        "wheel",
        "motor-service"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "contract"
      ]
    },
    "validity": {
      "title": "Sample validity",
      "short": "Whether a stored value is available and usable as a measurement.",
      "detail": "Numeric storage can contain zero while validity is Unavailable. Consumers also check finite values, clock domain and sample age.",
      "blocks": [
        "samples",
        "validation"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "contract"
      ]
    },
    "clock-domain": {
      "title": "Clock domain",
      "short": "The time reference that gives a timestamp its meaning.",
      "detail": "Simulation time and local monotonic time cannot be compared without a defined relationship. Sender t_ms, application uptime and sample acquisition time are distinct.",
      "blocks": [
        "samples",
        "snapshot"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "contract",
        "icd"
      ]
    },
    "driver": {
      "title": "Device driver / adapter",
      "short": "The boundary between device operations and software data.",
      "detail": "The planned adapters acquire or command hardware and normalize its values. Portable algorithm code stays separate from device/framework dependencies.",
      "blocks": [
        "acquisition",
        "motor-adapter"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "architecture",
        "foundation"
      ]
    },
    "service": {
      "title": "Service",
      "short": "A software responsibility that processes or provides information.",
      "detail": "Examples include acquisition, telemetry aggregation, command dispatch and motor command/status. A service may contain portable logic and use separate I/O adapters.",
      "blocks": [
        "tmtc",
        "telemetry"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "architecture"
      ]
    },
    "abi": {
      "title": "ABI / native bridge",
      "short": "The concrete calling and data boundary between compiled components.",
      "detail": "The adopted SIL bridge uses a versioned C ABI in a native C++17 library called by Python ctypes. Layout/version/size, ownership, error codes, instance isolation, reset and explicit step timing must be implemented and tested; canonical S1 C++ types remain authoritative.",
      "blocks": [
        "portable-core",
        "sim-runtime"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "external"
      ]
    },
    "sil": {
      "title": "SIL",
      "short": "Software-in-the-Loop: reusable algorithm code tested with a simulated system.",
      "detail": "A native C1 startup smoke test alone is not a controller SIL demonstration. The plant, inputs, algorithm execution and results need the corresponding evidence.",
      "blocks": [
        "portable-core",
        "simulator"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "context",
        "external"
      ]
    },
    "pil": {
      "title": "PIL",
      "short": "Processor-in-the-Loop: firmware on the real processor coupled to simulation.",
      "detail": "Cross-compiling a firmware image does not establish physical processor execution or timing.",
      "blocks": [
        "firmware",
        "simulator"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "context",
        "foundation"
      ]
    },
    "reaction-torque": {
      "title": "Reaction torque",
      "short": "The torque response on the cube when the wheel is driven.",
      "detail": "In the coupled host model, motor allocation solves A*u=-tau_body; wheel axes and inertia conventions are explicit. Measured mounting/signs and physical actuator limits still need acceptance.",
      "blocks": [
        "wheel",
        "controller"
      ],
      "sources": [
        "decisions",
        "contract-current",
        "contract",
        "external"
      ]
    },
    "quaternion": {
      "title": "Quaternion",
      "short": "A four-component orientation with explicit convention.",
      "detail": "Here wxyz is Hamilton scalar-first, body to world; q and -q are the same rotation. Unit norm is checked. Euler display/projection can be singular while full orientation remains usable.",
      "blocks": [
        "dynamics",
        "snapshot"
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "icd03"
      ]
    },
    "ground-truth": {
      "title": "Ground truth",
      "short": "The physical state of the selected mathematical model.",
      "detail": "Host ideal-state feedback and quaternion rendering use simulated physical truth, not an IMU estimate or calibrated hardware measurement. Model tests and hypothetical parameters do not establish physical identification.",
      "blocks": [
        "dynamics",
        "sim-io",
        "estimator"
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "icd03"
      ]
    },
    "world-up": {
      "title": "Point direction and world-up roll",
      "short": "A point provides two angular constraints, not roll.",
      "detail": "The host demo chooses world-up/zero Euler roll using ideal physical state for the third reference. The point alone does not observe rotation about its line of sight; real inertial/camera calibration and pole behavior need separate evidence.",
      "blocks": [
        "vision",
        "camera",
        "controller"
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "icd03"
      ]
    },
    "soft-guard": {
      "title": "Soft wheel-speed guard",
      "short": "A demonstration limiter rather than a hard speed guarantee.",
      "detail": "The host suppresses motor torque that would further accelerate an already fast wheel. Coupled dynamics can still exceed the guard; diagnostics report this without clipping physical state. This is not a hardware safety proof.",
      "blocks": [
        "wheel",
        "sim-runtime"
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "icd03"
      ]
    }
  },
  "scopeLabels": {
    "C1": "C1 startup only",
    "TMTC-ENVELOPE": "Strict Python envelope/NDJSON codec",
    "SIM-ENDPOINT": "Host TCP/dashboard only",
    "PLANT": "Ideal Python model only",
    "SIM-3D-DEMO": "Python 3D host demo only",
    "HOST-VISION": "Host detector / virtual camera",
    "APP-LAUNCHERS": "Windows launchers"
  },
  "contextScopes": {
    "cube": {
      "task": "C1",
      "label": "Firmware startup code only",
      "description": "Only nested C1 startup code is implemented in this physical-cube context; no complete hardware cube operation is established."
    },
    "camera": {
      "task": "HOST-VISION",
      "label": "Host webcam/replay code only",
      "description": "This camera role has implemented host input code. Physical/onboard camera identity, calibration, exposure timing and acceptance remain unverified."
    },
    "dispatcher": {
      "task": "SIM-ENDPOINT",
      "label": "Python dispatch only",
      "description": "Python endpoint dispatch is implemented. The corresponding native C2 dispatcher/S1 integration is still pending."
    },
    "wire-mapping": {
      "task": "SIM-ENDPOINT",
      "label": "Python host encoding only",
      "description": "Python host wire mapping is implemented. The native/firmware mapping still needs canonical S1 and its own conformance evidence."
    }
  },
  "nextDemonstration": {
    "title": "Integrate canonical S1 before native C2 / J1",
    "description": "The integrated host demonstration is already available. The next documented firmware path is canonical S1 delivery and C1/S1 integration, followed by native command handling and the selected C ABI/ctypes bridge. GS application and calibrated hardware remain separate gaps.",
    "tasks": [
      "S1",
      "C1-S1",
      "C2",
      "SIM-BRIDGE",
      "GS-CLIENT"
    ],
    "sources": [
      "contract3d",
      "foundation",
      "webcam3d",
      "icd03"
    ]
  },
  "blockTerms": {
    "codec": [
      "codec",
      "ndjson"
    ],
    "dispatcher": [
      "dispatcher",
      "telecommand"
    ],
    "snapshot": [
      "snapshot",
      "clock-domain"
    ],
    "telemetry": [
      "snapshot",
      "telemetry"
    ],
    "samples": [
      "validity",
      "clock-domain"
    ],
    "validation": [
      "validity"
    ],
    "estimator": [
      "body-rate"
    ],
    "controller": [
      "body-rate",
      "reaction-torque"
    ],
    "wheel": [
      "wheel-speed",
      "reaction-torque",
      "soft-guard"
    ],
    "motor-service": [
      "wheel-speed"
    ],
    "portable-core": [
      "abi",
      "sil"
    ],
    "simulator": [
      "sil",
      "pil"
    ],
    "firmware": [
      "driver",
      "service",
      "pil"
    ],
    "acquisition": [
      "driver"
    ],
    "tmtc": [
      "service",
      "telecommand"
    ],
    "transport": [
      "ndjson"
    ],
    "dynamics": [
      "quaternion",
      "ground-truth"
    ],
    "sim-io": [
      "ground-truth",
      "world-up"
    ],
    "camera": [
      "world-up",
      "ground-truth"
    ],
    "vision": [
      "world-up"
    ],
    "sim-runtime": [
      "soft-guard",
      "ground-truth"
    ]
  },
  "adoptedProfile": {
    "initialWireMode": "STANDBY",
    "wireIntegerMax": 9007199254740991,
    "protocolVersion": 1,
    "targetIcdRevision": "0.2",
    "telemetryPeriodUs": 100000,
    "telemetryMaxSampleAgeUs": 250000,
    "gsStaleAfterMs": 500,
    "plantStepUs": 1000,
    "algorithmStepUs": 10000,
    "simulatedCameraPeriodUs": 50000,
    "tcpDefaultPort": 5000,
    "numericProfileMeaning": "configurable initial software test profile; not measured target capabilities or hardware operating limits"
  },
  "successorProfile": {
    "initialWireMode": "STANDBY",
    "wireIntegerMax": 9007199254740991,
    "protocolVersion": 1,
    "targetIcdRevision": "0.3",
    "telemetryPeriodUs": 100000,
    "telemetryMaxSampleAgeUs": 250000,
    "gsStaleAfterMs": 500,
    "plantStepUs": 1000,
    "algorithmStepUs": 10000,
    "simulatedCameraPeriodUs": 50000,
    "tcpDefaultPort": 5000,
    "numericProfileMeaning": "configurable initial software test profile; not measured target capabilities or hardware operating limits",
    "wheelCount": 3,
    "attitudeRepresentation": "Hamilton wxyz body-to-world quaternion"
  },
  "historicalNextDemonstration": {
    "title": "GS–Simulator status exchange",
    "description": "Implement ICD 0.2 consumer migration and the planned GS/Simulator endpoints: STANDBY, ACK/status transaction and usable-only identified test telemetry with explicit no-data/stale/reconnect behavior. This is a documented direction, not a delivered capability or deadline.",
    "tasks": [
      "TMTC-MIGRATION",
      "GS-CLIENT",
      "SIM-ENDPOINT"
    ],
    "sources": [
      "decisions",
      "icd02",
      "icd",
      "external",
      "context"
    ]
  }
};
