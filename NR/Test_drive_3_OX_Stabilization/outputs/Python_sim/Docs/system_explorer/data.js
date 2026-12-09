window.ADCS = {
  "nodes": {
    "gs": {
      "id": "gs",
      "name": "Ground Station",
      "subtitle": "Supervision · commands · records",
      "icon": "▤",
      "status": "planned",
      "owner": "Ground Station",
      "description": "Planned Python application for supervising experiments, sending commands and displaying telemetry. A PyQt5 interface is a documented intention; this checkout contains the GS README.",
      "inputs": [
        "ACK, SYSTEM_STATUS and legacy ATTITUDE_DATA; additive ATTITUDE_3D_DATA adoption is planned for the GS client."
      ],
      "outputs": [
        "GET_STATUS; future references depend on the ICD."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "gs",
        "icd"
      ],
      "view": "communications",
      "home": "system",
      "note": "No-data until the first valid packet per connection; stale at local receive age >=500 ms; disconnected on close; reconnect clears current availability. Operational UI remains pending."
    },
    "cube": {
      "id": "cube",
      "name": "ADCS cube",
      "subtitle": "Three-wheel full attitude; autonomous firmware planned. Host demo is separate.",
      "icon": "◈",
      "status": "planned",
      "owner": "Project team",
      "description": "Three supplied reaction wheels are user-confirmed. Full rigid-body rotation and pointing are intended; actual mounting and calibration remain unverified.",
      "inputs": [
        "Visual target, measurements and GS requests."
      ],
      "outputs": [
        "Full three-dimensional body rotation and telemetry; legacy Yaw projection retained."
      ],
      "sources": [
        "decisions11",
        "plant3d",
        "webcam3d",
        "contract3d",
        "context",
        "architecture"
      ],
      "view": "cube",
      "home": "system"
    },
    "simulator": {
      "id": "simulator",
      "name": "Cube Simulator",
      "subtitle": "Level 0 endpoint / full 3D host demo",
      "icon": "▧",
      "status": "implemented",
      "owner": "Cube Simulator",
      "description": "Integrated host TCP/NDJSON endpoint, local dashboard and opt-in ideal dynamics/three-wheel pointing demonstration. This is a partial simulator delivery: native portable algorithms, S1, real GS integration and physical validation remain pending.",
      "inputs": [
        "GS commands, dynamic model and actuation requests."
      ],
      "outputs": [
        "Telemetry and simulated samples."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "sim",
        "external"
      ],
      "view": "simulation",
      "home": "system"
    },
    "dynamics": {
      "id": "dynamics",
      "name": "Dynamics model",
      "subtitle": "Coupled quaternion / three wheels",
      "icon": "∿",
      "status": "implemented",
      "owner": "Dynamics Model",
      "description": "Integrated ideal mathematical models: coupled quaternion/three-wheel rigid-body dynamics plus DYN1 scalar regression. Momentum, rotation, work/energy and refinement tests use hypothetical parameters. Measured mounting/inertia/calibration remain PLANT-ID work.",
      "inputs": [
        "Applied per-wheel motor torque and external body torque in N m; configured inertia tensor and wheel axes."
      ],
      "outputs": [
        "Full physical quaternion, body rates, relative/absolute wheel rates, momentum and energy; DYN1 scalar regression."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "external",
        "context"
      ],
      "home": "system",
      "note": "Plant ground truth and estimated attitude have different roles."
    },
    "target": {
      "id": "target",
      "name": "Visual target",
      "subtitle": "Reference observed by the camera",
      "icon": "◎",
      "status": "planned",
      "owner": "System / experimental scene",
      "description": "High-contrast target used as the visual pointing reference. Target detection and conversion into angular error belong to the vision chain.",
      "inputs": [
        "Position and motion in the scene."
      ],
      "outputs": [
        "Target image observed by the camera."
      ],
      "sources": [
        "context"
      ],
      "home": "system"
    },
    "firmware": {
      "id": "firmware",
      "name": "ESP32-S3 firmware",
      "subtitle": "Drivers → services → applications",
      "icon": "▦",
      "status": "implemented",
      "owner": "Control + Sensing",
      "description": "The integrated C1 foundation starts, logs its identity and stays in Standby. The functional modules in this view describe planned development rather than capabilities already executed.",
      "inputs": [
        "Future samples, motor status and interpreted requests."
      ],
      "outputs": [
        "Startup diagnostics; future actuation and telemetry."
      ],
      "sources": [
        "foundation",
        "architecture"
      ],
      "view": "firmware",
      "home": "cube",
      "note": "Native verification and ESP32-S3 compilation are documented for C1. This foundation has no physical-board execution, network endpoint or controller implementation."
    },
    "inertial": {
      "id": "inertial",
      "name": "Inertial sensors",
      "subtitle": "IMU + magnetometer",
      "icon": "⌁",
      "status": "planned",
      "owner": "Sensing",
      "description": "Acquisition chain for angular velocity, specific force and magnetic field. The guide refers to MPU-6050 and LIS3MDL; devices, wiring and calibration require physical confirmation.",
      "inputs": [
        "Body motion and magnetic field."
      ],
      "outputs": [
        "Normalized measurements for consumers."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "context",
        "contract"
      ],
      "view": "sensing",
      "home": "cube"
    },
    "camera": {
      "id": "camera",
      "name": "Camera / vision",
      "subtitle": "Image → target → visual error",
      "icon": "◉",
      "status": "planned",
      "owner": "Sensing / Vision",
      "description": "Host webcam/replay acquisition code and synthetic virtual capture are implemented in a separate host scope. Onboard camera identity, intrinsics, mounting, exposure timing and adapter acceptance remain unverified; host callbacks are not measured exposure timestamps.",
      "inputs": [
        "Scene light and capture time."
      ],
      "outputs": [
        "Target observation, validity and angular error."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "context",
        "architecture",
        "contract"
      ],
      "home": "cube",
      "note": "External webcam frames stay in the browser; only detections/timing metadata enter local HTTP. Synthetic virtual images default to 160x120 at 20 Hz. Neither is proof of onboard camera acceptance."
    },
    "actuator": {
      "id": "actuator",
      "name": "Actuation assembly",
      "subtitle": "Per-wheel requests / feedback",
      "icon": "⚙",
      "status": "planned",
      "owner": "Control / Actuation",
      "description": "Chain converting an actuation request into a physical controller command and monitoring available motor/wheel status.",
      "inputs": [
        "Explicit actuation request."
      ],
      "outputs": [
        "Wheel motion and available feedback."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "architecture",
        "external"
      ],
      "view": "actuation",
      "home": "cube"
    },
    "battery": {
      "id": "battery",
      "name": "Battery / ADC",
      "subtitle": "Power and measured voltage",
      "icon": "▰",
      "status": "planned",
      "owner": "Sensing / electrical integration",
      "description": "The battery supplies power. ADC measurement is the planned voltage-monitoring path; the guide gives a 22.2 V / 6S reference, without hardware validation in this edition.",
      "inputs": [
        "Physical voltage through input conditioning still to be specified."
      ],
      "outputs": [
        "Voltage, time and validity in a future BatteryStatus."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "context",
        "contract"
      ],
      "home": "cube",
      "note": "Scaling, input protection and operational thresholds remain to be defined."
    },
    "acquisition": {
      "id": "acquisition",
      "name": "Sensor acquisition",
      "subtitle": "Drivers and normalization",
      "icon": "⌁",
      "status": "planned",
      "owner": "Sensing",
      "description": "Acquires measurements and applies documented conversions into internal units and frames. Calibration ownership must prevent duplicate correction.",
      "inputs": [
        "Sensor-adapter samples."
      ],
      "outputs": [
        "Normalized ImuSample and MagnetometerSample."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "architecture",
        "contract"
      ],
      "view": "sensing",
      "home": "firmware"
    },
    "estimator": {
      "id": "estimator",
      "name": "Attitude estimation",
      "subtitle": "Yaw and body angular rate",
      "icon": "∿",
      "status": "planned",
      "owner": "Sensing",
      "description": "Prospective onboard full quaternion/body-rate estimator. Canonical S1 types and calibrated IMU/camera inputs are not delivered; ideal physical state in the host demo is ground truth, not an estimate.",
      "inputs": [
        "Valid measurements, time and algorithm state."
      ],
      "outputs": [
        "Prospective canonical unit quaternion, body XYZ angular velocity and source/time/validity metadata."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "architecture",
        "contract"
      ],
      "home": "firmware"
    },
    "vision": {
      "id": "vision",
      "name": "Image processing",
      "subtitle": "Point direction / capture time",
      "icon": "◎",
      "status": "planned",
      "owner": "Sensing / Vision",
      "description": "Host point detectors and virtual-camera processing are implemented. The prospective onboard chain still needs calibrated geometry, canonical S1 capture-time attitude and platform validation. A point gives two angular DOF; world-up supplies roll in the ideal host demo.",
      "inputs": [
        "Frames with defined capture time, format and lifetime."
      ],
      "outputs": [
        "Future VisualObservation with validity and angular error."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "architecture",
        "contract"
      ],
      "home": "firmware"
    },
    "modes": {
      "id": "modes",
      "name": "References and modes",
      "subtitle": "Active reference selection",
      "icon": "◇",
      "status": "planned",
      "owner": "Control",
      "description": "Future reference-selection logic and response to data/actuator conditions. C1 contains only the Standby diagnostic, without a mutable state machine.",
      "inputs": [
        "Accepted requests, visual observation and system conditions."
      ],
      "outputs": [
        "Mode and a coherent controller reference."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "foundation",
        "architecture",
        "contract"
      ],
      "view": "control",
      "home": "firmware"
    },
    "controller": {
      "id": "controller",
      "name": "Attitude / rate control",
      "subtitle": "Quaternion error / body XYZ rate",
      "icon": "⊕",
      "status": "planned",
      "owner": "Control + Dynamics",
      "description": "Future portable/onboard attitude control is not delivered. A separate Python host PD demonstration uses ideal quaternion/body rate and hypothetical gains/limits. It does not establish C++ reuse, embedded timing or control on hardware.",
      "inputs": [
        "Active reference and usable AttitudeEstimate."
      ],
      "outputs": [
        "Actuation request with explicit physical meaning."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "architecture",
        "external"
      ],
      "view": "control",
      "home": "firmware",
      "note": "Body XYZ angular velocity, legacy Euler-Yaw derivative and per-wheel relative spin are distinct quantities."
    },
    "motor-service": {
      "id": "motor-service",
      "name": "Motor command and status",
      "subtitle": "Actuation conversion and feedback",
      "icon": "⚙",
      "status": "planned",
      "owner": "Control",
      "description": "Boundary preserving request meaning while adapting it to actual moteus capabilities. Mode selection must not depend on ambiguous numeric fields.",
      "inputs": [
        "Future WheelCommand and adapter status."
      ],
      "outputs": [
        "Actuator command and future MotorStatus."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "architecture",
        "contract",
        "external"
      ],
      "view": "actuation",
      "home": "firmware"
    },
    "tmtc": {
      "id": "tmtc",
      "name": "TMTC service",
      "subtitle": "Envelope · codec · dispatcher",
      "icon": "⇄",
      "status": "planned",
      "owner": "Control",
      "description": "C2 proposes interpreting requests and constructing responses from the S1 snapshot. The existing Python codec is not a C++ TMTC service or a TCP endpoint.",
      "inputs": [
        "Transport/test bytes and a typed snapshot."
      ],
      "outputs": [
        "Interpreted request and encoded responses."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "c2",
        "icd",
        "external"
      ],
      "view": "communications",
      "home": "firmware"
    },
    "telemetry": {
      "id": "telemetry",
      "name": "Telemetry management",
      "subtitle": "Producer snapshots",
      "icon": "▤",
      "status": "planned",
      "owner": "Sensing; wire mapping by Control",
      "description": "Aggregates data through coherent snapshots. Sensing supplies values and validity; Control performs external protocol mapping and encoding.",
      "inputs": [
        "Explicitly supplied estimate, mode and uptime."
      ],
      "outputs": [
        "TelemetrySnapshot for consumers."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "architecture",
        "contract"
      ],
      "home": "firmware",
      "note": "Do not poll peripherals directly for every outgoing message."
    },
    "startup": {
      "id": "startup",
      "name": "C1 foundation",
      "subtitle": "Startup and Standby diagnostics",
      "icon": "⏻",
      "status": "implemented",
      "owner": "Control",
      "description": "startup_status() supplies Cube ADCS identity, version 0.1.0-c1, contract 0.1, Standby and actuation_enabled=false. app_main logs diagnostics and waits cooperatively.",
      "inputs": [
        "Application startup."
      ],
      "outputs": [
        "Local identity and initial-state diagnostics."
      ],
      "sources": [
        "foundation",
        "c1"
      ],
      "home": "control",
      "note": "C1 has no actuation-enable method or application sensor, motor or network initialization."
    },
    "imu-driver": {
      "id": "imu-driver",
      "name": "IMU adapter",
      "subtitle": "MPU-6050 · guide reference",
      "icon": "⌁",
      "status": "planned",
      "owner": "Sensing",
      "description": "Future IMU acquisition adapter. Results must be normalized into the body frame and contract units.",
      "inputs": [
        "Device readings and configuration."
      ],
      "outputs": [
        "gyro_rad_s and specific_force_m_s2 with SampleMeta."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "context",
        "contract"
      ],
      "home": "sensing"
    },
    "mag-driver": {
      "id": "mag-driver",
      "name": "Magnetometer adapter",
      "subtitle": "LIS3MDL · pinout reference",
      "icon": "⊗",
      "status": "planned",
      "owner": "Sensing",
      "description": "Future magnetometer adapter. The contract specifies a magnetic field in tesla in body coordinates.",
      "inputs": [
        "Device readings and configuration."
      ],
      "outputs": [
        "MagnetometerSample.field_T and metadata."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "context",
        "contract"
      ],
      "home": "sensing"
    },
    "samples": {
      "id": "samples",
      "name": "S1 types and metadata",
      "subtitle": "Prospective quaternion / vectors / validity",
      "icon": "▧",
      "status": "baseline",
      "owner": "Sensing",
      "description": "Version 0.2 specifies canonical successor semantics for quaternion, body XYZ rates, three wheel feedback and capture clock/epoch/validity. This is not a delivered header or a second S1 implementation.",
      "inputs": [
        "Values, source, clock domain and timestamp."
      ],
      "outputs": [
        "Prospective canonical quaternion/body-rate/wheel vectors with metadata; scalar v0.1 retained for compatibility."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "contract",
        "c2"
      ],
      "home": "sensing",
      "note": "The contract is documented. S1 delivery is not present in the integrated files inspected for this edition."
    },
    "validation": {
      "id": "validation",
      "name": "Sample validation",
      "subtitle": "Availability and age",
      "icon": "✓",
      "status": "baseline",
      "owner": "Sensing",
      "description": "Documented evaluation order: unavailable, invalid, clock mismatch, future timestamp, stale or usable.",
      "inputs": [
        "AttitudeEstimate, now_us, clock domain and maximum age."
      ],
      "outputs": [
        "DataCheck result without modifying the measurement."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "contract"
      ],
      "home": "sensing",
      "note": "The consumer chooses maximum age; numeric zero does not automatically mean a valid measurement."
    },
    "snapshot": {
      "id": "snapshot",
      "name": "TelemetrySnapshot",
      "subtitle": "Mode · uptime · attitude",
      "icon": "▤",
      "status": "baseline",
      "owner": "Sensing",
      "description": "Prospective coherent mode/uptime, full quaternion/body-rate and three-wheel feedback. Legacy Yaw is a separately checked projection; producer values/times are supplied explicitly.",
      "inputs": [
        "Producer state and estimate."
      ],
      "outputs": [
        "One shared snapshot for consumers."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "contract",
        "c2"
      ],
      "home": "sensing"
    },
    "transport": {
      "id": "transport",
      "name": "Transport / test input",
      "subtitle": "Received and transmitted bytes",
      "icon": "↔",
      "status": "planned",
      "owner": "GS + Cube Simulator + Control",
      "description": "Adopted transport is TCP/NDJSON over Wi-Fi: cube server, GS client, configurable endpoint, initial port 5000 and one active connection. C2 remains a byte-fed harness; C8 supplies the future physical network adapter.",
      "inputs": [
        "Byte chunks, potentially fragmented."
      ],
      "outputs": [
        "Byte stream to the codec and transmitted responses."
      ],
      "sources": [
        "protocol",
        "level0",
        "icd03",
        "decisions",
        "icd02",
        "contract-current",
        "icd",
        "c2",
        "external"
      ],
      "home": "communications",
      "note": "Network selection is adopted; sockets, target operation and physical validation remain separate deliveries."
    },
    "codec": {
      "id": "codec",
      "name": "Python reference codec",
      "subtitle": "tmtc_protocol.py",
      "icon": "{}",
      "status": "implemented",
      "owner": "Shared protocol",
      "description": "Integrated strict Python envelope/NDJSON codec retains valid ordered frames before a fatal error. Separate validate_attitude_3d checks the additive quaternion/vector payload. Sockets and dispatch belong to other modules; C++/GS consumers remain pending.",
      "inputs": [
        "Message object or UTF-8 byte stream."
      ],
      "outputs": [
        "Validated envelope or serialized message ending in LF."
      ],
      "sources": [
        "protocol",
        "level0",
        "icd03",
        "decisions",
        "icd02",
        "contract-current",
        "icd"
      ],
      "home": "communications",
      "note": "Python strict codec and separate 3D validator are delivered; this badge does not establish C++/Cube_Firmware/GS conformance."
    },
    "dispatcher": {
      "id": "dispatcher",
      "name": "Command dispatch",
      "subtitle": "GET_STATUS and acceptance",
      "icon": "⇥",
      "status": "planned",
      "owner": "Control / C2",
      "description": "Python SimulatorEndpoint already implements GET_STATUS/negative ACK/reserved-direction handling. The native firmware C2 dispatcher remains blocked on actual S1 delivery; a Python handler is not that C++ implementation.",
      "inputs": [
        "Validated request and S1 snapshot."
      ],
      "outputs": [
        "Acceptance result and ACK/SYSTEM_STATUS data."
      ],
      "sources": [
        "protocol",
        "level0",
        "icd03",
        "decisions",
        "icd02",
        "contract-current",
        "c2",
        "external"
      ],
      "home": "communications"
    },
    "wire-mapping": {
      "id": "wire-mapping",
      "name": "Response mapping",
      "subtitle": "Internal data → payload",
      "icon": "⇄",
      "status": "planned",
      "owner": "Control with GS / Simulator",
      "description": "Python host maps STANDBY, strict integer status and usable scalar/full attitude to ICD 0.2/0.3. Firmware encoding, native snapshot integration and GS adoption remain separate pending consumers.",
      "inputs": [
        "Dispatcher result and TelemetrySnapshot."
      ],
      "outputs": [
        "ACK, SYSTEM_STATUS and future ATTITUDE_DATA."
      ],
      "sources": [
        "protocol",
        "level0",
        "icd03",
        "decisions",
        "icd02",
        "contract-current",
        "c2",
        "contract",
        "external"
      ],
      "home": "communications",
      "note": "The webcam3d host validates full pose independently, emits legacy projection then full attitude with atomic sequence reservation, and can suppress only the singular legacy projection."
    },
    "motor-adapter": {
      "id": "motor-adapter",
      "name": "SPI / CAN-FD adapter",
      "subtitle": "Bridge to moteus",
      "icon": "↔",
      "status": "planned",
      "owner": "Control",
      "description": "Planned path with an external MCP2518FD SPI-to-CAN-FD controller. Wiring and capabilities require verification with delivered hardware.",
      "inputs": [
        "Motor-service request."
      ],
      "outputs": [
        "CAN-FD frames and received status."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "context",
        "external"
      ],
      "home": "actuation"
    },
    "moteus": {
      "id": "moteus",
      "name": "moteus controller",
      "subtitle": "Guide reference: r4.11",
      "icon": "▣",
      "status": "planned",
      "owner": "Control / integration",
      "description": "Planned physical motor controller. Actual capabilities and scales must be verified before command mapping.",
      "inputs": [
        "Commands from the CAN-FD adapter."
      ],
      "outputs": [
        "Electrical drive and available feedback."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "context",
        "external"
      ],
      "home": "actuation"
    },
    "wheel": {
      "id": "wheel",
      "name": "Reaction wheels (3)",
      "subtitle": "W1 / W2 / W3; mounting to verify",
      "icon": "◉",
      "status": "planned",
      "owner": "Actuation / Dynamics",
      "description": "Three wheels were reported supplied by the professor. Per-wheel relative spin and mounting axes define reaction allocation. Orthogonal +X/+Y/+Z is an ideal simulation hypothesis, not confirmed mounting.",
      "inputs": [
        "Electrical drive from the controller."
      ],
      "outputs": [
        "Reaction torque and wheel rotation relative to the body."
      ],
      "sources": [
        "decisions11",
        "plant3d",
        "webcam3d",
        "contract3d",
        "decisions",
        "icd02",
        "contract-current",
        "contract",
        "external"
      ],
      "home": "actuation"
    },
    "sim-io": {
      "id": "sim-io",
      "name": "Simulated I/O",
      "subtitle": "External target / virtual camera",
      "icon": "⌁",
      "status": "implemented",
      "owner": "Cube Simulator",
      "description": "Implemented host webcam/replay metadata and synthetic virtual camera feed the Python demo. Virtual images respond to full plant pose and use ideal capture-time state. No calibrated physical sensor, IMU estimator or canonical S1 adapter is supplied.",
      "inputs": [
        "Plant state, simulation time and actuation request."
      ],
      "outputs": [
        "Samples with source=Simulated and actuator status."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "external",
        "contract"
      ],
      "home": "simulation",
      "note": "The existing host route feeds Python demonstration logic. The separate sim-io -> portable-core arrow denotes the still-pending native bridge."
    },
    "portable-core": {
      "id": "portable-core",
      "name": "Portable algorithms",
      "subtitle": "Shared reusable C/C++ code",
      "icon": "▦",
      "status": "planned",
      "owner": "Control + Sensing + Cube Simulator",
      "description": "The adopted SIL architecture reuses portable C++17 sources via a native library with a versioned C ABI and Python ctypes. Only the C1 diagnostic is delivered in the reviewed implementation baseline; the bridge and algorithms remain pending.",
      "inputs": [
        "Samples, references, explicit time and positive dt."
      ],
      "outputs": [
        "Estimate, actuation request and diagnostics."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "external",
        "foundation"
      ],
      "home": "simulation",
      "note": "Native execution of the C1 test is not controller SIL validation."
    },
    "sim-runtime": {
      "id": "sim-runtime",
      "name": "Simulation orchestration",
      "subtitle": "Physical steps / capture / control",
      "icon": "◷",
      "status": "implemented",
      "owner": "Cube Simulator",
      "description": "Integrated host orchestration preserves every elapsed physical interval and retains backlog: 1 ms integration grid, 10 ms Python demo control and 50 ms virtual capture. Local scene metadata is bounded and separate from TMTC. C ABI/ctypes algorithm reuse is not implemented.",
      "inputs": [
        "Experiment configuration and commands."
      ],
      "outputs": [
        "Model steps, core calls and records."
      ],
      "sources": [
        "webcam3d",
        "plant3d",
        "contract3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "external"
      ],
      "home": "simulation"
    }
  },
  "edges": {
    "gs-cube": {
      "id": "gs-cube",
      "from": "gs",
      "to": "cube",
      "name": "Firmware TMTC",
      "kind": "External · adopted Wi-Fi TCP contract",
      "status": "baseline",
      "description": "Adopted physical profile: TCP over Wi-Fi station mode, cube server and GS client. Network adapters are pending.",
      "data": [
        "UTF-8 NDJSON v1; JSON limit 1024 bytes excluding LF.",
        "Configurable endpoint, default port 5000; one active GS connection and manual reconnect."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "external",
        "c2"
      ],
      "messages": true,
      "bidirectional": true
    },
    "gs-sim": {
      "id": "gs-sim",
      "from": "gs",
      "to": "simulator",
      "name": "TMTC · TCP / NDJSON",
      "kind": "External · ICD 0.2 adopted",
      "status": "implemented",
      "description": "Integrated host TCP endpoint implements ICD 0.2 and the selected webcam3d ICD 0.3 profile. Automated loopback clients exercise it; the real Ground Station application is absent.",
      "data": [
        "STANDBY; exact-empty GET_STATUS -> ACK then SYSTEM_STATUS.",
        "Usable attitude only; configurable initial 10 Hz; GS stale at >=500 ms and reset on reconnect."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "icd",
        "external"
      ],
      "messages": true,
      "bidirectional": true
    },
    "plant-coupling": {
      "id": "plant-coupling",
      "from": "dynamics",
      "to": "simulator",
      "name": "Plant step",
      "kind": "Simulation · adopted architecture",
      "status": "implemented",
      "description": "Integrated Python plant/host coupling supplies full physical pose, rates and time. DYN1 remains a scalar regression. Hypothetical fixtures do not identify hardware.",
      "data": [
        "Motor-on-wheel torque; distinct body/relative wheel rates; ground truth separate from simulated measurements."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions11",
        "decisions",
        "icd02",
        "contract-current",
        "external"
      ]
    },
    "target-light": {
      "id": "target-light",
      "from": "target",
      "to": "cube",
      "name": "Visual observation",
      "kind": "Physical · optical path",
      "status": "planned",
      "description": "The camera observes the target. This physical path has no message protocol.",
      "data": [
        "Target image in the scene."
      ],
      "sources": [
        "context"
      ]
    },
    "sensor-input": {
      "id": "sensor-input",
      "from": "inertial",
      "to": "firmware",
      "name": "Inertial measurements",
      "kind": "Hardware → software",
      "status": "planned",
      "description": "Adapters supply normalized measurements; bus wiring and pinout are not treated as verified.",
      "data": [
        "Angular velocity in rad/s, specific force in m/s² and magnetic field in T."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "contract",
        "context"
      ]
    },
    "camera-input": {
      "id": "camera-input",
      "from": "camera",
      "to": "firmware",
      "name": "Frames / observations",
      "kind": "Hardware -> software · interface adopted",
      "status": "baseline",
      "description": "This hardware/onboard boundary remains prospective. Existing browser/replay/virtual-camera host input is a separate implemented role, not an ESP32 camera adapter.",
      "data": [
        "Explicit image metadata/ownership and calibrated camera-to-body geometry are required before onboard use."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "contract"
      ]
    },
    "battery-input": {
      "id": "battery-input",
      "from": "battery",
      "to": "firmware",
      "name": "Voltage and validity",
      "kind": "Hardware → software",
      "status": "planned",
      "description": "Planned ADC monitoring; this does not represent full power distribution.",
      "data": [
        "Future BatteryStatus; voltage, timestamp and validity to be specified."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "contract",
        "context"
      ]
    },
    "actuator-output": {
      "id": "actuator-output",
      "from": "firmware",
      "to": "actuator",
      "name": "Request + feedback",
      "kind": "Software ↔ hardware",
      "status": "pending",
      "description": "The service preserves request meaning when mapping to the physical controller.",
      "data": [
        "Explicit actuation mode; torque and speed with defined units and signs."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "external",
        "contract"
      ],
      "bidirectional": true
    },
    "acq-est": {
      "id": "acq-est",
      "from": "acquisition",
      "to": "estimator",
      "name": "Samples",
      "kind": "Internal · S1 contract",
      "status": "baseline",
      "description": "Planned normalized sensor values feed prospective full-attitude estimation; no canonical S1/estimator implementation is delivered.",
      "data": [
        "ImuSample, MagnetometerSample and SampleMeta."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "contract"
      ]
    },
    "est-control": {
      "id": "est-control",
      "from": "estimator",
      "to": "controller",
      "name": "Estimated attitude",
      "kind": "Internal · S1 contract",
      "status": "baseline",
      "description": "Prospective canonical full attitude and body XYZ rates feed onboard control. Legacy Euler-Yaw derivative is a separately validated projection, not a body-Z alias in general 3D motion.",
      "data": [
        "Hamilton body-to-world quaternion; body angular velocity XYZ in rad/s; explicit metadata."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "contract",
        "architecture"
      ]
    },
    "vision-ref": {
      "id": "vision-ref",
      "from": "vision",
      "to": "modes",
      "name": "Visual error",
      "kind": "Internal · visual strategy adopted",
      "status": "baseline",
      "description": "Timestamped two-angle ray and capture-time full attitude reconstruct world direction. Inertial world-up defines roll separately; loss holds the last direction.",
      "data": [
        "Target loss differs from zero error; inertial hold remains subject to usable estimates and actuator limits."
      ],
      "sources": [
        "decisions11",
        "icd03",
        "contract3d",
        "decisions",
        "icd02",
        "contract-current",
        "architecture",
        "contract"
      ]
    },
    "ref-control": {
      "id": "ref-control",
      "from": "modes",
      "to": "controller",
      "name": "Active reference",
      "kind": "Internal · future contract",
      "status": "pending",
      "description": "A coherent source selection supplies the controller reference.",
      "data": [
        "Mode, angle/body-rate reference and validity."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "contract"
      ]
    },
    "control-motor": {
      "id": "control-motor",
      "from": "controller",
      "to": "motor-service",
      "name": "Actuation request",
      "kind": "Internal · torque convention adopted",
      "status": "baseline",
      "description": "Body-reaction torque vector -> allocation A*u=-tau_body -> per-wheel limits. Hardware signs/scales and acceptance remain unverified.",
      "data": [
        "Body reaction demand and motor torque have opposite signs in the ideal aligned model."
      ],
      "sources": [
        "decisions11",
        "icd03",
        "contract3d",
        "decisions",
        "icd02",
        "contract-current",
        "contract",
        "external"
      ]
    },
    "est-tm": {
      "id": "est-tm",
      "from": "estimator",
      "to": "telemetry",
      "name": "Estimated state",
      "kind": "Internal · snapshot",
      "status": "baseline",
      "description": "Prospective estimated full quaternion/body-rate state reaches an onboard snapshot producer. Host physical truth is a separate implemented demonstration path.",
      "data": [
        "Canonical full-attitude metadata under source contract 0.2; scalar v0.1 is historical."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "architecture",
        "contract"
      ]
    },
    "tmtc-modes": {
      "id": "tmtc-modes",
      "from": "tmtc",
      "to": "modes",
      "name": "Future requests",
      "kind": "Internal · specification pending",
      "status": "pending",
      "description": "The dispatcher will forward only commands whose contracts have been agreed.",
      "data": [
        "This explorer does not approve additional motor or reference commands."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "architecture",
        "external"
      ]
    },
    "tm-tmtc": {
      "id": "tm-tmtc",
      "from": "telemetry",
      "to": "tmtc",
      "name": "Snapshot",
      "kind": "Internal · S1 contract",
      "status": "baseline",
      "description": "Future native snapshot consumers map full attitude to ICD 0.3 and independently checked legacy projection. Python host samples are local records, not S1.",
      "data": [
        "Runtime uptime and STANDBY; prospective quaternion/body-rate/three-wheel feedback; source/time/validity."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "contract",
        "architecture"
      ]
    },
    "imu-samples": {
      "id": "imu-samples",
      "from": "imu-driver",
      "to": "samples",
      "name": "ImuSample",
      "kind": "Internal · S1 contract",
      "status": "baseline",
      "description": "Normalized result with explicit metadata.",
      "data": [
        "gyro_rad_s, specific_force_m_s2, meta."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "contract"
      ]
    },
    "mag-samples": {
      "id": "mag-samples",
      "from": "mag-driver",
      "to": "samples",
      "name": "MagnetometerSample",
      "kind": "Internal · S1 contract",
      "status": "baseline",
      "description": "Magnetic field in tesla in body coordinates.",
      "data": [
        "field_T; meta."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "contract"
      ]
    },
    "samples-validation": {
      "id": "samples-validation",
      "from": "samples",
      "to": "validation",
      "name": "Attitude evaluation",
      "kind": "Internal · S1 contract",
      "status": "baseline",
      "description": "The minimum S1 rule evaluates AttitudeEstimate; it is not a universal validator for every sensor.",
      "data": [
        "AttitudeEstimate, now_us, clock domain and max_age_us."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "contract"
      ]
    },
    "samples-snapshot": {
      "id": "samples-snapshot",
      "from": "samples",
      "to": "snapshot",
      "name": "Aggregation",
      "kind": "Internal · S1 contract",
      "status": "baseline",
      "description": "The snapshot receives state and attitude explicitly.",
      "data": [
        "uptime_ms, Standby and initially Unavailable attitude."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "contract"
      ]
    },
    "transport-codec": {
      "id": "transport-codec",
      "from": "transport",
      "to": "codec",
      "name": "NDJSON bytes",
      "kind": "Implemented Python envelope/framing boundary",
      "status": "implemented",
      "description": "Integrated strict Python framing/envelope checks retain the valid prefix before a fatal frame. The codec does not itself provide sockets or application dispatch.",
      "data": [
        "version, seq, msg_id, t_ms, data; LF."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "protocol",
        "icd"
      ]
    },
    "codec-dispatch": {
      "id": "codec-dispatch",
      "from": "codec",
      "to": "dispatcher",
      "name": "Interpreted request",
      "kind": "Internal · adopted C2 behavior",
      "status": "baseline",
      "description": "Python host interprets commands now; native firmware C2 remains pending. Exact-empty GET_STATUS succeeds, non-empty object/unknown command gets negative ACK, reserved responses close without a reply.",
      "data": [
        "Common-envelope failures close without ACK; stop later frames after a fatal error."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "c2"
      ]
    },
    "snapshot-dispatch": {
      "id": "snapshot-dispatch",
      "from": "snapshot",
      "to": "dispatcher",
      "name": "Queryable state",
      "kind": "Internal · S1 dependency",
      "status": "baseline",
      "description": "Native C2 will consume the delivered S1 API; that delivery is still missing. Current Python dispatch consumes separate Python-local scenario state.",
      "data": [
        "Coherent snapshot."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "c2",
        "contract"
      ]
    },
    "dispatch-map": {
      "id": "dispatch-map",
      "from": "dispatcher",
      "to": "wire-mapping",
      "name": "Result",
      "kind": "Internal · adopted C2 behavior",
      "status": "baseline",
      "description": "Accepted GET_STATUS produces ACK then SYSTEM_STATUS. Rejection produces negative ACK only; no error-code field is introduced.",
      "data": [
        "ref_seq references request seq; sender sequence is independent; strict integer range [0, 9007199254740991]."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "c2",
        "external"
      ],
      "messages": true,
      "messageIds": [
        "ACK",
        "SYSTEM_STATUS"
      ]
    },
    "map-transport": {
      "id": "map-transport",
      "from": "wire-mapping",
      "to": "transport",
      "name": "Encoded responses",
      "kind": "External · planned output path",
      "status": "baseline",
      "description": "Python host encoding/publication is implemented, including optional ATTITUDE_3D_DATA. C++ encoding and ESP32 transport are still pending. This logical relationship has distinct host and embedded scopes.",
      "data": [
        "ACK / SYSTEM_STATUS / ATTITUDE_DATA in NDJSON."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "c2",
        "external"
      ],
      "messages": true,
      "messageIds": [
        "ACK",
        "SYSTEM_STATUS",
        "ATTITUDE_DATA",
        "ATTITUDE_3D_DATA"
      ]
    },
    "startup-modes": {
      "id": "startup-modes",
      "from": "startup",
      "to": "modes",
      "name": "Initial state",
      "kind": "Internal · C1 foundation",
      "status": "implemented",
      "description": "Only the Standby startup diagnostic is implemented; the future mode machine is not.",
      "data": [
        "Standby; actuation_enabled=false."
      ],
      "sources": [
        "foundation"
      ]
    },
    "service-adapter": {
      "id": "service-adapter",
      "from": "motor-service",
      "to": "motor-adapter",
      "name": "Actuator command",
      "kind": "Internal · future adaptation",
      "status": "pending",
      "description": "Specify limits, validity/expiration and each mode meaning before actuation.",
      "data": [
        "Disabled, MotorTorque or RelativeWheelSpeed as future semantics."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "contract",
        "external"
      ],
      "bidirectional": true
    },
    "adapter-moteus": {
      "id": "adapter-moteus",
      "from": "motor-adapter",
      "to": "moteus",
      "name": "CAN-FD",
      "kind": "Hardware · protocol details pending",
      "status": "pending",
      "description": "The pinout anticipates MCP2518FD; IDs, payloads, scales and timing have not been settled in these sources.",
      "data": [
        "Commands and status according to verified moteus capabilities."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "context",
        "external"
      ],
      "bidirectional": true
    },
    "moteus-wheel": {
      "id": "moteus-wheel",
      "from": "moteus",
      "to": "wheel",
      "name": "Drive",
      "kind": "Physical · electrical / mechanical",
      "status": "planned",
      "description": "The controller drives the motor and wheel. This edition does not define electrical bench wiring.",
      "data": [
        "Motor torque and wheel motion."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "context",
        "external"
      ]
    },
    "wheel-feedback": {
      "id": "wheel-feedback",
      "from": "wheel",
      "to": "motor-service",
      "name": "Actuator status",
      "kind": "Logical · feedback to confirm",
      "status": "pending",
      "description": "Available status depends on the physical controller and adapters. The path shown is functional.",
      "data": [
        "wheel_speed_relative_rad_s; timestamp; validity; available mode/fault feedback."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "contract",
        "external"
      ]
    },
    "runtime-plant": {
      "id": "runtime-plant",
      "from": "sim-runtime",
      "to": "dynamics",
      "name": "Advance plant",
      "kind": "Simulation · adopted test profile",
      "status": "implemented",
      "description": "Implemented host scheduler advances the ideal coupled plant with retained physical intervals; Python demo control is 100 Hz and virtual capture 20 Hz. These are host test settings, not target capacity.",
      "data": [
        "Compute command before advancing the plant interval; verify convergence with smaller steps."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "external"
      ]
    },
    "plant-io": {
      "id": "plant-io",
      "from": "dynamics",
      "to": "sim-io",
      "name": "Ground truth",
      "kind": "Simulation · future contract",
      "status": "implemented",
      "description": "Integrated physical pose drives synthetic virtual-image projection and explicitly labelled ground-truth diagnostics. This is not IMU simulation/estimation or canonical S1.",
      "data": [
        "True simulated state and timestamp."
      ],
      "sources": [
        "icd03",
        "contract3d",
        "webcam3d",
        "plant3d",
        "decisions",
        "icd02",
        "contract-current",
        "external"
      ]
    },
    "io-core": {
      "id": "io-core",
      "from": "sim-io",
      "to": "portable-core",
      "name": "Samples / actuation",
      "kind": "Simulation · adopted C ABI bridge",
      "status": "baseline",
      "description": "Selected bridge: Python ctypes calls a versioned native C ABI over the portable C++17 sources. Canonical S1 types stay authoritative; implementation and parity evidence remain pending.",
      "data": [
        "Explicit layout/version/size/ownership, return codes, independent instances, reset and synchronous step."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "external",
        "contract"
      ],
      "bidirectional": true
    },
    "runtime-core": {
      "id": "runtime-core",
      "from": "sim-runtime",
      "to": "portable-core",
      "name": "Step / reset",
      "kind": "Simulation · adopted step/reset contract",
      "status": "baseline",
      "description": "Single-threaded explicit step/reset through the chosen native C ABI. now_us starts the interval; no hidden time advance, sleeping or wall-clock dependency.",
      "data": [
        "Reset clears history, integrals, availability and epoch-dependent data; verify two-instance isolation."
      ],
      "sources": [
        "decisions",
        "icd02",
        "contract-current",
        "external"
      ]
    },
    "io-runtime": {
      "id": "io-runtime",
      "from": "sim-io",
      "to": "sim-runtime",
      "name": "Host scene / demo feedback",
      "kind": "Implemented local host input",
      "status": "implemented",
      "description": "Bounded same-origin scene metadata and synthetic capture results feed Python host reference/control orchestration. Images are not transmitted through TMTC and no native S1 bridge is used.",
      "data": [
        "Explicit browser/host/simulation clock association; bounded event queues; held direction on lost/stale input."
      ],
      "sources": [
        "webcam3d",
        "plant3d"
      ]
    }
  },
  "views": {
    "system": {
      "id": "system",
      "title": "System overview",
      "subtitle": "Explore the blocks and interfaces connecting the cube, Ground Station and simulation environment.",
      "kind": "System",
      "parent": null,
      "items": [
        {
          "id": "gs",
          "x": 24,
          "y": 60
        },
        {
          "id": "cube",
          "x": 352,
          "y": 60
        },
        {
          "id": "target",
          "x": 678,
          "y": 60
        },
        {
          "id": "simulator",
          "x": 352,
          "y": 352
        },
        {
          "id": "dynamics",
          "x": 678,
          "y": 352
        }
      ],
      "links": [
        {
          "id": "gs-cube",
          "x": 287,
          "y": 112
        },
        {
          "id": "gs-sim",
          "x": 179,
          "y": 304,
          "route": "down-right"
        },
        {
          "id": "plant-coupling",
          "x": 621,
          "y": 410
        },
        {
          "id": "target-light",
          "x": 621,
          "y": 112
        }
      ]
    },
    "cube": {
      "id": "cube",
      "title": "Inside the cube",
      "subtitle": "Functional view of hardware and onboard software. Full power distribution is not represented.",
      "kind": "Hardware",
      "parent": "system",
      "items": [
        {
          "id": "inertial",
          "x": 30,
          "y": 25
        },
        {
          "id": "camera",
          "x": 30,
          "y": 222
        },
        {
          "id": "battery",
          "x": 30,
          "y": 419
        },
        {
          "id": "firmware",
          "x": 357,
          "y": 222
        },
        {
          "id": "actuator",
          "x": 686,
          "y": 222
        }
      ],
      "links": [
        {
          "id": "sensor-input",
          "x": 291,
          "y": 119,
          "route": "right-down"
        },
        {
          "id": "camera-input",
          "x": 292,
          "y": 275
        },
        {
          "id": "battery-input",
          "x": 291,
          "y": 431,
          "route": "right-up"
        },
        {
          "id": "actuator-output",
          "x": 623,
          "y": 275
        }
      ]
    },
    "firmware": {
      "id": "firmware",
      "title": "Firmware architecture",
      "subtitle": "Planned acquisition, service and application responsibilities. Select a link to inspect its contract.",
      "kind": "Software",
      "parent": "cube",
      "items": [
        {
          "id": "acquisition",
          "x": 25,
          "y": 25
        },
        {
          "id": "estimator",
          "x": 351,
          "y": 25
        },
        {
          "id": "controller",
          "x": 676,
          "y": 25
        },
        {
          "id": "vision",
          "x": 25,
          "y": 228
        },
        {
          "id": "modes",
          "x": 351,
          "y": 228
        },
        {
          "id": "motor-service",
          "x": 676,
          "y": 228
        },
        {
          "id": "telemetry",
          "x": 25,
          "y": 431
        },
        {
          "id": "tmtc",
          "x": 351,
          "y": 431
        }
      ],
      "links": [
        {
          "id": "acq-est",
          "x": 288,
          "y": 78
        },
        {
          "id": "est-control",
          "x": 613,
          "y": 78
        },
        {
          "id": "vision-ref",
          "x": 288,
          "y": 281
        },
        {
          "id": "ref-control",
          "x": 611,
          "y": 216,
          "route": "up-right"
        },
        {
          "id": "control-motor",
          "x": 778,
          "y": 205
        },
        {
          "id": "est-tm",
          "x": 126,
          "y": 405,
          "route": "outer-left"
        },
        {
          "id": "tmtc-modes",
          "x": 453,
          "y": 406
        },
        {
          "id": "tm-tmtc",
          "x": 288,
          "y": 484
        }
      ]
    },
    "sensing": {
      "id": "sensing",
      "title": "Acquisition and shared data",
      "subtitle": "S1 contract and planned adapters. A documented type does not mean its implementation has been delivered.",
      "kind": "Software",
      "parent": "firmware",
      "items": [
        {
          "id": "imu-driver",
          "x": 25,
          "y": 45
        },
        {
          "id": "mag-driver",
          "x": 25,
          "y": 345
        },
        {
          "id": "samples",
          "x": 352,
          "y": 195
        },
        {
          "id": "validation",
          "x": 678,
          "y": 45
        },
        {
          "id": "snapshot",
          "x": 678,
          "y": 345
        }
      ],
      "links": [
        {
          "id": "imu-samples",
          "x": 290,
          "y": 126,
          "route": "right-down"
        },
        {
          "id": "mag-samples",
          "x": 290,
          "y": 418,
          "route": "right-up"
        },
        {
          "id": "samples-validation",
          "x": 618,
          "y": 126,
          "route": "right-up"
        },
        {
          "id": "samples-snapshot",
          "x": 618,
          "y": 418,
          "route": "right-down"
        }
      ]
    },
    "communications": {
      "id": "communications",
      "title": "Communications and TMTC",
      "subtitle": "Implemented Python host framing/dispatch/publication and separate prospective C++ C2/S1 responsibilities. Inspect scoped evidence; the GS app is not delivered.",
      "kind": "Software",
      "parent": "firmware",
      "items": [
        {
          "id": "transport",
          "x": 24,
          "y": 45
        },
        {
          "id": "codec",
          "x": 351,
          "y": 45
        },
        {
          "id": "dispatcher",
          "x": 678,
          "y": 45
        },
        {
          "id": "snapshot",
          "x": 678,
          "y": 345
        },
        {
          "id": "wire-mapping",
          "x": 351,
          "y": 345
        }
      ],
      "links": [
        {
          "id": "transport-codec",
          "x": 287,
          "y": 98
        },
        {
          "id": "codec-dispatch",
          "x": 614,
          "y": 98
        },
        {
          "id": "snapshot-dispatch",
          "x": 780,
          "y": 284
        },
        {
          "id": "dispatch-map",
          "x": 614,
          "y": 326,
          "route": "down-left"
        },
        {
          "id": "map-transport",
          "x": 126,
          "y": 320,
          "route": "up-left"
        }
      ]
    },
    "control": {
      "id": "control",
      "title": "Application and control",
      "subtitle": "C1 startup plus prospective onboard modes/control. Separate host demonstration gains and timing do not establish portable firmware control.",
      "kind": "Software",
      "parent": "firmware",
      "items": [
        {
          "id": "startup",
          "x": 25,
          "y": 45
        },
        {
          "id": "modes",
          "x": 352,
          "y": 45
        },
        {
          "id": "estimator",
          "x": 25,
          "y": 345
        },
        {
          "id": "controller",
          "x": 352,
          "y": 345
        },
        {
          "id": "motor-service",
          "x": 678,
          "y": 345
        }
      ],
      "links": [
        {
          "id": "startup-modes",
          "x": 290,
          "y": 98
        },
        {
          "id": "ref-control",
          "x": 454,
          "y": 282
        },
        {
          "id": "est-control",
          "x": 290,
          "y": 398
        },
        {
          "id": "control-motor",
          "x": 618,
          "y": 398
        }
      ]
    },
    "actuation": {
      "id": "actuation",
      "title": "Actuation chain",
      "subtitle": "Functional view from actuation request to wheel. Physical interfaces and feedback require hardware confirmation.",
      "kind": "Hardware / software",
      "parent": "cube",
      "items": [
        {
          "id": "motor-service",
          "x": 25,
          "y": 45
        },
        {
          "id": "motor-adapter",
          "x": 352,
          "y": 45
        },
        {
          "id": "moteus",
          "x": 678,
          "y": 45
        },
        {
          "id": "wheel",
          "x": 678,
          "y": 345
        }
      ],
      "links": [
        {
          "id": "service-adapter",
          "x": 290,
          "y": 98
        },
        {
          "id": "adapter-moteus",
          "x": 618,
          "y": 98
        },
        {
          "id": "moteus-wheel",
          "x": 780,
          "y": 282
        },
        {
          "id": "wheel-feedback",
          "x": 350,
          "y": 470,
          "route": "outer-bottom"
        }
      ]
    },
    "simulation": {
      "id": "simulation",
      "title": "Simulation environment",
      "subtitle": "Integrated ideal plant, local scene/virtual capture and Python orchestration. The portable-core and native bridge remain pending; the host demo is not the whole simulator.",
      "kind": "Simulation",
      "parent": "system",
      "items": [
        {
          "id": "sim-runtime",
          "x": 25,
          "y": 45
        },
        {
          "id": "dynamics",
          "x": 352,
          "y": 45
        },
        {
          "id": "sim-io",
          "x": 678,
          "y": 45
        },
        {
          "id": "portable-core",
          "x": 352,
          "y": 345
        }
      ],
      "links": [
        {
          "id": "runtime-plant",
          "x": 290,
          "y": 98
        },
        {
          "id": "plant-io",
          "x": 618,
          "y": 98
        },
        {
          "id": "io-core",
          "x": 621,
          "y": 325,
          "route": "down-left"
        },
        {
          "id": "runtime-core",
          "x": 180,
          "y": 325,
          "route": "down-right"
        },
        {
          "id": "io-runtime",
          "x": 410,
          "y": 560,
          "route": "outer-bottom"
        }
      ]
    }
  },
  "messages": [
    {
      "id": "GET_STATUS",
      "kind": "Telecommand",
      "direction": "GS → endpoint (simulator / future firmware)",
      "description": "Requests system status. The query does not activate the motor and does not require an available attitude estimate.",
      "fields": [],
      "payload": {},
      "seq": 12,
      "t_ms": 2400,
      "notes": [
        "Adopted payload is exactly {}. Non-empty object data receives negative ACK without SYSTEM_STATUS; the session stays open.",
        "Accepted query: ACK then SYSTEM_STATUS, independent of attitude availability. Unknown commands get negative ACK.",
        "Reserved telemetry/ACK in command direction and malformed/envelope failures close without a response; stop subsequent frames after fatal failure."
      ],
      "sources": [
        "icd03",
        "level0",
        "icd02",
        "decisions",
        "contract-current",
        "external",
        "c2",
        "icd"
      ]
    },
    {
      "id": "ACK",
      "kind": "Acknowledgement",
      "direction": "Endpoint → GS",
      "description": "Indicates whether a command was accepted, referencing its sequence number. It does not prove physical completion of an action.",
      "fields": [
        [
          "ref_seq",
          "strict integer 0..9007199254740991",
          "—",
          "seq of the received telecommand."
        ],
        [
          "accepted",
          "boolean",
          "—",
          "true: accepted; false: rejected."
        ]
      ],
      "payload": {
        "ref_seq": 12,
        "accepted": true
      },
      "seq": 40,
      "t_ms": 5300,
      "notes": [
        "ref_seq references the received request; response seq belongs to the endpoint. ACK acceptance is not physical completion.",
        "Reject non-empty GET_STATUS data/unknown commands with accepted=false. Do not ACK reserved telemetry directions or invalid envelopes."
      ],
      "sources": [
        "icd03",
        "level0",
        "icd02",
        "decisions",
        "contract-current",
        "external",
        "c2",
        "icd"
      ]
    },
    {
      "id": "SYSTEM_STATUS",
      "kind": "Status telemetry",
      "direction": "Endpoint → GS",
      "description": "Adopted application operating status: Standby maps to STANDBY in both simulator and firmware endpoints. Endpoint selection identifies the context.",
      "fields": [
        [
          "mode",
          "string",
          "—",
          "Initial operating value STANDBY; future modes require behavior and contract updates."
        ],
        [
          "uptime_ms",
          "strict integer 0..9007199254740991",
          "ms",
          "Time since application startup."
        ]
      ],
      "payload": {
        "mode": "STANDBY",
        "uptime_ms": 5300
      },
      "seq": 41,
      "t_ms": 5301,
      "notes": [
        "The historical SIMULATION example is superseded by STANDBY. No new future mode is introduced.",
        "uptime_ms is runtime-supplied time since application startup; t_ms and acquisition timestamps have distinct meanings."
      ],
      "sources": [
        "icd03",
        "level0",
        "icd02",
        "decisions",
        "contract-current",
        "external",
        "contract",
        "c2",
        "icd"
      ]
    },
    {
      "id": "ATTITUDE_DATA",
      "kind": "Attitude telemetry",
      "direction": "Endpoint → GS",
      "description": "Legacy Yaw projection. In webcam3d its derivative is computed from full pose/body rate and suppressed near Euler singularity. Full quaternion telemetry may remain usable; it is not a body-Z-rate alias.",
      "fields": [
        [
          "yaw_rad",
          "finite number",
          "rad",
          "Yaw angle; internal convention [-π, π)."
        ],
        [
          "yaw_rate_rad_s",
          "finite number",
          "rad/s",
          "Euler-Yaw projection derivative; equals body-Z rate only in aligned DYN1 motion. Not wheel speed."
        ]
      ],
      "payload": {
        "yaw_rad": 0.15,
        "yaw_rate_rad_s": 0.02
      },
      "seq": 42,
      "t_ms": 5400,
      "notes": [
        "Initial configurable settings: publication 100000 us; source max age 250000 us; S1 equality at max age remains usable.",
        "GS uses local monotonic receive age: no data before the first valid packet, stale at >=500 ms, disconnected on close; new connection clears current availability.",
        "Suppression is not immediate invalidity notification. Previously received values may remain clearly labelled history.",
        "In the 3D profile this is Euler Yaw and its derivative, suppressed near projection singularity; full quaternion remains usable. See ICD 0.3.",
        "In 3D: yaw_rate=(body_y*sin(roll)+body_z*cos(roll))/cos(pitch); suppress legacy at abs(cos(pitch)) <=1e-4. Full physical quaternion/body-rate data remains independently validated."
      ],
      "sources": [
        "icd03",
        "level0",
        "icd02",
        "decisions",
        "contract-current",
        "external",
        "contract",
        "c2",
        "icd"
      ]
    },
    {
      "id": "ATTITUDE_3D_DATA",
      "kind": "Full-attitude telemetry",
      "direction": "Endpoint -> GS",
      "description": "Additive three-wheel payload; Hamilton wxyz body-to-world quaternion, body XYZ rate and W1/W2/W3 relative spin. Host physical truth is not S1 estimation.",
      "fields": [
        [
          "quaternion_wxyz",
          "4 finite numbers; unit norm",
          "unitless",
          "Hamilton body-to-world quaternion; norm tolerance 1e-6."
        ],
        [
          "body_rate_rad_s",
          "3 finite numbers",
          "rad/s",
          "Body X/Y/Z angular velocity, not Euler derivatives."
        ],
        [
          "wheel_speed_relative_rad_s",
          "3 finite numbers",
          "rad/s",
          "Relative spin W1/W2/W3 along configured wheel axes."
        ]
      ],
      "payload": {
        "quaternion_wxyz": [
          1,
          0,
          0,
          0
        ],
        "body_rate_rad_s": [
          0,
          0,
          0
        ],
        "wheel_speed_relative_rad_s": [
          0,
          0,
          0
        ]
      },
      "seq": 43,
      "t_ms": 5400,
      "notes": [
        "Only the explicitly selected 3D endpoint profile emits this message; existing profiles retain their scalar packets.",
        "Incoming full-attitude telemetry in command direction closes without ACK.",
        "No-data/stale/reconnect applies independently; legacy Euler projection can be unavailable while full pose remains usable.",
        "Firmware canonical types and Ground Station client support remain separate deliveries."
      ],
      "sources": [
        "icd03",
        "level0",
        "contract3d",
        "webcam3d"
      ]
    }
  ],
  "statuses": {
    "implemented": "Implemented · limited scope",
    "baseline": "Documented contract",
    "planned": "Planned",
    "pending": "To be defined"
  },
  "edition": "0.7-en",
  "date": "2026-10-23",
  "contractRevision": "0.3"
};
