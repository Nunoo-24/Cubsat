# Real Cube principles

Status reviewed: 1 December 2026. This document is the implementation map for
the physical Cube ADCS and Ground Station. “Implemented in code,” “integrated
into a firmware image,” and “verified on the physical cube” are different
statuses; this project has several software components that are intentionally
not enabled for physical control yet.

## Objective and operating principle

Build a real three-axis ADCS and Ground Station with dependable USB and Wi-Fi
telemetry, calibrated attitude display, camera target tracking, bounded motor
tests and eventually closed-loop stabilization. The physical system should use
the simulator as a behavioral reference, while firmware uses the portable
S1–S9/C1–C10 components and actual measured device configuration.

The design boundary is:

```text
hardware sensors/camera -> timestamped acquisition -> calibration/estimation
  -> target/reference generation -> guarded control -> motor transport
  -> feedback/health -> telemetry -> Ground Station
```

No controller may infer physical success from an ACK, simulated plant, stale
sensor, or unverified motor command. Motion must be unavailable until the
configuration, calibration, feedback freshness, motor map, limits and stop
behavior pass the agreed hardware gates.

## Delivery status by objective

| User objective | Current repository status | Remaining proof/work |
|---|---|---|
| USB IMU and magnetometer view | **Live verified in the 28 November Ground Station session.** It displayed raw gyro, accelerometer and magnetometer values and plots. On 1 December, WSL again sees the USB device, but the Ground Station currently receives no application telemetry. | Restore the USB application stream; then repeat a freshness/unit check and keep sensor provenance clear. |
| USB camera images | **Live verified in the 28 November session.** The Ground Station rendered 160×120 JPEG frames. On 1 December, no camera frames arrive in the current USB session. | Restore the USB application stream; then repeat camera focus, illumination and long-run frame-age checks. |
| USB virtual-cube calibration | The 28 November screenshot showed “Calibration done · NOT saved”; the user later confirmed the calibration was saved locally. It was not transferred to Cube firmware. | After reconnect, restart the Ground Station and confirm it reloads the local calibration before +Ox stabilization. |
| USB attitude cube follows the physical cube | **Live estimate verified in the 28 November session.** USB IMU/MAG samples updated the virtual attitude using the locally saved host calibration. | Measure angular error through known cube rotations; the live view alone is not a quantitative accuracy test. |
| Wi-Fi telemetry | **Live verified in the 28 November session** through the Windows Mobile Hotspot and WSL loopback TCP relay. The Cube MAC `1c:db:d4:5c:4b:a4` was leased at `192.168.137.130`; TCP `:5000` fed the Ground Station via `127.0.0.1:15000`. On 1 December, that IP's `/info` request timed out; current Wi-Fi state and firmware identity are unknown. | Re-establish the relay, record firmware identity and verify reconnect behavior. |
| Wi-Fi IMU and attitude view | **Raw IMU/MAG and full attitude were displayed over TCP in the 28 November session**, using the saved local calibration. | Measure attitude error against known poses and compare drift with USB. |
| Wi-Fi camera images | **Live JPEG chunk transfer and rendering were verified over TCP in the 28 November session.** | Reconnect and repeat frame-age and reconnect checks. |
| Control-tab motor check | **UI/sequencer and C8 protocol handler exist, but physical C8 output remains fail-closed.** The adapter verifies Mode=0/Fault=0 after stops; synthetic tests cover sequential axes. Seven legacy X→Y→Z checks completed at 1.2 A Q current, but do not prove C8 operation. | User-provided limits: 5 A continuous current and 12 V continuous motor voltage. Use 0.5 A at 10%, increase by at most 0.5 A per step, and cap at 2.5 A. Establish how the motor-voltage limit is enforced, identify actual CAN topology/node IDs and X/Y/Z mapping, then verify C8 stop/watchdog behavior. See [motor-check log](Docs/integration/MOTOR_CHECK_LOG_2026-11-27.md). |
| Named PID configuration persisted on cube | **Cube NVS catalog, Ground Station list/save/select/delete protocol, and controller gain mapping are implemented in source.** Up to five named records persist, and the local stabilization runtime reads the active preset. The default sensor-only profile does not activate the controller. | Verify save/readback/reboot on the Cube, then enable only with measured wheel mapping, feedback and torque limits. |
| Overview stabilization target workflow | **Target preview, Cube-local scheduler, command/status protocol and generic moteus torque adapter are implemented in source.** The UI selects a face and origin axis; the Cube computes and tracks its attitude target. Adapter defaults fail closed and requires fresh hardware attitude, feedback, active preset, a verified map and Mode=0/Fault=0 stop replies. No physical profile is configured, so the command remains unavailable on the current candidate. `Ground_Station/ground_station/stabilization_trials.py` evaluates five-run campaigns. | Measure MCP/CAN and feedback mapping, establish rated per-wheel torque limits and bench stop behavior, then conduct supervised +Ox commissioning. |
| Black-dot detection | **Live detected on both USB and Wi-Fi Ground Station views.** The Overview viewer draws a red circle and reports camera-frame pitch/roll errors; one inspected Wi-Fi sample was about `(-16.6°, +27.9°)`. Horizontal FOV is ≈61.9° from the user's 10 mm / 12 mm measurement; the image retains its un-cropped 4:3 ratio. | Verify signed errors using measured target offsets and test detector behavior as the dot moves. Camera-to-body mounting/intrinsics and firmware control integration remain open. |
| Visual stabilization to center the dot | **Not active on the cube.** C8 captures and transmits frames, but the C9/C6/C5 controller path is not instantiated in the runtime. | Add the Cube-local controller and approved control owner; transform selected camera-face coordinates using measured mounting calibration; exercise synthetic and recorded images, then conduct supervised physical acceptance. Lost/ambiguous target must never become a zero error or unbounded search command. |

## Implemented software building blocks

### Ground Station and cable data

The Ground Station offers TCP/Wi-Fi, USB serial TMTC, and a separate
**USB Cable / cubo diagnostics** mode. The serial TMTC mode expects the
repository's newline-delimited JSON protocol. The diagnostics mode parses the
installed recorder's raw log format and `IMAGE` JPEG records; it is receive-only
and does not translate diagnostic text into motor commands. Do not conflate the
two USB modes.

The USB sensing recorder is under
`Cube_Firmware/tools/sensing_recorder/`. It emits firmware identity, timestamped
IMU/MAG values and camera JPEG frames. `Ground_Station/ground_station/cubo_console.py` parses
the known records; `Ground_Station/ground_station/app.py` sends sensor samples to diagnostics,
charts, image viewer and virtual attitude. The three-face UI calibration code
is in `Ground_Station/ground_station/imu_calibration.py`, while face picking/rendering lives
in `cube3d.py`, `render.py` and `widgets.py`.

The C8 dual-link runtime source publishes sensor and image
telemetry through the same USB/TCP TMTC session. TCP is Cube port 5000; when
Windows can reach the Mobile Hotspot but mirrored WSL cannot route to it, run
the loopback-only helper `tools/wsl_cube_wifi_relay.ps1` and connect the WSL
Ground Station to `127.0.0.1:15000`. This is a raw TCP relay, not a protocol
translation. The Ground Station's parser and Overview are shared between the
USB and Wi-Fi windows.

This recorder is a diagnostic firmware application, separate from the default
ADCS runtime. Opening a USB serial port may reset some boards. It must not be
treated as a remote actuator interface.

### Sensors and estimation

The portable firmware modules separate S1 shared sample metadata/types, S2
acquisition, S3 calibration/estimation, and S4 physical I2C IMU/magnetometer
drivers. Samples carry source, clock domain, epoch, timestamps, validity and
units. The estimator refuses stale, incompatible or insufficiently observable
data rather than inventing valid zeros. Stationary gyro calibration and
accelerometer/magnetometer calibration are separate from the Ground Station's
three-face IMU mounting alignment.

The Ground Station calibration aligns the sensor frame to cube axes and
estimates a stationary gyro bias from three distinct face-up poses. It can
provide a local magnetic heading reference, but it does not replace full
accelerometer scale/bias or magnetometer hard/soft-iron calibration. A completed
alignment is atomically saved in the local Ground Station file
`~/.cube_adcs_calibration.json`; it is not persisted to Cube firmware. Separate
Ground Station windows load the saved alignment at startup, so an already-open
window must be restarted after calibration to load it.

### Control, motor transport and visual processing

The firmware already has portable building blocks:

- C4: three wheel-relative-speed PI controllers with limits and integral reset.
- C5: quaternion attitude/body-rate control and estimation composition.
- C6: mode/reference ownership, leases, freshness/provenance validation,
  explicit arm/disarm, fault latching, torque limits and hardware-origin denial.
- C7: optional SPI/MCP2518FD and moteus framing plus read-only motor feedback.
- S6: camera projection/image contracts.
- S7: fixed-workspace grayscale black-target detector, centroid, ambiguity and
  unavailable states.
- S8: timestamped attitude history, camera-latency compensation, visual target
  tracking and geometry.
- C9: bounded visual attitude-reference generation feeding C6/C5.

These portable modules are host-tested, with ESP32 compile coverage and
simulation evidence. That is not the same as runtime activation on the board.
The C8 candidate source can read configured IMU/MAG and OV5640 paths and
publish telemetry over USB and Wi-Fi/TCP. Its checked-in/default board
profile has no reviewed MCP2518FD/moteus mapping, so motor-check and
stabilization capabilities remain disabled and default application mode remains
Standby.

## Simulator as a development reference

The closest simulator reference is `webcam3d`, documented in
[`Simulator-principles.md`](Simulator-principles.md) and
[`Docs/Simulator/WEBCAM_3D.md`](Docs/simulator/WEBCAM_3D.md). Reuse its
quaternion reference flow, shortest-arc attitude error, body-to-wheel torque
sign, bounded slew, dark-point centroid, two-axis visual pointing and
world-up leveling concepts.

Do not copy its numerical values into the cube. Its inertia and orthogonal
wheel mounting are hypothetical; motors are ideal; the controller sees the
plant's true state; camera settings are assumptions; its browser detector is
not the onboard detector. The physical implementation should reuse portable
C++ S1–S9/C1–C10 modules and derive configuration from measured hardware.

## Proposed feature behavior

### USB and Wi-Fi monitoring

Keep all monitor pages source-aware. Show the data source and age, distinguish
raw from calibrated channels, and surface unavailable/stale/invalid states. USB
and Wi-Fi use the same telemetry parser and expose consistent units, capture
timestamps and image metadata. The C8 Wi-Fi producer uses bounded JPEG chunks;
the Ground Station reassembles frames with CRC and rejects older late frames.
Do not send commands on the diagnostics-only USB path.

### Motor check

The requested UI accepts a percentage and activates each of the three motors
in sequence for one second. The user-provided range is 5 A continuous current
and a 12 V continuous motor-voltage limit. For this project, 10% means a 0.5 A
Q-current request, each allowed 10-point step is 0.5 A, and the 50% hard
ceiling is 2.5 A. The mj5208 manufacturer page does not publish that
continuous rating, so preserve it as user-provided hardware information. The
12 V motor limit is not the 22.5–23 V controller input-bus measurement; its
meaning and enforcement under current mode must be established before physical
output. The sequencer has operator start, motor index and phase status, a
one-second per-channel limit, 100 ms controller watchdog refreshed every
50 ms, fault feedback, abort, link-loss stop and no retry. Capability
discovery keeps the button disabled unless the device advertises a reviewed
profile.

The Ground Station has a capability-gated Motor Check panel and
`MOTOR_CHECK_START` / `MOTOR_CHECK_ABORT` / `MOTOR_CHECK_STATUS` protocol. The
portable C++ sequencer enforces one wheel at a time, one-second slots, a 100 ms
controller watchdog refreshed every 50 ms, a 10% initial ceiling, and at most
10 percentage points of increase after a completed run. Abort, link loss,
missed refresh, clock reversal and output failure request all-wheel stop. The
moteus adapter sends current mode 9, Q current and D current zero. After Mode=0
it sends a status query and requires a correlated Mode=0/Fault=0 reply within
100 ms before advancing. USB TMTC transport and conditional handler injection
are present, but the C8 board profile remains unverified and the actuator
adapter stays disabled. The separate USB diagnostics recorder remains
receive-only.

On 2026-11-27, the preserved original `cubo` firmware was used for seven
three-axis motor-check sequences over its Wi-Fi TCP/CAN bridge. Each slot
requested mode 9, Q current 1.2 A, D current 0 A, and a 100 ms watchdog refreshed
about every 50 ms; mode 0 was sent twice after each one-second slot. The final
repeat used two seconds between motors. The operator confirmed visible motion
in X → Y → Z order; the controllers reported mode 0 and fault 0 after the
checks. The latest sequence had no programmed dwell between motors, only stop
and status verification. The first two sequences measured Q current of
approximately 1.0–1.6 A where captured. The active original firmware did not
provide raw IMU/magnetometer samples over USB during the test; its `/log` only
contained stationary gyro-bias diagnostics, so no sensor/motor time-series
correlation is claimed.
This request is a current setpoint, not a verified 10% power/torque mapping.
See [motor-check log](Docs/integration/MOTOR_CHECK_LOG_2026-11-27.md).

The recovered original app's runtime map is X=CAN0/node1, Y=CAN1/node1,
Z=CAN2/node1. This is live-tested evidence for that firmware, not yet a C8
profile. Its recovered three-CS table (GPIO2/3/4) conflicts with the supplied
board design (one MCP2518FD, CS GPIO3, INT GPIO4); a C8 single-CS probe returned
ambiguous all-zero DEVID/OSC values. Keep C8 disabled until physical topology,
oscillator and bit timing are reconciled. The original firmware's controller
status and stop behavior passed the reported checks, but C8 USB watchdog,
disconnect stop and physical current response still need acceptance on the
actual configured board.

### PID configuration

The Cube-side catalog is named and versioned, validates gains and limits, and
supports five records with list/save/select/delete and NVS persistence. The
local attitude runtime reads the selected record and maps it to the controller.
The default board profile does not provide validated hardware feedback and
output limits, so PID values are not yet driving physical motors. Verify exact
stored values across reboot and tune against measured telemetry and bounded
tests; do not copy simulator gains without hardware identification.

### Attitude stabilization target

The Overview UI requires saved attitude calibration and allows selection of a
cube face (+X/-X/+Y/-Y/+Z/-Z) and desired world/origin axis
(+Ox/-Ox/+Oy/-Oy/+Oz/-Oz). It previews a quaternion target. The Cube-local
runtime validates calibration, fresh hardware attitude and wheel feedback,
active PID preset, timing, torque limits and stop behavior; it owns the
closed-loop attitude controller. The generic Moteus adapter maps limited wheel
torque to explicit node/bus addresses, enforces a hard cap no greater than half
the configured rated torque, and confirms each stop with Mode=0 and Fault=0.
This profile remains unset and the physical command is unavailable until its
hardware facts are established. The virtual view continues to follow measured
estimator telemetry, not an independent animation.

### Camera point-centering

The shared USB/Wi-Fi image panel has a six-face dropdown (default +X), an editable
horizontal FOV, a red centroid overlay, and pitch/roll offsets in the camera
image frame. The user measured an approximate 12 mm visible horizontal span at
10 mm from the lens, which gives HFOV ≈ 61.9°. For the incoming 160×120
frames, the viewer derives VFOV ≈ 48.5° from the 4:3 frame ratio, assuming
square pixels. This is an estimate; a direct vertical-span measurement can
replace it later without cropping or changing the displayed image ratio.
The current Ground Station detector is a host-side display aid. The dropdown records the selected face but does not yet rotate
the offsets through a measured camera-to-body mounting calibration. It does
not command motors.

The final point-centering path must offer the camera mounting face. Camera model configuration
must include sensor-to-body rotation, intrinsics, optical center, focal lengths,
image orientation and capture timestamp. Detector centroid `(u,v)` is compared
with calibrated reference pixel `(cx,cy)`; project that offset to a body-frame
ray/error with explicit signs. The requested two-axis error is pitch/elevation
and roll/azimuth as defined by the calibrated face frame—avoid assuming a
single fixed sign for all six faces. Draw a red circle around detected center
and show the numeric offsets and detection status. Pass a valid timestamped
observation into S8/C9, which compensates latency and limits references; route
the reference through C6/C5 only after explicit arming and hardware acceptance.
One point does not observe rotation about its line of sight, so roll must come
from an agreed leveling or inertial reference.

## Next steps, in the user's priority order

The current work queue is **find motor range → three-axis motor check → +Ox
stabilization**. The earlier one-wheel/yaw stage in the student presentation is
considered passed by the user; it is not the target for current acceptance. The
five Level-6 vision/robustness demonstrations remain later work.

1. **Find and bound the usable motor range.** The user supplies 5 A continuous
   current and 12 V continuous motor voltage for the mj5208. Plan 0.5 A at 10%,
   increase by at most 0.5 A, and stop at 2.5 A (50%). Identify the live
   firmware; read each moteus current/power/thermal limits; determine how the
   12 V motor limit applies with the 22.5–23 V controller input bus; and verify
   actual MCP/CAN topology, node IDs and wheel mapping. Record measured Q
   current, speed, voltage, temperature and faults. The old 1.2 A command is
   historical evidence for that legacy image only.
2. **Complete the three-axis motor check.** Once the range and live output
   profile are accepted, run X, Y and Z separately with one-second slots,
   explicit stop/readback, fresh telemetry and an immediate abort path. Verify
   physical axis/sign, current/speed response and no controller faults. The
   original firmware's X→Y→Z checks are useful precedent, but do not prove C8's
   shared-bus mapping or stop behavior.
3. **Commission +Ox stabilization.** Use the Cube-local PID loop, the saved
   three-face calibration, fresh attitude and motor feedback, and a low bounded
   output. Record initial error, peak error, settle time, steady-state error,
   current, speed and faults; abort on stale feedback, unexpected motion or
   saturation. Tune only between safe runs, then repeat the same target test.
   Do not begin visual centering or the PDF's five Level-6 tests yet.

After these priorities, measure attitude accuracy/drift, validate camera
geometry and verify named PID persistence on the deployed image. Then continue
with image centering and the presentation's later acceptance levels. Keep the
saved host attitude calibration; do not recalibrate unless it is lost or the
sensor mounting changes.

The C8 physical motor profile remains disabled until range discovery verifies
the hardware path and stop behavior. The supplied design shows one MCP2518FD
on GPIO7/8/9, CS3, INT4 and three moteus units; the recovered legacy firmware
used three buses at CS2/3/4 with node 1 on each. Current C8 has one shared-bus
profile seam, old bridge ports are closed, and the read-only SPI probe was
ambiguous. Confirm installed MCP count/topology and clock/timing, live moteus
node IDs and controller settings while completing priority 1. See [student
presentation requirements](Docs/integration/STUDENT_PRESENTATION_REQUIREMENTS.md)
for all seven capability levels and later measurable acceptance tests.

## Source map

- `Ground_Station/ground_station/app.py`, `transport.py`, `sensor_telemetry.py` — shared USB
  and Wi-Fi Ground Station telemetry, commands, plots and Overview.
- `Ground_Station/ground_station/imu_calibration.py`, `cube3d.py`, `render.py`, `widgets.py` —
  three-face local attitude alignment, persistence and rendering.
- `Ground_Station/ground_station/target_image.py`, `camera_frames.py` — dark-point overlay,
  camera-frame pitch/roll error and bounded JPEG frame reassembly on either link.
- `Ground_Station/ground_station/stabilization_math.py` — local face/origin target quaternion
  preview; `stabilization_trials.py` — five-run acceptance evaluator (does not
  issue commands); `motor_test.py` — host-side sequence model.
- `Ground_Station/ground_station/pid_presets.py`, `tmtc_commands.py` — Ground Station preset
  messages and controls.
- `Cube_Firmware/components/adcs_core/` — portable sensing, estimation, PID catalog,
  C4/C5/C6 control, image and visual-tracking modules.
- `Cube_Firmware/components/adcs_tmtc/` — shared USB/TCP protocol and telemetry
  publisher.
- `Cube_Firmware/components/adcs_runtime/` — C8 sensor/camera runtime, Wi-Fi/USB
  sessions, NVS PID catalog and fail-closed motor-check handler.
- `Cube_Firmware/components/motor_transport/` — SPI/MCP2518FD and moteus transport;
  no approved physical profile is enabled.
- `tools/wsl_cube_wifi_relay.ps1` — Windows loopback relay used when mirrored
  WSL cannot route directly to the Cube hotspot.
- `Cube_Firmware/tools/sensing_recorder/` — standalone USB IMU/MAG/JPEG recorder.
- `Docs/firmware/C8_RUNTIME.md`, `C9_VISUAL_CONTROL.md`, `C10_READINESS.md`,
  `VIO_PLAN.md` — design evidence and open Cube-side gates.
- `Docs/integration/CURRENT_STATUS.md` — current commissioning state and next
  actions. The dated history is preserved in
  `Docs/integration/IMPLEMENTATION_LOG_2026-11-27_28.md`.
