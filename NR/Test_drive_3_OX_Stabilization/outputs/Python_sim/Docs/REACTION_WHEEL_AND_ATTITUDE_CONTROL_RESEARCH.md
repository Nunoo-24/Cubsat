# Reaction-wheel and attitude-control research for the three-axis Cube

**Purpose:** research foundation for the next physical-control work, beginning
with the +Ox stabilization test. This document records research and project
evidence; it does not enable motors, approve gains, or claim a hardware test.

**Scope:** the present Cube has three wheels, one intended for each body axis,
and is intended to move freely in a three-ring gimbal. The mission is to command
the Cube's attitude by changing wheel momentum, then later to point the camera
at a detected target. The precise assembled wheel-axis matrix, inertia,
friction, actuator limits, camera calibration, and real-time performance must
still be established from the hardware.

## Main conclusions

1. A reaction wheel changes body attitude through **motor torque and wheel
   angular-momentum change**. Wheel RPM is useful feedback and may be a useful
   inner-loop setpoint, but three wheel-speed numbers are not themselves a
   direct attitude command. The controller must account for body attitude/rate,
   wheel response, axis signs, coupling, saturation, and the wheel-speed limits.
2. The ETH Cubli is a strong precedent for three-axis reaction-wheel actuation,
   modelling, system identification, estimation, and embedded control. Its
   important difference is that it balances on an edge or corner, so gravity
   creates a destabilizing pendulum torque. A Cube suspended freely in a gimbal
   has different mechanics. Copy its ideas and workflow, not its plant model or
   gains.
3. VINS-Mono is a research-grade monocular visual-inertial odometry/SLAM
   system. It solves a broader problem than this Cube initially needs. For a
   single visible point, calibrated camera geometry gives a bearing with two
   angular degrees of freedom; gyro/attitude history can compensate camera
   delay. A point alone does not observe roll about its own line of sight or
   metric distance. VINS-Mono is useful for studying calibration, timing,
   initialization, failure recovery, and visual-inertial fusion, but it is not
   automatically the right estimator to port to an ESP32-S3.
4. This repository already contains portable host-tested sensing and control
   building blocks, including an MEKF, wheel-speed PI, attitude/body-rate
   control, guarded application logic, and visual-target coordination. Their
   simulation results are not physical acceptance. The hardware-facing motor
   path, local board configuration, calibration, timing, safety limits, and
   supervised experiments remain gated.

## What reaction wheels do

Let `u_i` be electromagnetic motor torque **on wheel i**, `J_wi` its axial
rotor inertia, and `a_i` its unit spin axis expressed in the Cube body frame.
Ignoring external torque for a moment, the motor applies the equal-and-opposite
reaction `-a_i u_i` to the body. The body does not get pushed by the air or the
lab; internal motor action redistributes angular momentum between body and
wheels. External gimbal/bearing torque, cable torque, or contact with the bench
can change the Cube's angular momentum and must be modelled or measured
separately.

For three wheels, collect the axes as columns of the mounting matrix
`A = [a_1 a_2 a_3]`, the motor torques as `u`, and the desired **body reaction**
torque as `tau_body`. In the simple full-rank static allocation,

```text
A u = -tau_body
```

For perfectly orthogonal axes this reduces to one signed channel per axis. In
the actual unit, signs, cross-axis alignment, and scale belong to a measured
mounting/actuator map. If `A` is not full rank, three independent body-axis
torques cannot be requested. Even with full rank, individual torque and speed
limits constrain which body-torque vectors are currently feasible.

The angular momentum in body coordinates includes body rotation and all wheel
spin momentum. With no external torque, total **world-frame** angular momentum
is conserved. A wheel accelerating positively about its axis initially
accelerates the body negatively about that axis; when the wheel reaches a
steady speed, it is no longer producing sustained reaction torque just because
it is spinning. This is the key distinction between actuation and wheel
momentum storage.

The project’s three-axis ideal plant writes the coupled model as

```text
J_eff * omega_dot = tau_external - A*u - omega × H_body
Omega_dot         = Js^-1*u - Aᵀ*omega_dot
q_dot             = 0.5 * q ⊗ (0, omega)
```

where `Omega` is each wheel's speed relative to the body, while its absolute
axial rate is `Omega_i + a_iᵀ omega`. The `omega × H_body` gyroscopic term couples
axes. Three independent one-axis plants are only a useful reduction near
single-axis motion; they are not the complete three-wheel system. These are
ideal rigid-body equations. They do not yet identify this assembly's gimbal
friction, actuator lag, mass properties, motor constants, compliance, or
hardware torque/current conversion.

### A better interpretation of “ganging velocities”

The intuitive idea is right that the wheels are coordinated to move the Cube.
For attitude control, however, the high-level loop should calculate a desired
body torque (or rate/attitude correction), then allocate torque to the wheels.
Changing a wheel-speed setpoint is an indirect way to produce acceleration
through a speed controller; it has different saturation and transient
behaviour. Once the wheel reaches that setpoint, its torque can fall toward
zero and the body may coast. A velocity loop is appropriate for a wheel-speed
test and may be an inner actuator loop if designed with the outer attitude
controller. It should not be confused with the outer attitude loop.

In this repository, C4 is a wheel-relative-speed PI controller that requests
wheel torque; C5 is an attitude/body-rate controller that requests wheel
torque through the allocator. They are distinct operating approaches. The
physical moteus mode and adapter selected for stabilization must match the
chosen control architecture. Do not cascade C4 into C5 by assumption or use
manual RPM controls as though they were an attitude controller.

## Cubli: what transfers and what does not

ETH Zurich’s [Cubli paper](https://ethz.ch/content/dam/ethz/special-interest/mavt/dynamic-systems-n-control/idsc-dam/Research_DAndrea/Cubli/Cubli_ECC2013.pdf)
describes a cube with reaction wheels mounted on three faces. Controlled wheel
torques let it balance on an edge or corner. The paper derives a multi-body
model, identifies parameters experimentally, estimates tilt, and reports
corner-balancing experiments. It is therefore a close precedent for the
three-wheel concept and, especially, for the need to identify the plant before
trusting controller gains.

The distinction is central: the Cubli is an **inverted pendulum** around a
small edge/corner support, with gravity acting through its centre-of-mass
offset. The project Cube is expected to hang in a three-ring gimbal, allowing
three rotations. If balanced at the gimbal intersection, its nominal dynamics
are closer to a free rigid body with internal wheels; residual imbalance,
bearing friction, cable forces, and gimbal coupling still create disturbances.
Cubli corner-balance gains and gravity terms therefore cannot be copied into
the +Ox test. The Cubli’s broader engineering process can be adapted:

- measure mass distribution and inertia;
- identify wheel response and body response from bounded experiments;
- estimate attitude/rate from sensors, and test that estimate against an
  independent reference;
- design and test a controller against a model that includes the real support
  mechanics;
- validate on hardware incrementally with measured limits and stops.

## Simulator inspection and evidence

I ran the repository’s documented simulator dynamics example:

```text
python3 -m Simulator.dynamics.examples
PASS: 12 trajectories, 202 samples each, common terminal time 2000123 us.
PASS: analytic state and external-impulse checks at all sample instants.
```

The generated files are under ignored `chat_outputs/dynamics_model/validation/`.
This example exercises the **single-axis ideal yaw model** with hypothetical
inertias, constant torque intervals, no controller, no sensor model, and no
friction. In its documented two-second `+0.002 N m` wheel-torque pulse, the
body reaches `-0.2 rad/s`, the relative wheel speed reaches `4.2 rad/s`, and
the body keeps rotating after torque is removed. This illustrates both the
opposite reaction sign and why “zero torque” is not a mechanical brake.

The `webcam3d` profile is the more relevant visual demonstration. Its
three-wheel plant integrates a quaternion, body rates and wheel rates with
coupling. Its Python demo controller uses a shortest-quaternion attitude error,
PD-like body-torque request, per-wheel clipping, and torque allocation. It has
two camera routes: an external browser webcam/replay route that uses an
ideal-state anchor, and a synthetic virtual camera that renders a point from
ideal plant attitude and reconstructs its direction at capture time. The
synthetic route is useful for understanding pixel-to-ray geometry, timestamp
association, and target loss/hold behaviour.

The simulator documentation explicitly labels these values as hypothetical:
orthogonal wheel axes, diagonal assembly inertias, wheel inertia, torque and
speed limits, gains, camera FOV, latency assumptions, and ideal instantaneous
motor torque. The physical truth may feed the demo controller. The profile does
not include a real camera-to-body calibration, real sensor estimator, actual
motor dynamics/current conversion, measured gimbal disturbances, ESP32 task
timing, or hardware fail-safe. It is a model/visual learning tool, not
firmware-in-the-loop, processor-in-the-loop, hardware-in-the-loop, or evidence
that these gains will work on the Cube.

There is a second, more relevant software evidence layer in the firmware docs:
compiled portable C4/C5/C6 code has been exercised around the hypothetical
coupled plant with synthetic sensor data. That is stronger evidence of code
integration than the Python webcam demo, but it remains simulation. The
repository’s [C10 readiness matrix](firmware/C10_READINESS.md) identifies
hardware acceptance still open, including the physical output/runtime path,
sensor calibration, timing, motor limits, and camera integration.

## Attitude and rate feedback

### What the controller needs

For an attitude hold, an estimator should provide a timestamped body-to-world
attitude quaternion, a bias-corrected body angular rate, validity/uncertainty,
and enough provenance to reject stale, mismatched, or invalid measurements.
Wheel feedback supplies measured relative wheel speeds and controller fault
state. The controller must not treat a missing sample as zero or substitute a
target RPM for measured RPM. Quaternion error is preferable to subtracting
Euler angles because it avoids wrap discontinuities and is well-defined through
most large rotations; a target near 180 degrees still needs an explicit
shortest-rotation/sign convention.

An accelerometer measures specific force, not gravity alone. During rotation,
motor vibration, or gimbal acceleration, it can be a poor gravity direction
measurement. A magnetometer can provide heading information, but nearby steel,
current-carrying wires, motors and wheel assemblies may distort its field.
Gyro integration gives responsive short-term rate/attitude propagation but
drifts with bias. Calibration, sensor-to-body mounting, timestamps, rejection
gates and uncertainty therefore matter as much as the named filter.

### Estimator options and fit to this project

| Approach | What it offers | Limitations and use here |
|---|---|---|
| Gyro integration only | Very fast body-rate propagation; works over short intervals and is useful between slower observations. | Bias integrates into attitude drift; cannot provide an indefinitely stable absolute heading alone. Useful as propagation, not as the only long-duration reference. |
| Mahony nonlinear complementary observer | Low-compute quaternion/SO(3) observer that corrects gyro propagation with reference directions and can estimate gyro bias. | Requires reliable reference vectors and careful handling of acceleration/magnetic disturbance. A useful small embedded comparison baseline. |
| Madgwick gradient-descent AHRS | Computationally light quaternion filter for gyro/accelerometer and optionally magnetometer; straightforward reference implementation. | Tuning and disturbance rejection must be measured on this Cube. Its common reference implementation should not be assumed to provide the same uncertainty/fault semantics as this repository’s S1 estimator. |
| Error-state/MEKF | Explicit attitude-error covariance and gyro-bias state, multi-rate sensor updates, innovation gates, and uncertainty for downstream control. | More code and tuning work; model/noise parameters and timing must be measured. The project already implements a 6-state MEKF in S3, so compare alternatives against that existing baseline rather than starting from scratch. |
| VINS-Mono (monocular VIO/SLAM) | Tightly couples camera feature tracks and IMU preintegration for metric motion estimates; includes initialization, online camera–IMU calibration, relocalization and loop closure in the published system. | Solves full visual-inertial odometry/SLAM, including translation and map/loop-closure problems. The original implementation uses ROS, OpenCV, Ceres and DBoW2 and its paper reports desktop-class compute. A single fixed target point and an attitude-hold loop do not need the whole stack; portability, CPU/RAM, camera calibration, feature-rich scenery and target-specific behaviour would need substantial proof. Study the methods; do not assume a direct ESP32 port. |

The [VINS-Mono paper](https://arxiv.org/abs/1708.03852) and [upstream repository](https://github.com/HKUST-Aerial-Robotics/VINS-Mono)
are useful reading. The paper distinguishes loosely coupled pipelines from its
tightly coupled feature/IMU optimization and discusses temporal/extrinsic
calibration and recovery. The repository’s stated build prerequisites include
ROS and Ceres, which is an important practical portability signal. For this
Cube, first establish a calibrated S3 attitude estimator and use the camera as a
target-bearing sensor; consider full VIO only if the mission later requires
position/velocity or the target geometry cannot support the simpler bearing
controller.

The project’s current [S3 estimator design](firmware/S3_CALIBRATION_AND_ESTIMATION.md)
uses a multiplicative/error-state EKF with quaternion attitude and residual gyro
bias, accelerometer tilt correction, and heading-only magnetometer correction.
Its code and simulation scenario are not physical sensor evidence. The starting
configuration is expressly simulation-tuned, and the documents say that real
mounting, calibration, logs, motor magnetic interference, and ESP32-S3 compute
time still need measurement. A sensible research comparison is therefore:

1. preserve the current MEKF as the candidate baseline;
2. implement/replay Mahony or Madgwick only against the same recorded sensor
   data and independent truth, if comparison would answer a real question;
3. evaluate attitude error, gyro-bias/drift, response to motor vibration and
   magnetic disturbance, rejected-sample handling, uncertainty/validity,
   execution time, and memory;
4. keep the method with the best evidence and simplest acceptable embedded
   behaviour. Do not change estimator solely because a popular algorithm is
   available.

### Sensor identity and measurements still needed

Project records say the assembly previously returned an IMU identity consistent
with MPU-6500 at address `0x69`, while the course BOM and estimator starting
configuration refer to MPU-6050; the magnetometer is identified as LIS3MDL in
the local profile. These are candidate profile/record facts, not a current
live readback. Record exact chip/revision, axis mapping, ODR, filter bandwidth,
range, saturation behaviour, and timestamp source on the actual board.

Before attitude control, obtain and retain:

- IMU and magnetometer mounting rotations into the declared Cube body axes;
- stationary gyro bias and noise, preferably Allan deviation across useful
  averaging times; accelerometer bias/scale/cross-axis calibration;
- six-face accelerometer calibration and a broad-orientation magnetometer
  calibration away from ferrous objects, then repeat with motors powered and
  spinning to quantify magnetic interference;
- raw, timestamped sensor logs during stillness, hand rotation, gimbal motion,
  and motor-only runs; report dropped samples, gaps, saturation, vibration,
  estimator innovations and confidence;
- an independent attitude truth/reference suitable for the gimbal experiment,
  plus the alignment between that reference and Cube axes;
- real estimator execution-time and scheduling-jitter measurements on the
  ESP32-S3 under the combined sensor, motor-polling, camera and communication
  load that will be used.

The estimator’s initialization assumption must match the experiment. “Initial
heading is world X” gives a local relative frame; it does not establish
geographic or externally known heading. A +Ox hold test should define its
reference frame, target face/vector, permitted initial attitude, and how the
reference is independently checked.

## PID and attitude-control design

### Start with a two-loop interpretation

A useful baseline for this Cube is an outer attitude loop that converts
quaternion attitude error into a bounded desired body rate, followed by a rate
loop that uses measured gyro rate to request body torque. The derivative-like
rate feedback damps motion without numerically differentiating noisy Euler
angles. The allocator maps body reaction torque to motor-on-wheel torque, then
the physical adapter enforces the approved torque/current and wheel-speed
limits. The sign conversion occurs once at the allocator/driver boundary and
is verified on hardware.

The project’s C5 software follows this structure: shortest quaternion error →
component-bounded body-rate reference → proportional body-rate feedback → C3
wheel allocation/guards. It is currently a proportional rate law (PD-like
overall), without integral trim or gyro feedforward. C4 separately closes a PI
loop on measured wheel-relative speed. This split avoids confusing body
attitude control with “spin each wheel to an RPM.”

For one nearly decoupled axis near rest, a simplified model is

```text
J_body * theta_ddot ≈ -u + tau_disturbance
```

This helps reason about reaction sign and a local PD loop. It is not the final
three-axis model: the gimbal, wheel/body inertia, cross-axis coupling, motor
closed-loop mode, friction, and saturation must be identified. With a fixed
body proportional-derivative law, more proportional gain generally makes the
response more aggressive, while rate feedback adds damping; excessive gain
excites sampling delay, vibration, friction, or actuator limits. Gains therefore
come from an identified low-risk model and staged tests, not from simulator
defaults or a copied Cubli tune.

### Why not begin with full PID integral action

Integral action can reject a constant disturbance such as gimbal friction or
imbalance, but it accumulates while torque is saturated or while measurements
are stale. If used, define a bounded integral state, reset/hold rules on mode or
target changes, actuator-saturation anti-windup, and a fault policy. The
proportional rate loop already damps measured angular velocity, which is the
important derivative-like term. First characterize gimbal disturbances and
check whether a PD/rate design can meet the test criteria; introduce integral
trim only to address a measured steady error and validate its anti-windup.

For any loop, record the actual control interval `dt`; do not assume the
configured task period is the observed execution period. Timestamp sensor and
motor feedback independently. Bound commands and reference slew; reject stale
attitude, stale wheel data, unknown fault state, timing gaps, numerical faults,
and invalid actuator calibration. On any failure, request the reviewed
all-wheel stop and latch a state that needs deliberate recovery. An ACK is not
proof of output or physical stopping; verify fresh RPM decay/coast-down.

### A practical +Ox test sequence to design next

The +Ox code should run on the Cube. The Ground Station should request start,
request stop, select/record the approved preset, and display telemetry/logs; it
should not calculate the control signal. The portable local stabilizer already
exists as a coordinator, but `C10_READINESS.md` says there is no approved active
onboard actuation path yet and C6 hardware arming is denied. Treat the existing
code as an implementation seam requiring review and integration, not as
permission to activate motors.

Before the first physical closed loop, the next engineering work should define
and review:

1. **Configuration and geometry:** actual target attitude for +Ox, frame and
   sign conventions, verified wheel-to-(bus,node) map, wheel-axis matrix,
   motor polarity, IMU mounting, and calibration provenance.
2. **Plant characterization:** Cube/gimbal inertia or a defensible estimate,
   balance at the gimbal intersection, bearing breakaway/viscous friction,
   cable torque, each wheel's inertia and measured torque/speed response,
   coupling, and delays. Keep uncertainty ranges.
3. **Hardware limits:** controller readback, motor continuous thermal/current
   limit, safe current ceiling, corresponding torque and wheel-speed bounds,
   battery limits, temperature sensing, and watchdog/stop/coast behaviour.
   The project's 12 V, 5 A, 2.5 A and 0.05 N·m values are explicitly recorded
   as guesses; ±3,000 RPM is a project request bound, not a verified moteus
   hardware clamp. Do not use any of these guesses as a safe limit.
4. **Readiness and fault policy:** verified hardware profile, fresh calibrated
   attitude and all wheel feedback, known fault status, zero target/start
   state, adequate battery, single active Ground Station session, clear wheel
   area, present operator, and a tested independent stop path. Any stale/bad
   data, overrun, link loss, current/fault indication or controller-write
   failure must disable output and request stop.
5. **Staged experiments:** first prove estimator/sensor signs with motors
   disabled; then verify each actuator sign individually using the reviewed
   bounded motor-check procedure; then test small +Ox disturbances with
   conservative reviewed torque/rate bounds; increase one factor at a time
   only after pass criteria and stop behaviour are confirmed. Keep the
   operator physically supervising.
6. **Acceptance metrics:** define settling band, maximum attitude error/rate,
   dwell duration, overshoot, actuator demand, wheel speeds, data age, timing
   jitter, and abort criteria before running. Save raw sensor/motor logs,
   profile/configuration hash, firmware commit/image hash, PID preset, and
   operator notes. “STABILIZED” is meaningful only if it matches these agreed
   measures and the external truth reference.

No values for motor torque, current, gimbal disturbance, sample period, gains,
or acceptance thresholds are proposed here because their hardware evidence is
missing. Use simulated values only for named simulations.

## Later target tracking: camera, bearing, and VINS-Mono

The target detector already returns a point centroid and a camera-frame ray
using intrinsics. With a pinhole camera, approximate focal length in pixels as
`f = image_width / (2 tan(HFOV/2))`; after subtracting the calibrated optical
centre, a pixel `(u,v)` gives a normalized camera ray proportional to
`(1, -(u-cx)/f, -(v-cy)/f)` for the repository’s documented frame convention.
The ray must be rotated through the calibrated camera-to-body transform. A
point at the image centre corresponds to the boresight, not a complete 3D pose.
The horizontal/vertical pixel offsets define two angular errors. Roll around
the target line of sight requires a separate policy, such as retaining current
roll or using a valid inertial/world-up reference.

Camera observations arrive later than gyro samples. Associate each detection
with its **capture/exposure** time, look up/interpolate the attitude at that
time, and propagate the target bearing to the current control instant using
the intervening gyro motion. Do not timestamp a delayed image as if captured
“now.” On target loss, ambiguity, stale frame, bad camera calibration or
invalid attitude, do not manufacture a zero error. Hold only for a defined,
bounded timeout using fresh inertial data; after that disable tracking and
require a deliberate reacquisition/re-arm policy.

The repository’s S7/S8/C9 documents already capture these concepts: S7 maps a
detected dot to a ray; S8 maintains capture-time/gyro-coherent target memory;
C9 can form bounded attitude references; C10 still calls out the missing
onboard detector-to-reference adapter, calibrated camera, real latency, and
physical pointing acceptance. The C8 camera path and simulator’s browser
webcam are not proof that local camera detections drive local motor control.

For the later tracking goal, prioritize:

- measure horizontal and vertical FOV, optical centre, distortion, camera
  rotation relative to body, image mirroring, exposure/capture timestamp and
  processing latency on the assembled camera;
- run the detector on real captured images and measure detection rate, false
  detections, centroid/ray error, throughput and end-to-end age under motion;
- connect local capture → local detector → timestamped bearing → S8/C9
  reference generation → C6/C5 control, with explicit target loss/occlusion
  states and no Ground Station feedback loop;
- first prove camera signs with motors disabled, then replay recorded frames
  against recorded inertial data, then test in simulation with injected delay,
  noise, false detections and dropouts, before supervised hardware pointing.

VINS-Mono becomes relevant if the project needs a continuously estimated
camera/IMU trajectory or robust map-based relocalization, not merely a known
target's bearing. Even then, assess runtime resources, data quality, lighting,
texture, camera/IMU synchronization, lens model, calibration, and the GPLv3
license stated by the upstream repository before considering reuse.

## Evidence state from this project

The project files were read in the current snapshot checkout. The documented
one-axis simulator example was executed during this research. No tests were
run, no Cube was connected, and no motor command or firmware flash was issued.

| Topic | What the repository currently supports | What that does not prove |
|---|---|---|
| Manual three-wheel actuation | Ground Station manual signed RPM, separate measured/target plots; operator reports all three wheels moved. | A fully passed three-axis commissioning sequence; the third-wheel current-threshold block remains unresolved. |
| Wheel-speed control | C4 compiled PI and plant simulation with hypothetical values. | Real wheel torque/current conversion, motor limit, response, speed accuracy or hardware timing. |
| Attitude estimation/control | S3 MEKF and C5/C6 attitude/body-rate controller; host scenarios and ESP32 source/cross-build notes. | Correct real mounting/calibration, actual error/drift, runtime deadlines, Hardware arming or physical stabilization. |
| Physical output | C7 transport and moteus adapter source; C8 observational runtime and documented commissioning gates. | Reviewed active board map, authorized motor-output profile, validated all-wheel stop, fresh C8 board execution or PIL/HIL. |
| Camera target path | S6/S7/S8/C9 software and synthetic tests; camera capture/JPEG path is described in C8. | Accepted on-board target detection-to-control chain, real camera calibration/latency, >98%/15 fps hardware performance, or physical following. |
| Simulator | Ideal one-axis and coupled 3D plant, plus webcam/virtual-camera examples and compiled-control host simulations. | Hardware-derived plant fidelity, real sensor/actuator response, or safety/acceptance performance. |

The [Kanban](integration/COMMISSIONING_KANBAN.md) is the authoritative
commissioning board for its dated snapshot. It lists the third-wheel block,
Z telemetry quality, hardware-profile/build work and staged Model → SIL → PIL →
HIL validation as open. Later detailed C5–C10 and S3/S7/S8 documents add
software implementation and simulation evidence, while still marking physical
acceptance open. Keep those evidence classes separate when updating the board.

## Suggested reading order

1. This Cube’s [handoff](../HANDOFF.md), [physical baseline](integration/PHYSICAL_HARDWARE_BASELINE.md),
   and [commissioning Kanban](integration/COMMISSIONING_KANBAN.md).
2. [Coupled three-axis dynamics](dynamics/THREE_AXIS.md),
   [webcam3d simulator](simulator/WEBCAM_3D.md), and the executed
   [one-axis dynamics example](dynamics/SIMULATOR_INTEGRATION.md).
3. [S3 calibration and estimator](firmware/S3_CALIBRATION_AND_ESTIMATION.md),
   [C3 actuator mapping](firmware/C3_ACTUATOR.md),
   [C4 wheel speed](firmware/C4_WHEEL_SPEED.md),
   [C5 body control](firmware/C5_BODY_CONTROL.md),
   [C6 application](firmware/C6_CONTROL_APPLICATION.md),
   [C8 runtime](firmware/C8_RUNTIME.md),
   and [C10 readiness](firmware/C10_READINESS.md).
4. For point tracking, [S7 detection](firmware/S7_TARGET_DETECTION.md),
   [S8 visual/inertial coordination](firmware/S8_VISUAL_INERTIAL.md),
   [C9 visual control](firmware/C9_VISUAL_CONTROL.md), and
   [VIO plan](firmware/VIO_PLAN.md).
5. External foundations: the ETH [Cubli paper](https://ethz.ch/content/dam/ethz/special-interest/mavt/dynamic-systems-n-control/idsc-dam/Research_DAndrea/Cubli/Cubli_ECC2013.pdf),
   [VINS-Mono paper](https://arxiv.org/abs/1708.03852) and [source repository](https://github.com/HKUST-Aerial-Robotics/VINS-Mono),
   Mahony et al.’s [nonlinear complementary filter paper](https://doi.org/10.1109/TAC.2008.923738),
   Madgwick’s [orientation-filter report](https://x-io.co.uk/downloads/madgwick_internal_report.pdf),
   and NASA’s [CubeSat ADCS test/verification thesis](https://s3vi.ndc.nasa.gov/ssri-kb/static/resources/Test%20and%20Verification%20of%20a%20CubeSat%20Attitude%20Determination%20and%20Control%20System%20in%20Variable%20Magnetic%20Fields.pdf).

## Sources and their role

- Gajamohan et al., *The Cubli: A Reaction Wheel Based 3D Inverted Pendulum*,
  ETH Zurich, ECC 2013. Primary source for the three-face-wheel Cubli,
  multi-body derivation, parameter identification, estimator, and corner
  balancing. Its gravity-supported inverted-pendulum task differs from the
  project gimbal.
- Qin et al., *VINS-Mono: A Robust and Versatile Monocular Visual-Inertial
  State Estimator*, IEEE Transactions on Robotics 2018; [arXiv version](https://arxiv.org/abs/1708.03852).
  Primary source for tightly coupled monocular VIO, initialization, calibration,
  loop closure, and experimental platform details.
- [HKUST-Aerial-Robotics/VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono).
  Upstream source, build prerequisites, and GPLv3 license.
- Mahony, Hamel & Pflimlin, *Non-linear complementary filters on the special
  orthogonal group*, IEEE TAC 2008. Foundational nonlinear complementary
  observer reference for attitude estimation.
- Madgwick, *An efficient orientation filter for inertial and
  inertial/magnetic sensor arrays* (2010 report). Reference for a lightweight
  gradient-descent quaternion AHRS option.
- NASA/University report, *Test and Verification of a CubeSat Attitude
  Determination and Control System in Variable Magnetic Fields*. Secondary
  practical reference for reaction-wheel momentum exchange and attitude-control
  verification concepts.
- Project sources linked throughout. These establish what software/docs say
  and what was simulated; hardware facts remain limited to the evidence
  explicitly recorded in the handoff and commissioning files.
