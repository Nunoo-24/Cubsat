# Simulator principles

Status reviewed: 27 November 2026. This document records what the repository's
simulator actually does, how its control and vision loop is built, and which
ideas can transfer to the physical Cube. Simulator values and tests are not
hardware measurements.

## Purpose and scope

The simulator is a host-side development and demonstration environment for
attitude motion, ground-station telemetry, visual pointing, and controller
experiments. Its three-wheel `webcam3d` profile is the closest reference for the
real three-axis cube. It also retains simpler sine, static, unavailable, yaw,
and one-axis dynamics profiles for protocol and regression testing.

The key separation is:

```text
scenario and user input -> controller -> motor-torque allocation -> plant
     -> simulated sensors / rendered view / telemetry -> Ground Station
```

The simulator is explicit about its provenance: the 3D plant and demo controller
use assumed parameters and ideal state. The webcam demonstration is not the
real camera mounted on the cube, the Python detector/controller are not onboard
firmware, and this path does not establish SIL/PIL or hardware performance.

## Three-axis plant and coordinate conventions

`Simulator/dynamics/three_axis.py` implements `ThreeWheelPlant`, one coupled
rigid body with three axisymmetric reaction wheels. State consists of:

- body-to-world Hamilton quaternion `q_WB`, stored scalar-first as `(w,x,y,z)`;
- body angular rate `omega`, in rad/s and body coordinates;
- three wheel rates relative to the body, in rad/s;
- simulation time and run epoch/identity.

Body axes are right-handed: +X forward, +Y left, +Z up. At identity, world and
body axes coincide. Euler angles are derived for display using
`Rz(yaw) Ry(pitch) Rx(roll)`; the plant integrates the quaternion, not Euler
angles. Euler display has its expected singularity near pitch +/-90 degrees.

Wheel axes form the columns of allocation matrix `A`. Let `J_lock` be locked
body/assembly inertia, `Js` the diagonal wheel axial inertias, `Omega` the
relative wheel rates, `u` the motor torque applied to each wheel, and `L_ext`
external body torque. The coupled model uses total body-frame momentum
`H_B = J_lock*omega + A*Js*Omega` and the body-frame transport equation. In
compact form:

```text
J_eff * omega_dot = L_ext - A*u - omega x H_B
Omega_dot         = inverse(Js)*u - transpose(A)*omega_dot
J_eff             = J_lock - A*Js*transpose(A)
q_dot             = 0.5 * q_WB (x) (0, omega)
```

The implementation validates finite values, positive inertias, unit axes, and
full-rank wheel allocation. It advances with RK4 and bounded substeps (1 ms
default), normalizes quaternion results, and commits candidate steps atomically
so invalid integration does not partly mutate state. Wheel absolute axial rate
is relative rate plus the body-rate projection on that wheel axis.

`Parameters3D.hypothetical_orthogonal()` is a fixture, not the cube's measured
configuration: it assumes orthogonal X/Y/Z wheel axes, diagonal body inertia
`(0.021, 0.026, 0.031) kg m^2`, and `0.001 kg m^2` per wheel. Real wheel axes,
inertias, friction, torque response and mechanical limits must be measured or
provided by the hardware owners before transferring parameters.

The older `Simulator/dynamics/yaw.py` is a separate one-axis analytical
regression. Do not treat that yaw model as the three-wheel kit.

## Controller, PID settings and motor actuation

`Simulator/tracking.py` contains `DemoController`; `Simulator/pointing3d.py`
owns `ThreeAxisTrackingScenario`, references, event processing and integration
scheduling. Its attitude path computes the shortest quaternion error in body
coordinates, forms a bounded body-torque request, maps it to wheel torque, and
applies per-wheel limits. The default three-axis gains are:

| Setting | Simulator default | Meaning |
|---|---:|---|
| Kp | 0.08 N m/rad | attitude error to torque |
| Kd | 0.06 N m s/rad | body-rate damping |
| Ki | 0 | integral disabled by default |
| torque cap | 0.01 N m per motor | independent output saturation |
| reference slew | 30 deg/s | limits how quickly desired quaternion moves |
| wheel relative-rate guard | 40 rad/s | suppresses torque that would further accelerate an over-limit wheel |

The integral path can be enabled/configured; it is clamped and is only advanced
near the reference when the reference is not slewing and the wheel guard is not
active. Default simulator behavior is PD. These are demonstration settings and
are not cube PID values or safe physical limits.

Wheel torque allocation solves `A*u = -tau_body`: motor torque on the wheel
produces the opposite body reaction. The controller clips each wheel request
independently and prevents outward torque at its configured wheel-speed guard.
This guard is not a guaranteed hard speed bound under coupled body motion,
latency, or external acceleration. The simulated motor responds immediately;
there is no identified lag, deadband, friction, current limit, thermal model,
driver fault, or watchdog. There is no gyro feed-forward in the demo allocation.

The scenario accepts commands such as `SET_CONTROL_GAINS`, `HOLD`, `TURN_BY`,
`SPIN`, `RETURN_TO_ZERO`, `POINT_AT`, `SEARCH_START`, and `STOP` over its
simulator TMTC session. Search can reacquire a target; the separate
`webcam3d` policy holds the last known direction on loss and reports degraded
state rather than inventing zero error. Ground-station presets are not
automatically hardware-tuned or cube-persistent configurations.

Control opportunities run on a 10 ms schedule, camera capture opportunities on
50 ms, and plant integration retains elapsed time using substeps. Reference
slew is applied per controller interval, not per browser redraw. This scheduling
is deterministic host simulation behavior, not an ESP32 timing guarantee.

## Image processing and visual pointing

The demo has two distinct image paths. They must not be confused with onboard
camera capture.

### Webcam/replay detector

`Simulator/web/webcam.js` reads a user-started local browser camera, or a
synthetic replay. The page never silently enables the camera. The browser
`Simulator/web/point-detector.js` converts RGBA pixels to grayscale, thresholds
dark pixels (default threshold 70), flood-fills connected components, rejects
border-touching, wrongly sized, diffuse, or similarly sized competing blobs,
and calculates a centroid and heuristic compactness score. The overlay is teal
in this simulator. The score is not a probability.

Raw webcam images remain in the browser; only centroid, score and timing
metadata are sent to the loopback simulator endpoint. Camera permission loss,
missing input, ambiguous target and stale frames are surfaced. No image upload
or persistence is part of this local demo.

### Geometry and reference generation

The simulator assumes a pinhole camera. For its external view the default
horizontal field of view is 60 degrees; the synthetic virtual camera uses an
assumed 100 degrees. Optical center, image-axis signs, boresight, and extrinsics
are configuration assumptions, not measured calibration. A pixel offset maps
to a unit camera/body ray, then the pose at session start anchors that ray in the
world frame.

One point provides two pointing degrees of freedom. In `webcam3d`, the desired
body +X axis points along the target direction, while world-up supplies the
third rotational reference (level/zero roll). At a target parallel to world-up,
heading is underdetermined and the implementation rejects or deterministically
handles the degenerate geometry rather than claiming a fully observed pose.

Two feedback routes are available:

1. **Angular reference + ideal state:** use the mapped direction directly as
   the target and let the demo controller compare against ideal plant attitude.
2. **Synthetic virtual camera + ideal state:** render a synthetic point from
   the simulated pose, detect it in a 160x120 image, and use the known ideal
   capture quaternion to compensate image capture pose before constructing a
   world target.

The second route exercises projection, detection and capture-pose bookkeeping;
it still does not use real cube imagery, a physical camera model, an IMU
estimator, camera latency measurement, or the C++ S1/S7/S8/C9 path.

On target loss, the reference holds the last world direction and marks the
state degraded. Reacquisition passes through the quaternion slew limiter. It
does not initiate a search in the three-axis demo. Invalid plant/controller
state stops the simulator rather than representing embedded fault handling.

## Ground-station view and telemetry

`Simulator/web/dashboard.js`, `scene.js`, and `index.html` render the physical
plant quaternion, cube scene, camera preview, Euler display, rates, wheel
relative/absolute speeds, motor torques, momentum and time histories. UI reads
do not advance physics. The simulator has its own local scene controls and
scenario-input HTTP API; those controls are not Ground Station telecommands.

The `webcam3d` network profile adds full `ATTITUDE_3D_DATA` and control/camera
status messages alongside existing telemetry. Legacy profiles retain scalar
yaw telemetry. Ground Station-to-device commands follow the versioned ICD and
capability discovery; simulator scene reset/point placement stays in the
simulator UI.

## What to reuse for the real cube

Reuse the explicit boundaries and behavior, not the demo constants:

1. keep sensor acquisition, calibration, attitude estimation, reference
   generation, control law, actuation allocation, driver and telemetry as
   separate testable layers;
2. represent attitude with a quaternion and preserve frame, unit, source,
   validity, timestamp and clock-domain metadata end-to-end;
3. map body reaction torque to wheel torque with the measured mounting matrix
   and verify sign conventions on a safe test setup;
4. limit reference rate and motor commands, check fresh feedback before motion,
   and explicitly distinguish stop/disable from braking;
5. for visual control, map centroid through measured intrinsics/extrinsics,
   compensate the camera timestamp with measured attitude history, and treat
   missing/ambiguous/stale target as unavailable rather than zero error;
6. compare the simulator against independent equations and use hardware
   measurements for real gains, inertias, sign maps, limits and acceptance.

The intended physical path already has analogous portable modules under
`Cube_Firmware/components/adcs_core`: S1 types, S2 acquisition, S3 calibration and
estimation, C4 wheel-speed control, C5 body control, C6 guarded application,
S7 target detection, S8 visual/inertial tracking and C9 visual reference
generation. Those are a stronger starting point for firmware than copying the
Python demo controller into `app_main.cpp`. Their existence is not the same as
being enabled on the board.

## Student-brief development levels and current priority

The accompanying student presentation defines seven **capability levels**:
startup/telemetry; wheel speed; attitude estimation; angle step response; point
detection; autonomous target pointing; and robustness demonstrations. It also
defines a separate realism ladder—**Model → SIL → PIL → HIL**—which can progress
alongside capabilities. These are planning/acceptance frameworks, not proof
that the current repository already has shared Simulator/firmware runtime code.
The full source criteria and all five Level-6 tests are transcribed in
[`Docs/integration/STUDENT_PRESENTATION_REQUIREMENTS.md`](Docs/integration/STUDENT_PRESENTATION_REQUIREMENTS.md).

The user's current hardware priorities are **find motor range → three-axis
motor check → +Ox stabilization**. The presentation's earlier one-wheel/yaw
phase is considered passed; the yaw-only analytical model above is not a proxy
for present three-axis acceptance. Treat the presentation's five final visual
robustness tests as later work. Simulation can prepare target math, control
contracts, logging and test fixtures, but cannot establish a safe mj5208 current
limit, discover the fitted wheel mapping, or count as physical motor/
stabilization runs. Transfer measured motor/geometry parameters only after
hardware characterization; keep the demo gains and assumed plant distinct.

## Source map

- `Simulator/dynamics/three_axis.py` — coupled quaternion/three-wheel plant.
- `Simulator/pointing3d.py` — scenario integration, reference and motor limits.
- `Simulator/tracking.py` — demo controller and gains.
- `Simulator/web/point-detector.js`, `webcam.js` — browser detector and local input.
- `Simulator/vision.py` — host-side point detector.
- `Docs/Simulator/WEBCAM_3D.md` — operation, data flow, assumptions and limits.
- `Docs/dynamics/THREE_AXIS.md` — dynamics equations and validation.
- `Docs/TMTC_ICD_v0.5.md` — Simulator/Ground Station command vocabulary.
