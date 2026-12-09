# Three-wheel webcam pointing demonstration

23 October 2026. Host simulation feature; explicitly hypothetical hardware
parameters. Depends on the DYN1 integration in PR #13 until that PR is merged.
The user confirmed three supplied wheels and authorized the full 3D adaptation.
Wheel count is user-reported; actual mounting/inertias are not bench-verified.

## Run and operate

From this feature checkout with Python 3.10+ (standard library only):

```powershell
python -m Simulator --profile webcam3d --gui
```

Use `--port 5002 --gui-port 8002 --no-browser` if another simulator is running.
Open the printed **127.0.0.1** URL. The page never activates a camera on load.
Choose **Start webcam**, permit the browser to use the camera, and move one
isolated black point on a light background. The detector is deliberately simple;
competing dark objects, borders, darkness and motion blur can cause loss. Its
score is a compactness heuristic, not a calibrated probability. Adjust the dark
threshold if necessary. Permission denied, missing/disconnected camera and local
input failures have visible states. **Stop input** releases all camera tracks.
It stops the external scenario input; it does not freeze physics or disable the
demo hold controller. Closing the page also releases the tracks; timeout hold
then applies. No webcam image is saved or uploaded: only centroid, score and
timing metadata travel to the local simulator.

**Start synthetic replay** requires no camera/permission. It renders a moving
point in both image directions and removes it for two seconds every 12 seconds.
It exercises the browser detector and the same local ingress. Replay is labelled
as synthetic and is not evidence of a real webcam experiment. Choose the feedback
route before starting; stop/restart to change mapping or route.

Preserved profiles: default `sine`, `static`, `unavailable`, `dynamics` (DYN1)
and `webcam` (the limited Yaw tracking regression). They retain their old scalar
telemetry and behavior. The Yaw profile is not the complete three-wheel kit.

## Physical and control data flow

```text
external webcam/replay pixels -> point detector -> anchored world direction
  -> reference route OR synthetic virtual-camera route
  -> rate-limited quaternion reference / Python demonstration PD
  -> desired body reaction torque -> A*u = -tau_body -> per-motor limits
  -> coupled ThreeWheelPlant -> full physical quaternion/rates/three wheels
  -> dashboard, camera observation at the next capture, and host telemetry
```

Only `ThreeWheelPlant.step` changes physical attitude and rates. No pixel-to-pose
assignment and no independent 1D plants implement the 3D motion. See the
[coupled dynamics specification](../dynamics/THREE_AXIS.md). The old DYN1 remains
an independently tested one-axis reduction.

`ThreeAxisTrackingScenario` owns integration scheduling, scene input and the
demonstration controller. It reuses the plant; it does not modify firmware, S1
headers or the future native C ABI. The replaceable `DemoController` carries the
PD gains/limits. Body error is the shortest quaternion rotation in body axes.
Static reaction-torque allocation does not include gyro feed-forward. Each motor
request is clipped independently. The ideal motor has instantaneous torque
response; no identified motor dynamics, friction, bias or sensor estimator exists.

A point supplies **two angular DOF**, not roll. `Rz(yaw) Ry(pitch) Rx(0)` defines
the desired body +X pointing direction with **world-up zero Euler roll**. Roll is
controlled using the ideal physical state, not inferred from the point. At a
vertical target the heading convention is underdetermined; the deterministic
world-axis choice and quaternion reference limiter avoid a direct pose jump but
do not establish robust pole-crossing control performance.

On lost/ambiguous/stale frames, keep the last world direction, with visible
degraded state, indefinitely; no invented zero error or search maneuver. In the
virtual route an out-of-view target holds the last visually reconstructed world
direction. Reacquisition passes through the same quaternion slew limiter. If a
plant/control calculation becomes invalid, the process stops rather than emit
non-finite values; this is not an embedded safety transition implementation.

## Camera geometry and the two routes

Quaternion is Hamilton **wxyz**, body to world. Body axes are +X forward,
+Y left, +Z up. Captured images are **unmirrored**; mirroring is presentation only.
The default image-right mapping is negative body-Y direction, image-down is
negative body-Z. The horizontal sign can be changed explicitly. Camera aspect
ratio is preserved during acquisition/downsampling.

Assumed horizontal FOV is 60 degrees, optical center is `(width-1)/2,
(height-1)/2`, and square pixels give `f = width/(2*tan(HFOV/2))`. An image point
maps to the normalized body ray `(1, -(u-cx)/f, -(v-cy)/f)`. Horizontal FOV,
horizontal optical-center fraction and horizontal sign are user settings;
the local API also supports vertical center/sign. These are **assumptions**, not
measured calibration. Session start anchors the ray to the current full physical
orientation: `direction_world = R(anchor_q) * ray`. The external webcam remains
an independent scenario camera, not a camera attached to the virtual cube.

- **Angular reference + ideal state:** world direction directly selects the
  pointing reference. This demonstrates a control/plant loop, not the onboard
  visual processing chain.
- **Synthetic virtual camera + ideal state:** render a simple black point from
  `R(current_q)^T * direction_world`, project both image axes into a 160x120 image
  with assumed 100-degree horizontal FOV, run the separate grayscale component
  detector, and reconstruct the world direction using the **ideal quaternion at
  capture time**. The controller compares the resulting reference with current
  ideal state. This explicitly responds to physical pitch/yaw/roll. It tests
  projection/detection/capture-pose bookkeeping; no real IMU/camera calibration,
  image latency estimator, S1 delivery or C++/ESP32 SIL parity is claimed.

The preview shows the generated synthetic point plus the detected location. A
point held after external input loss belongs to the held virtual scene; it does
not mean the external webcam has reacquired a real target.

## Time, concurrency and bounded input

The single simulator scheduler owns model/control state. Physics integrates all
elapsed intervals with a maximum 1 ms segment (RK4 plant substeps may be smaller),
control runs on 10 ms boundaries and virtual capture on 50 ms boundaries. Per
scheduler pass the existing 50 ms work cap retains backlog; no dynamics interval
is dropped. UI reads never step the plant. Reference limiting is per control
interval, not per browser refresh.

Browser `capture_ms` is a `performance.now()` decoded-frame acquisition callback
timestamp, **not a hardware exposure timestamp**. `requestVideoFrameCallback` is
used where available; RAF is a fallback. `age_ms` measures acquisition-to-send
work in that browser clock. Capture/sequence must strictly increase per session;
age outside [0,250] ms and non-finite/future-negative ages are rejected. The
browser and Python monotonic clocks are not subtracted. The local ingress records
its own `monotonic_ns` receipt and estimates capture as receipt minus declared
age. Loopback transport delay is unmeasured, so this is an ingress freshness
model, not proof of exact exposure age or clock synchronization.

Receipt is mapped explicitly relative to the server start/reset association,
rounded up to the next simulation millisecond, and applied only at an
unintegrated boundary. A backlog does not apply new input retroactively. Tracking
becomes stale after 250 ms in that mapped capture clock. Last browser time,
host receipt, mapped simulation time and dropped queue count are diagnostic
fields, never added to TMTC. Reset clears tracking/session association: restart
input after reset. Process uptime and wire sequence remain separate.

Only the `webcam`/`webcam3d` profiles enable these **local scenario** JSON POSTs:
`/api/scenario/session`, `/api/scenario/frame`, `/api/scenario/stop`. They are not
GS commands. HTTP remains loopback-only. Exact Origin/Host, JSON Content-Type,
4096-byte request limit, finite/range/shape checks, session/sequence association,
and bounded queues protect the ingress. The HTTP worker only enqueues detached
events; the scheduler consumes them. HTTP queue-full returns 429. The pending
simulation event queue also has 64 entries; overflow discards new events with an
explicit diagnostic counter. Runtime session IDs start from a random process-local seed, so stale pages do not reuse a valid ID after a restart (tests inject a deterministic seed). A new session supersedes previous sessions; use
one input page. Existing GET assets/state stay read-only; POST state/reset and
PUT/DELETE are rejected. No files or image channels are exposed.

## Parameter provenance and limits

Every value below is a **hypothetical software fixture**, not an operating limit
for the professor's hardware:

| Quantity | Initial value |
|---|---|
| Locked body inertia | diagonal (0.021, 0.026, 0.031) kg m² |
| Axial wheel inertias | (0.001, 0.001, 0.001) kg m² |
| Wheel axes W1/W2/W3 | body +X/+Y/+Z, full-rank orthogonal assumption |
| PD proportional / derivative gains | 0.08 N m/rad / 0.06 N m s/rad |
| Applied torque per motor | at most 0.01 N m in magnitude |
| Quaternion reference angular slew | at most 30 deg/s |
| Relative wheel speed guard | 40 rad/s |

CLI `--tracking-kp`, `--tracking-kd`, `--tracking-max-torque-nm`,
`--tracking-reference-rate-deg-s`, `--tracking-wheel-limit-rad-s` configure demo
values; all must be finite and positive. `--roll-deg`, `--pitch-deg`, `--yaw-deg`
configure the initial 3D attitude. The old scalar inertia flags are for Yaw;
3D parameters are the explicit `Parameters3D` fixture/API. Do not silently use
arbitrary numbers on hardware.

The 3D wheel guard suppresses a motor torque that would further accelerate an
already fast wheel in its spin direction. Coupled body dynamics can still change
relative speed: this is **not a guaranteed hard speed bound**. The dashboard
reports above-guard state and applied/requested torque. No state clipping,
momentum unloading, identified rate/current limits or actuator safety proof is
implemented. The Yaw regression uses its own scalar interval prediction.

## Diagnostics, telemetry and verification

The renderer consumes the full physical quaternion, independently of the legacy
Yaw projection. Diagnostics expose Euler display, body XYZ rates, wheel-relative
and absolute rates, locked inertia/mounting, world angular momentum and requested/
applied torques. Roll/Pitch/Yaw charts show derived Euler display. Three-axis Rate/Torque charts show vector norms; Target shows
world yaw and Error shows the angular pointing separation. Euler display has
its usual singularity; no Euler angles are integrated as independent states.

[ICD 0.3](../TMTC_ICD_v0.3.md) adds `ATTITUDE_3D_DATA` for this selected endpoint
profile. Legacy `ATTITUDE_DATA` retains scalar Yaw projection. Consumers must
adopt the additive message or select a legacy profile. Firmware shared data is
only a [prospective versioned specification](../firmware/SHARED_CONTRACT_v0.2.md).

```powershell
$env:ADCS_NETWORK_TESTS = '1'
python -B -m unittest discover -s Tests -p 'test_*.py' -v
node Tests/test_point_detector.js
node Tests/test_webcam_lifecycle.js
```

Tests include the independent physical 3D suite, horizontal/vertical/diagonal
tracking, world-up roll, momentum balance, quaternion wrap/limiting, loss/stale/
recovery, virtual-camera pose response, additive wire payloads/singularity,
sequence exhaustion, HTTP boundaries and all legacy regressions. Synthetic
images/replay and mocked camera lifecycle are distinct from real webcam use.
Local logs/screenshots and the Portuguese delivery report live under ignored
`chat_outputs/simulador_webcam/`. Host evidence does not establish hardware,
calibration, native bridge, firmware build, S1 or SIL/PIL/HIL completion.

## Scene control (simulator only)

The dark point and the plant reset are edited from the page's SCENE block (place point by azimuth/elevation, clear point,
reset simulation) or at start with `--scene-point AZ,EL`. They use local JSON POSTs `/api/scene/point`, `/api/scene/clear`,
`/api/scene/reset` (same-origin and body rules as `/api/scenario/*`, `webcam3d` only). They are not TMTC commands: the
Ground Station cannot place points or reset the simulation, it only commands the cube ([ICD 0.5](../../Shared/protocol/TMTC_ICD.md)).
