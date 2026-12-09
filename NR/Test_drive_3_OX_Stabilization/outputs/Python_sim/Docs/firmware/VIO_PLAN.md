# Visual–Inertial Odometry plan for the Cube ADCS

**Status:** plan only; no VIO implementation is included here.

**Inspiration:** the local copy [`1708.03852v1.pdf`](../1708.03852v1.pdf),
VINS-Mono by Qin, Li and Shen. The proposed system tightly fuses
pre-integrated IMU measurements with tracked image features in a bounded sliding
window, estimates IMU bias and camera–IMU alignment, initializes from visual
structure plus inertial excitation, and uses loop detection/relocalization and
pose-graph optimization to limit long-term drift.

## 1. Objective and scope

Use camera motion observations to reduce attitude and pose drift from gyro/IMU
integration. The first deliverable should improve **attitude for the virtual
cube and telemetry**. Metric position and loop closure are later steps. VIO
output must remain an estimate with uncertainty and quality flags; it must not
become a motor-control input until it passes independent validation.

Keep the meanings of these existing subsystems separate:

- **S3** estimates attitude from calibrated IMU/magnetometer measurements.
- **S7** detects a visual target and maps its pixels to a bearing.
- **S8** keeps a target direction coherent across delayed camera frames by
  propagating gyro attitude. It does **not** currently feed camera feature
  residuals back into the IMU state estimator and is not full VIO.
- **VIO** will track many stationary scene features and jointly estimate body
  pose, velocity and IMU biases from image motion and IMU measurements.

The existing black-dot detector is useful for camera pointing, but a single
dot provides only a bearing and cannot replace a feature map for general 6-DoF
odometry.

## 2. Current starting point and constraints

- The portable S6 contract defines capture timestamps, image ownership,
  intrinsics, distortion and camera-to-body rotation. S7 provides a dot
  observation. S8 provides attitude history, delayed-observation compensation,
  tracking/holding/lost states and optional S3 direction aiding.
- The repository's USB sensing-recorder candidate is designed to emit
  IMU/magnetometer samples and 160×120 JPEG frames about every 500 ms (about
  2 frames/s). The Cube's currently installed application is unverified, so do
  not assume this recorder is running. That candidate camera rate is below the
  repository's existing S6/S8 target of 15 frames/s and is not enough for robust
  feature-based VIO.
- The user measured an approximate 61.9° horizontal FOV at the current camera
  setup. This is a starting estimate, not a full lens calibration. Existing
  three-face calibration aligns IMU axes to the cube; it does not identify
  camera intrinsics, camera-to-IMU rotation, time offset or rolling-shutter
  timing.
- The current image stream is JPEG over USB. Before selecting an onboard
  algorithm, measure sustainable image rate, transfer latency, dropped frames,
  processor load, memory and temperature. Start estimator experiments on the
  Ground Station using recorded data; only move computation onboard if the
  measured resource budget supports it.

## 3. Proposed architecture

### First camera-aided attitude increment (before full VIO)

Use this as a separately testable bridge between the existing S3 attitude
estimate and the full sliding-window estimator. Track multiple static scene
features between camera frames, compute a robust relative camera rotation,
and compare it with gyro-propagated relative rotation over the same capture
timestamps. Apply only a bounded orientation correction when feature geometry,
inlier count, reprojection residual, blur and timing quality pass explicit
gates. Retain the S3 estimate as the baseline and publish the camera correction,
innovation and rejection reason separately.

This step can test whether camera observations reduce short-term rotational
drift; it does not estimate metric translation, replace the gyro, or make the
black-dot target detector into VIO. Use synchronized recorded traces and an
independent pose reference for acceptance. The current hardware attitude path
has not yet been independently validated, so describe it as the existing
baseline estimator rather than a proven fallback. Keep all camera corrections
out of the stabilization loop until the estimator and its failure transitions
pass their own hardware acceptance.

### Short-window stationary gyro characterization

Before choosing a Ground Station gyro low-pass or deadband, record at least
10 seconds of timestamped, stationary raw gyro, accelerometer and magnetometer
data. Report the mean and robust spread for each gyro axis, sample interval,
autocorrelation and integrated residual angle. Use a stationary block to
estimate gyro bias; distinguish this slowly varying bias from zero-mean sample
noise. Preserve the unfiltered raw telemetry for diagnostics. A threshold based
only on the displayed graph range can erase real slow rotation and is not an
acceptable calibration method.

VINS-Mono models additive IMU measurement noise and models accelerometer and
gyroscope biases as random walks; its initialization estimates gyro bias from
visual-relative rotation and IMU preintegration. These are estimator noise
and bias models, not a fixed raw-rate deadband. For this Cube's immediate
attitude viewer, first characterize stationary white-noise and bias behavior,
then tune a modest low-pass or stationarity-aware bias update against known
slow rotations. Full visual-inertial bias estimation requires tracked scene
features, timing, and sufficiently varied motion; the Cube's current single
black-point target and low frame rate are not equivalent.

### State and measurements

Estimate a local navigation state containing position, velocity, orientation,
gyroscope bias and accelerometer bias. Keep gravity and camera-to-IMU
extrinsics explicit. Each image contributes observations of identified scene
features; each interval between image timestamps contributes an IMU
pre-integration factor with propagated covariance. A fixed-size keyframe window
keeps compute and memory bounded. Use robust loss/outlier rejection so moving
objects, bad matches and blurred frames do not pull the state estimate.

Start with measured, fixed camera–IMU extrinsics and fixed time offset. Add
online extrinsic refinement only after the offline result is stable and the
cube executes enough varied motion to make those parameters observable.

### Initialization and recovery

Do not initialize monocular metric scale from a stationary cube. First gather
tracked visual motion and sufficiently varied translational/rotational
excitation, align visual structure-from-motion with IMU pre-integration, and
check that scale, gravity direction, velocity and gyro bias are observable and
consistent. If initialization is weak, publish `Unavailable` rather than a
plausible-looking but drifting pose. Reuse the initialization procedure for
recovery after long visual loss or a tracking reset.

### Drift correction

The local window reduces short-term drift by jointly fitting image feature
motion and inertial motion, and by correcting IMU biases. For longer sessions,
add appearance-based loop candidates, geometric verification, relocalization
against the saved keyframe map, and a pose graph. For monocular VIO, expect
global translation and yaw to remain drift-prone between loop closures; gravity
constrains roll and pitch more strongly. Do not present loop closure as an
absolute position or heading reference.

### Output and failure behavior

Publish pose, velocity, bias estimates, covariance/quality, capture-time range,
feature count/inlier ratio, frame age, initialization/tracking state and reset
reason. On camera dropout, propagate the state with IMU while covariance grows;
after configured age/uncertainty limits, mark the estimate degraded/unavailable
and reinitialize/relocalize. Preserve the current S3-only estimate as a separate
baseline so the Ground Station can compare inertial-only and VIO behavior.

## 4. Implementation sequence and acceptance evidence

1. **Collect a baseline.** Record synchronized raw IMU and camera data while
   stationary, rotating around each cube axis, translating with varied
   acceleration, repeating a path, and temporarily covering the lens. Keep
   original timestamps and Cube_Firmware/configuration identity. Measure IMU noise,
   bias stability, camera rate, dropped frames, exposure/blur and end-to-end
   latency.
2. **Calibrate and synchronize sensors.** Calibrate the camera at the exact
   processing resolution (intrinsics and distortion), measure camera-to-IMU
   rotation, measure the camera timestamp reference and fixed time offset, and
   verify IMU axis/sign/scale and gyro bias. Validate each transform with
   independent poses.
3. **Raise and measure camera throughput.** Increase capture/transport rate
   toward the existing ≥15 fps target while preserving the full image. Keep the
   high-rate timestamped IMU stream; use a bounded queue and discard stale
   frames instead of building latency. Record CPU, memory, link bandwidth and
   thermal impact.
4. **Build the visual front end on the host.** Track many stable features
   across frames, estimate relative camera motion, reject outliers geometrically
   and expose feature quality. Do not feed the black-point centroid into this
   estimator as if it were a feature map.
   First evaluate the bounded visual-rotation correction above against
   gyro-propagated rotation on timestamped recordings; keep it separate from
   the full pose estimator.
5. **Implement and validate IMU pre-integration.** Use the actual irregular
   sample intervals, calibrated units and bias/noise model; propagate the
   measurement covariance. Compare pre-integrated rotations against independent
   numerical integration on recorded data.
6. **Initialize and run a tightly coupled local estimator.** Start from
   recorded, sufficiently excited sequences. Optimize a bounded keyframe window
   with visual reprojection and inertial factors; estimate and correct IMU
   biases. Compare against S3-only and visual-only baselines.
7. **Add dropout, reset and quality handling.** Test blur, texture loss,
   exposure changes, moving objects, timestamp gaps, USB backpressure and
   recovery. Ensure stale features never renew validity and uncertainty rises
   through IMU-only propagation.
8. **Add loop closure and relocalization.** First validate local VIO over
   repeated paths; then add appearance retrieval, geometric verification,
   relocalization and a bounded pose graph. Measure correction jumps and keep
   the local control/reference frame continuous.
9. **Integrate with the Ground Station.** Display VIO attitude beside the
   existing S3 estimate, and show position/velocity only when initialized and
   valid. Graph residuals, bias, covariance, frame rate and latency. Preserve
   camera viewer aspect ratio and never silently substitute stale VIO data.
10. **Gate any later control use.** Only after independent bench validation
    should a separate change allow VIO attitude into stabilization. Keep motor
    arming and stop/fault rules as independent gates.

### Suggested first acceptance measures

- Sustained ≥15 processed camera frames/s with bounded frame age and no
  unbounded queue growth.
- Correct quaternion/axis conventions through known cube rotations and all six
  face orientations.
- Quantified attitude drift reduction against S3-only over repeatable
  1-, 5- and 10-minute tests; report median, RMS and worst error rather than
  only a visual impression.
- Explicit results for stationary operation, rotational-only motion,
  translational excitation, repeated-loop closure, feature-poor scenes,
  occlusion, USB delay and estimator recovery.
- Position/scale claimed only after comparison with a measured reference path;
  yaw and global position drift reported separately from roll/pitch.

## 5. Main risks and decisions for later implementation

- **Low frame rate and USB bandwidth:** the current ~2 fps recorder must be
  improved and measured before feature VIO can be evaluated.
- **Insufficient texture:** a blank white scene with one black point is not
  enough for robust general odometry. The test area needs static visual texture
  or a calibrated fiducial layout.
- **Weak excitation:** a stationary or pure-rotation test cannot establish
  monocular metric scale. Separate attitude-only aiding from full 6-DoF claims.
- **Calibration and time offset:** small camera/IMU alignment or timing errors
  can look like gyro bias and create incorrect fusion.
- **Compute budget:** VINS-Mono's PC/ROS implementation should be an algorithmic
  reference, not assumed to fit directly on the ESP32-S3. Measure host and
  onboard options with the real image stream.
- **Actuator magnetic interference:** if motor fields corrupt the magnetometer,
  compare VIO yaw against stationary external references and characterize the
  disturbance before choosing the yaw fusion policy.

## References

- Local paper: [`1708.03852v1.pdf`](../1708.03852v1.pdf).
- Qin, Li and Shen, *VINS-Mono: A Robust and Versatile Monocular Visual-Inertial
  State Estimator*, arXiv:1708.03852v1, https://arxiv.org/abs/1708.03852v1.
- Existing project stages: [`S6_IMAGE_CONTRACT.md`](S6_IMAGE_CONTRACT.md),
  [`S7_TARGET_DETECTION.md`](S7_TARGET_DETECTION.md),
  [`S8_VISUAL_INERTIAL.md`](S8_VISUAL_INERTIAL.md), and
  [`S9_ROBUSTNESS.md`](S9_ROBUSTNESS.md).
