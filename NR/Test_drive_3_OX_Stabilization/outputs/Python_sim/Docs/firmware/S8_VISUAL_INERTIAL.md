# S8 — Visual/inertial coordination and observation validity (DRAFT for C9)

Owner: Sensing developer. Consumer: Control (C9 visual pointing, C6 modes).

Roadmap: *"S8 — Visual/inertial coordination and observation validity, Level 5.
Depends on S3/S7 and the C9 interface agreement. Evidence: image age/latency,
visible/lost transitions and coherent use by control. A particular fusion
filter is not mandated in advance."*

Handoff 3D notes:

- *"Integrate visual direction and inertial attitude coherently. A single point
  constrains two angular degrees of freedom; define roll using an inertial
  reference or damping policy."*
- *"Reconstruct world direction with the estimated full attitude at exposure
  time and propagate coherently to the control instant."*

**Status: draft interface, simulation evidence only.** Nothing here has been
agreed with Control yet (no C9 interface exists). Level 5 is a joint
Sensing/Control level that needs the real cube: it is **not** claimed.

## Files

| Path | Purpose |
|---|---|
| `adcs_core/include/adcs/attitude_history.hpp` | Ring buffer of recent attitudes. Gives the attitude at a past instant (interpolation) or slightly after the newest one (extrapolation). Refuses old instants, gaps and far extrapolation. |
| `adcs_core/include/adcs/visual_target_tracker.hpp` | `VisualTargetTracker`: target memory in a gyro-odometry frame, Tracking/Holding/Lost states, pointing output at the control instant. Also `pointing_error_rotation` and two roll-policy helpers. |
| `Tests/firmware/sensing/test_visual_inertial.cpp`, `header_*.cpp` | Exact unit tests and closed-chain simulation scenarios. |
| `Tests/firmware/sensing/support/visual_scenario.hpp` | Host-only closed-chain harness (also used by the S9 robustness sweeps). |

## The strategy (one coherent choice)

The camera sees the dot about 0.1 s late; the gyro sees motion at once. The
tracker does not correct the estimator with the camera. Instead:

0. **Odometry.** The tracker integrates the estimator's bias-corrected body rate
   into its own smooth attitude `q_O`. This "odometry" frame follows the body
   motion only. The estimator's corrections (accelerometer/magnetometer updates,
   heading drift) are kept apart in `q_WO = q_WB · q_O⁻¹`.
1. **At each accepted frame**, it takes the dot ray `ray_B`, measured at the
   capture instant `t_c` by S7. It looks up `q_O(t_c)` in the history and
   stores the target direction `d_O = q_O(t_c) · ray_B`.
2. **At each control instant `t`**, it propagates `q_O` to `t` and reports
   `target_B(t) = q_O(t)⁻¹ · d_O`.

The world-frame outputs (`target_world`, `body_to_world`) apply the newest
correction `q_WO`.

Why this works:

- **No camera latency.** The pointing information is available at the estimator
  rate, and a nudge shows up through the gyro at once.
- **Estimator corrections never enter the pointing.** Only the gyro-measured
  body motion between `t_c` and `t` (≈0.1–0.15 s, or up to the hold time) does.
  Heading drift, a magnetometer disturbance or an accelerometer correction can
  move the estimate, but not the target direction in body axes.
- **Short occlusions are covered.** The memory is kept and the gyro keeps the
  pointing current.
- **No second feedback path.** The source plan says *"Optional visual correction
  of the estimator is deliberately not added as a mandatory second feedback
  path."* `AttitudeEstimator::update_direction` (S3) stays available for a later
  aiding mode, if agreed.
- **Restarts are handled.** If the estimates stop for longer than 20 ms, the
  odometry restarts on the next estimate. The memory is carried over through the
  estimator's world frame.

**Why the odometry frame.** A first version of this draft anchored the memory
directly in the estimator's world frame. The S9 robustness sweeps showed what
that costs. With a 2 µT magnetometer disturbance switched on during a 2 s
occlusion, the estimate's heading moved and the pointing error reached 2.4°. At
5 µT, a correction jump after re-acquisition gave a 0.9° transient. With the
odometry frame, both effects are removed (see S9).

A single dot fixes two angular degrees of freedom. `error_rotation_body` is the
minimal rotation that brings the reference ray onto the target ray. By
construction it has no component about the line of sight. Roll is a C9 decision,
and two helpers are provided:

- `pointing_attitude_minimal(q, error_rotation)`: roll left as it is (for
  example, damped by Control).
- `pointing_attitude_level(target_world, reference_body, up_world, up_body, q)`:
  the attitude that puts the reference on the target and keeps body +Z as high
  as possible (an inertial roll reference, as in the simulator demonstration).
  It refuses when the target is nearly straight up or down.

The reference ray is the camera boresight to centre the dot (firmware phase 6),
or `reference_from_pixel` for a Ground Station pixel set-point (phase 7).

## Interface (proposal)

```cpp
static adcs::VisualTargetTracker<> tracker(config);    // ~5.5 kB: static, not on a task stack

tracker.on_attitude(estimator.estimate());             // every estimate (e.g. 200 Hz)
tracker.on_observation(observation, now_us);           // every processed frame (S7 output)
adcs::VisualPointing p = tracker.output(now_us, reference_body);  // each control step
if (p.meta.validity == adcs::SampleValidity::Valid) {
    // p.error_rotation_body, p.azimuth_error_rad, p.elevation_error_rad,
    // p.target_body, p.target_world, p.state (Tracking / Holding), p.target_age_us
}
```

### `VisualPointing`

- `meta` is timestamped at the control instant.
- **Valid only** in `Tracking` and `Holding`.
- Otherwise `status` gives the reason: `AttitudeUnavailable`, `NoTarget`,
  `TargetLost` or `InvalidInput`.
- A missing target is never a zero error.
- Angle signs are the S7 ones:
  - a positive azimuth error is removed by a positive rotation about +Z;
  - a positive elevation error is removed by a negative rotation about +Y.

### States

The timeouts count from the **arrival** (processing instant) of the last
accepted frame, so they do not depend on the camera latency. The reported
`target_age_us` counts from its capture instant.

| State | Meaning | Output |
|---|---|---|
| NoTarget | Nothing confirmed, or the attitude reference was reset. | Unavailable |
| Acquiring | A candidate was seen; waiting for `acquire_confirmations` (2) consistent frames. | Unavailable |
| Tracking | Confirmed, with a frame accepted within `visible_timeout_us` (0.3 s ≈ 5 missed frames at 20 fps). | **Valid** |
| Holding | No frame accepted for 0.3–3 s (`hold_timeout_us`, longer than the 2 s occlusion test). Memory + gyro. | **Valid** |
| Lost | No frame accepted for more than 3 s. Needs a new acquisition. | Unavailable |

### Association rules

- A frame within `association_gate_rad` (5°) of the memory updates it.
- A frame further away is a **candidate**. It replaces the memory only after
  `jump_confirmations` (3) consistent frames, so a single false detection is
  ignored but a moved poster is followed. Candidates whose captures are more
  than the visible timeout apart start counting again.
- A nudge of the cube does not move the world direction, so it is never taken
  for a jump.

### Validity and time

- Inputs must carry the configured clock domain and epoch.
- Observations are refused in these cases:
  - wrong domain or epoch;
  - capture after "now";
  - older than `max_observation_age_us` (0.5 s);
  - not after the previous frame;
  - a different data source from the attitude stream;
  - no attitude at the capture instant (outside the history, or from before an
    odometry restart).
- **Attitude Unavailable** means the estimator is not running. When it
  restarts, its world frame may be redefined (initial heading), so the history
  and the target memory are dropped: a "reference reset".
- **Attitude Invalid** (running but uncertain) makes the output unavailable
  until the next Valid estimate.
- The latency limit is `max_observation_age_us`, not the timeouts. It must stay
  within the history span: 128 estimates = 0.64 s at 200 Hz.
- The pointing is propagated from the newest estimate to "now" for at most
  20 ms. Older than that, the output is `AttitudeUnavailable`.

**Diagnostics** count every outcome. They also record the latency of accepted
frames (capture → processing: last, max, sum/count) for the "image age/latency"
evidence the roadmap asks for.

All numbers above are **proposed defaults** with their reasons, to be agreed
with Control and checked on the cube.

## Evidence (executed, simulation only)

`sensing.visual_inertial`:

- **Attitude history.** Interpolation is exact for a constant body rate
  (< 1e-12 rad with true slerp; < 1e-9 rad with dense entries). Also checked:
  extrapolation, ring overwrite, every refusal (empty, too old, too new, gap,
  duplicate, out of order, invalid), and the 20 ms boundary.
- **Geometry.**
  - Error-rotation signs and magnitude, and no line-of-sight component.
  - The minimal and level attitudes put the reference exactly on the target.
  - The level attitude has the highest body-up of all rolls.
  - Degenerate cases are refused.
- **State machine with exact observations.**
  - Acquisition needs two consistent frames.
  - Tracking output equals the true ray, also after 12 ms of extrapolation.
  - Holding after 0.3 s, Lost after 3 s, re-acquisition.
  - A 5° estimator correction jump leaves the pointing unchanged (1e-9) and
    shows in the world-frame outputs.
  - An odometry restart after an estimate gap keeps the memory.
  - Acquisition and tracking work with 400 ms latency.
  - A single outlier is ignored; a real jump is followed after three frames;
    interrupted or expired candidates do not accumulate.
  - Every refusal is checked, plus reference reset, invalid attitude, reset(),
    smoothing, and an arbitrary reference ray.
- **Closed chain.** The chain is:
  1. Simulated MPU-6050/LIS3MDL readings → S2 acquisition → S3 calibration and
     estimator.
  2. 160×120 frames rendered from truth at the capture instant (dot 3°,
     noise 3 grey levels) → S7 detector → delivered 100 ms later at 20 fps.
  3. The tracker output at every estimate is compared with the true target ray
     at that instant.

  Scenario results (seed 21):

| Scenario | Result |
|---|---|
| A: 30° yaw offset slewed to the centre, 20° yaw nudge at 100°/s and back, 15° pitch nudge, 30° roll about the line of sight | 100 % valid; max error **0.24°** (rms 0.06°). The raw camera ray would be up to **12.6°** wrong. |
| B: camera covered 2 s while the cube turns 10° | Held (Holding), never lost; max error **0.20°**. |
| C: camera covered 4 s | Lost 3 s after the last accepted frame arrived (output unavailable, never a zero error); re-acquired 0.155 s after the first uncovered capture; max error 0.06°. |
| D: target moving 3°/s, cube still | Followed without retargeting; max error **0.59°**. This lag is the target motion during the latency; there is no target-rate prediction in this draft. |

Over 12 seeds (every check passed), the max error was:

| Scenario | Max error |
|---|---|
| A | 0.16–0.27° |
| B | 0.06–0.23° |
| C | 0.06–0.07° |
| D | 0.56–0.60° |

With the simulated gyro scale/misalignment errors removed, A falls to
0.16–0.19° and B to 0.06–0.08°. The gyro scale/misalignment over the motion is
therefore the main inertial contributor. A gyro scale check on the cube (one
measured full turn) is worth doing (S4/S9).

**Mutation check:** 44 deliberate faults were inserted in the two
headers, and all were caught by the tests.

**Cross-compiled** for the ESP32-S3 (ESP-IDF 6.1, GCC 15.2,
`-Wall -Wextra -Werror -Wconversion -Wdouble-promotion`).

**Not executed:**

- a real camera, real latency, motion blur or rolling shutter;
- execution on the ESP32-S3;
- any controller (all motions in the scenarios are scripted kinematics, so they
  check the pointing information, not pointing control);
- Level 5 or the five live tests.

## Decisions for Control (C9) and the team

1. **Strategy:** target memory in a gyro-odometry frame, without camera
   correction of the estimator. Alternative: aiding the estimator with
   `update_direction`.
2. **Roll policy:** minimal (roll damped) or level (body +Z up).
3. **Defaults:** visible 0.3 s, hold 3 s, gate 5°, confirmations 2/3, maximum
   frame age 0.5 s, maximum attitude extrapolation 20 ms.
4. **What C9 does when the output is unavailable** (NoTarget, Lost, attitude
   unavailable): for example, hold the current attitude, or damp the rates.
   This is a mode decision (C6).
5. **Telemetry of `VisualPointing` / diagnostics:** the mapping has to be
   agreed with the Ground Station and Simulator owners. No message ID or
   payload field is proposed here.
6. **Moving target:** if test 4 needs less lag, a target-rate estimate (from
   successive world directions) could predict across the latency. This is not
   in this draft.
