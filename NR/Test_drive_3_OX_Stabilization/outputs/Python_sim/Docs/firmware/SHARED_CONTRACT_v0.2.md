# Prospective shared firmware data contract — version 0.2

23 October 2026. **Versioned specification, not an S1 implementation.** The
user-confirmed three-wheel kit supersedes the one-wheel project assumption.
[Version 0.1](SHARED_CONTRACT_v0.1.md) remains the historical scalar contract and
DYN1 compatibility case. C1 startup remains valid. This document does not create
duplicate S1 C++ headers or claim delivered estimation/drivers/native bindings.

## Required canonical successor

The Sensing owner must deliver the canonical 3D source types, manifests and tests
before Control, firmware telemetry or J1 depend on them. Names below describe
contract semantics, not a second authoritative type definition:

- Attitude: Hamilton unit quaternion wxyz rotating body vectors to world, body
  angular velocity XYZ in rad/s, metadata/capture timestamp/clock-domain/epoch,
  explicit validity and source provenance. q and -q are equivalent. Euler
  Rz(yaw) Ry(pitch) Rx(roll) is a derived display/projection only.
- Wheel feedback: three relative-to-body spin rates W1/W2/W3 in rad/s with
  validity/time metadata. Experiment configuration declares mounting unit axes
  and SI/sign scales. Absolute spin is `relative_i + axis_i dot body_rate`.
- Motor request: distinct Disabled, body-reaction-torque request and/or per-wheel
  motor-on-wheel torque modes when implemented; three finite values with explicit
  frame/order. Request differs from applied/limited torque. Zero torque is not
  Disabled. Do not silently apply the reaction sign twice.
- Snapshot: coherent full attitude, feedback, operating mode and runtime uptime;
  capture times are distinct from process uptime and sender-local monotonic time.
  No hidden global clock/device/network access belongs to snapshot creation.

Quaternion finite values, length four and norm tolerance must be checked before
use; vectors have three finite components and reject bool/NaN/infinity. Never
normalize an invalid zero quaternion into a plausible pose. Apply the v0.1
availability ordering to the complete attitude: unavailable; invalid
representation/metadata; clock/epoch mismatch; future timestamp; stale; usable.
Declare normalization tolerance/ownership so drivers, estimator and consumers do
not silently correct the same error twice. Source/epoch changes invalidate held
estimates/references according to application policy.

## Camera/control semantics

Image x right/y down must map through calibrated intrinsics and the measured
camera-to-body transform. Body +X forward/+Y left/+Z up is logical, not a bench
mounting claim. A target detection is availability plus a timestamped body ray
(two angular DOF); absent target is not a zero ray or zero error.

Reconstruct world direction with the estimated full attitude at exposure time
and propagate coherently to the control instant. A single point does not observe
rotation about its line of sight. Define inertial/world-up roll reference and
damping separately, with validity and singularity behavior. On image loss retain
the last direction and mark degraded hold; on inertial invalidity remove
permission for active hardware control and execute the accepted disabled/fault
procedure. That hardware procedure still requires acceptance tests.

The host webcam feature intentionally uses **ideal physical state** instead of
an estimator. Its Python PD, mapping and synthetic frames are not canonical S1,
onboard algorithms or SIL parity evidence.

## Mapping and migration

[ICD 0.3](../TMTC_ICD_v0.3.md) maps the canonical successor to the additive
`ATTITUDE_3D_DATA` payload. Legacy attitude is a separately checked Yaw projection
and may be unusable while the full quaternion is usable. Valid full pose must not
be discarded solely because Euler projection is singular. Changes to canonical
layouts, clock convention, wheel order or native ABI require versioned consumer
review and fixture/parity evidence before use.

The native C++17/versioned C ABI/ctypes choice remains in force. The ABI must
declare vector/quaternion layout, ownership, errors, explicit time/reset and
isolation; host and ESP32 compile the same algorithm sources into different
binaries. No ABI implementation or 3D embedded build is supplied by this document.
