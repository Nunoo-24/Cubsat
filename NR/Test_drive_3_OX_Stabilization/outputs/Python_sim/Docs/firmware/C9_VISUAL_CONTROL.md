# C9: S8 visual references feeding C6/C5

`adcs/visual_control.hpp` consumes the canonical S1 estimate and S7 observation.
It reuses S8's capture-time history/gyro compensation and association rather than
feeding plant attitude or camera detections into the estimator a second time.
The source, domain, epoch, boresight, body/world up axes and reference angular-speed
bound are explicit configuration. Defaults cannot produce a reference.

The adopted three-axis policy uses S8's level/TRIAD helper: the point determines
two axes and inertial world-up supplies roll. Parallel target/up geometry rejects
the reference instead of selecting arbitrary roll. Quaternion shortest-arc
interpolation bounds each reference increment by max_reference_rate_rad_s * dt.
This is an angular-speed bound, not a claim of bounded reference acceleration.
C5 retains body-rate/torque limits. Physical acceleration limits still need the
accepted motor/mechanical configuration.

Tracking and Holding use the compensated S8 target. After S8 Lost, C9 retains its
last inertial goal as DegradedHold while inertial data remain usable: no invented
zero error, search or autonomous restart. This covers a two-second occlusion and
longer explicitly degraded hold. Reacquisition passes through the same reference
limiter. Bad/stale/mismatched attitude drops memory; a target must be confirmed
again. Rejected camera frames do not renew S8's accepted-arrival timer.

`VisualApplication` serializes this generator with the actual C6 application.
Available goals select/renew Attitude references; Arm remains an explicit typed
operator action. Missing required visual/inertial state requests disarm. C6 still
owns data/device/lease/timing latches and refuses Hardware arming. No new wire
mode, command or telemetry field is introduced. Standby observational C8 startup
is unchanged; physical camera capture and active board operation are not claimed.

Use BUILDING.md's host recipe: 69 CTest entries with Python. The C9 test checks
world-up geometry, reference increments, extended occlusion/degraded hold,
loss/reconfirmation, increasing reference sequences, provenance rejection and
the actual C6/C5 torque sign. Existing S8 tests cover delayed S7 synthetic images
and tracker/history boundaries. Cross-compilation checks the new header through
the target compilation-coverage translation unit. This is software evidence,
not measured camera calibration, pointing performance or PIL/HIL.
