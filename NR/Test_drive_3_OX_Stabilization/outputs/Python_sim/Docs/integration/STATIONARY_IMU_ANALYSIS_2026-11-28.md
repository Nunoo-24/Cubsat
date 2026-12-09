# Stationary IMU trace analysis — 2026-11-28

This analysis summarizes a private stationary sensor capture. The raw CSV is
excluded from this public snapshot; numbers below are historic, cannot be
recomputed from this checkout alone, and are not current Cube readings. The
current project status and telemetry plan are in
[`../../HANDOFF.md`](../../HANDOFF.md) and
[`TELEMETRY_LATENCY_AND_BANDWIDTH.md`](TELEMETRY_LATENCY_AND_BANDWIDTH.md).

## Evidence

Analyzed `/tmp/cube_stationary_60s.csv`, exported from the Ground Station. It
contains 578 IMU samples and 577 magnetometer samples over 58.055 s at a median
100 ms IMU interval (10 Hz). The file contains raw, unfiltered SI telemetry.
This is a stationary bench trace, not a motion-dynamics or filter-acceptance
dataset.

## Measured results

- Per-axis gyro median (candidate stationary bias): X `+0.0165207`, Y
  `+0.0163874`, Z `-0.0201179 rad/s`; vector magnitude `0.0307606 rad/s`
  (`1.763 deg/s`).
- Raw gyro standard deviation: X `0.0008392`, Y `0.0008919`, Z
  `0.0009229 rad/s`. The 95th percentile absolute residual after subtracting
  each median is `0.001732`, `0.001732`, and `0.001865 rad/s` respectively.
- Integrating raw mean gyro as a constant rate would imply about `54.8 deg`,
  `54.8 deg`, and `-66.6 deg` per axis over this capture. This is a bias-drift
  projection, not observed physical rotation.
- Offline gyro integration after subtracting the full-trace per-axis median
  ends `0.417 deg` from its initial attitude, with `0.467 deg` peak deviation.
- The existing Ground Station `AttitudeTracker`, replayed offline with that
  full-trace median bias and nearest magnetometer samples, has `0.348 deg`
  median, `0.725 deg` 95th-percentile, and `0.936 deg` peak deviation. This
  replay uses an ideal bias estimated from the whole trace and is not a
  real-time acceptance result.
- Instantaneous accelerometer-plus-magnetometer TRIAD attitude has `0.456 deg`
  median, `1.246 deg` 95th-percentile, and `2.155 deg` peak relative variation.
  It indicates the noise floor of this raw 10 Hz input under this setup; it
  does not establish a motion-independent attitude accuracy.
- Acceleration norm is `9.80617 ± 0.01084 m/s²` (mean ± population standard
  deviation). Magnetometer norm is `55.0077 ± 0.3743 µT`.

## Recommended treatment

1. Treat the large gyro mean as a stationary bias candidate and subtract it
   from each gyro sample before integration. The low residual spread shows that
   a large gyro deadband is unnecessary and could hide small intentional rates.
2. Estimate bias only when a stationary gate passes: low angular-rate
   variance, acceleration magnitude close to gravity, and fresh timestamped
   samples. Freeze or slowly adapt bias while moving; do not update it during
   commanded rotation.
3. Continue using gravity and magnetometer observations to correct attitude
   drift. A low-pass filter may reduce measurement noise, but it cannot remove
   constant gyro bias and its phase delay must be measured before control use.
4. The file is a previous local trace, not a calibration record. Do not write
   its bias into the accepted three-face calibration or Cube NVS without
   confirming it is still representative after sensor temperature and startup
   conditions. A completed face calibration estimates gyro bias from its
   capture windows and the Ground Station saves that complete record locally.

## Check against the saved three-face calibration

The user confirmed that the virtual attitude calibration was saved at 14:36
UTC. Its per-face stationary gyro estimates and their average are:

| Capture | X (rad/s) | Y (rad/s) | Z (rad/s) |
|---|---:|---:|---:|
| +X | +0.014802 | +0.016281 | −0.017746 |
| +Y | +0.017233 | +0.012577 | −0.020191 |
| −Z | +0.017660 | +0.016741 | −0.018226 |
| Saved mean | +0.016565 | +0.015199 | −0.018721 |

The per-axis sample standard deviation across those three captures is
`0.001542`, `0.002283`, and `0.001295 rad/s`. Compared with the earlier
13:17 stationary trace medians (`+0.016521`, `+0.016387`, `−0.020118 rad/s`),
the saved mean differs by `+0.000044`, `−0.001188`, and `+0.001397 rad/s`.
This supports consistency of the saved bias with the earlier stationary data;
it is not a fresh post-calibration trace or a temperature-stability result.
The running USB Ground Station owns `/dev/ttyACM0`, so do not start a second
serial reader over the same device.

VINS-Mono is a useful architecture reference because it propagates IMU state
with bias-corrected preintegration and corrects that state using tracked image
features in a sliding-window estimator. It also treats camera/IMU extrinsics
and their timing relationship as calibration parameters. The measured data
here supports doing bias removal first; it does not support replacing the
requested feature-based visual estimator with a low-pass or threshold filter.
The Cube's current USB camera stream is only 160×120 JPEG at 10 Hz in this
session, so image timing, exposure/rolling-shutter behavior, and camera-to-IMU
extrinsics still need measurement before a VINS-style estimator can be
validated.

References: [VINS-Mono paper, arXiv:1708.03852](https://arxiv.org/abs/1708.03852)
and the [upstream VINS-Mono implementation](https://github.com/HKUST-Aerial-Robotics/VINS-Mono).
