# C5: full-attitude and body-rate control using S3

Control-owned `adcs/body_control.hpp` and its registered `.cpp` implement
quaternion attitude error -> bounded body-rate reference -> proportional rate
feedback -> C3 allocation/guards. All quantities use canonical S1 frames and SI
units: q_WB is Hamilton body-to-world, measured angular velocity is body XYZ,
and the final motor torque is on each wheel. No Euler differentiation or
relabelled wheel speed is used for damping.

The attitude error is the shortest rotation `conj(q_estimate)*q_reference`,
expressed in current body axes. An explicit sign tie-break at 180 degrees makes
q and -q equivalent there too. Angle gain (s^-1) generates a component-bounded
body-rate demand; rate gain (N m s) multiplies rate error to give desired body
reaction torque. C3 maps that demand with `A*u=-tau_body` and enforces actuator
limits. The separate body-rate operation accepts an explicit rate reference.

Gains, rate bounds, mounting and actuator/data-age limits are caller supplied;
their defaults cannot enable control. Disabled references produce no active
request. Invalid references, unavailable/stale/mismatched S1 estimates, unusable
wheel feedback and known device faults disable output. Failure leaves the motor
request disabled with zero torque storage. A valid enabled zero command remains
a distinct state. No device, network operation, hidden clock or plant truth is
read in the controller.

This is a proportional rate law, with no integral trim or gyro feedforward.
Constant disturbances can therefore leave a steady error; these gains and the
recorded cases do not prove global nonlinear stability or calibrated performance.
The caller still owns mode changes, arming, scheduling and reference freshness.

## Shared Sensing path

`adcs/estimation_pipeline.hpp/.cpp` composes the actual delivered Sensing stages:

```text
raw sensor SI readings -> S2 acquisition/mounting -> S3 static calibration
                      -> S3 estimator -> canonical S1 Attitude3DEstimate -> C5
```

The configuration checks acquisition/estimator domain and epoch, common source,
and explicitly usable calibration. Acquisition applies mounting once; the
composition applies static calibration once. Defaults stay unconfigured. Future
raw timestamps cannot advance estimation. Rejected/missing readings do not stamp
an old estimate with a fresh time; consumers enforce its age. Reset clears S2/S3
history in the supplied new epoch. This glue is compiled for host **and ESP32**.
It does not change the Sensing algorithms or import plant attitude into S3.

The additive ABI v1 operation is in `Native_Bridge/include/adcs_attitude_bridge.h`;
`NativeAttitude` supplies Python bindings with checked layouts and signatures.
Its local `operation` selector is **not** a new shared operating mode or wire
command. It accepts raw sensor readings and wheel feedback, with no input field
for true body attitude. The ABI profile is simulation-only: identity mounting,
explicit identity static calibration, supplied fixed magnetic reference and S3's
documented starting configuration. Actual sensor mounting, calibration and
estimator tuning must be provided through the general C++ pipeline for hardware.

## Reproduction and results

Use [BUILDING](BUILDING.md) with a new output root under `chat_outputs`. The root
build registers 63 CTest checks with GCC/Clang/Python, adding:

- `control.body_control`: reaction sign, damping, bounded rate, q/-q and the
  180-degree tie, ±pi crossing, unavailable/stale data and disabled fault output.
- `control.estimation_pipeline`: actual S2/S3 initialization, static bias removed
  once, matching configuration, future data and reset/epoch behavior.
- `control.attitude_plant`: compiled S2 acquisition/S3/C5 loop around the existing
  coupled Python plant, with independent noisy sensor readings. Results go to
  `attitude_metrics.json` inside the host build. Public ABI headers also compile
  as C17; earlier C2/C3/C4/J1 and Sensing checks remain enabled.

Recorded fixture: hypothetical orthogonal inertia/mounting, 10 ms control and
1 ms plant substeps, max motor torque 0.05 N m, wheel guards 400 rad/s, angle gain
1.5 s^-1, rate gains (0.12,0.15,0.18) N m s, rate bounds 0.8 rad/s/component,
20 ms sample-age budgets and internal wheel viscosity 1e-5 N m/(rad/s).
The sensor model has constant gyro bias (0.001,-0.0015,0.0005) rad/s, gyro white
noise sigma 0.0003 rad/s, accelerometer sigma 0.01 m/s², magnetic sigma 0.1 uT,
world magnetic field (25,0,-40) uT and identity static scale/bias correction.
S3 learns residual gyro bias during stationary initialization; no truth replaces
the estimate. The encoder is an explicitly ideal simulation measurement.

After 3 s of initialization, each attitude command is applied for 6 s:

| Command / seed | Settling into 1 degree and staying there | Maximum error in final 2 s |
|---|---:|---:|
| 45 degrees about X / 100 | 2.08 s | 0.0122 degrees |
| 45 degrees about Y / 101 | 2.11 s | 0.0191 degrees |
| 45 degrees about Z / 102 | 2.15 s | 0.0260 degrees |
| Euler reference (0.3,-0.25,0.5) rad / 104 | 1.92 s | 0.0575 degrees |

The separate +0.2 rad/s body-Z case (seed 105) ends with rate error
0.000348 rad/s. Maximum S3 attitude error across the five cases is below
0.078 degrees. Settling is the first sampled instant after the last sample
outside the 1-degree band, at the declared 10 ms observation grid. Sustained IMU
loss ages the estimate and disables control at the first control opportunity
where age exceeds 20 ms; age exactly 20 ms remains usable under S1. The previous
command is held between opportunities, so this is not a continuous deadline
guarantee. Reset returns to unavailable initialization.
These rounded figures describe these specific fixtures; raw results retain
more precision. The 4 s settling assertion is an internal regression margin,
not a new physical acceptance criterion.

Native execution and ESP32-S3 cross-compilation are separate evidence. This
closes simulated S3 -> C5 integration, with actual compiled firmware sources,
and does not claim complete firmware, target execution, PIL/HIL, physical control,
autonomous vision, final demonstrations or verified kit parameters. The default
ESP-IDF application still starts in Standby and initializes no application device.
Next: C6 modes/reference/arming policy, then C9 visual integration and the physical
adapter/transport/final evidence track.
