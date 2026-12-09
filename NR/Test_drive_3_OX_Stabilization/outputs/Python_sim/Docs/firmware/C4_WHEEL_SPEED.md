# C4: wheel-relative speed control

`adcs/wheel_speed_control.hpp` and its registered `.cpp` implement three PI
channels using **relative** wheel speed in rad/s. The same source is built for
native tests and ESP32-S3. Positive speed error requests positive torque on that
wheel, preserving the C3 convention. Body attitude is not held in this mode.

Gains, integral torque limits, maximum update interval and the C3 actuator policy
are explicit configuration; their zero defaults cannot enable control. References
must be usable canonical metadata from the selected context/source, finite and
inside the configured wheel-speed guard. Feedback must include usable speeds and
known fault status. The request, applied torque, errors and integral torque are
separate outputs. No torque/current or motor-calibration estimate is invented.

The integral is bounded in N m. Conditional integration prevents accumulation
toward a torque the guarded actuator cannot supply, while allowing unwinding.
Disable, fault, bad reference/feedback, invalid duration or a broken time sequence
clears integrals/history and emits no active torque. Explicit context changes
(source/domain/epoch) clear history before a new valid run. `reset()` is available
for mode/reference transitions. The caller supplies the start and length of each
interval; the next start must equal the previous start plus **previous** length.
Variable intervals are allowed within `max_dt_us`. No clock is read internally.

## Native simulation integration

The additive ABI v1 operation is in `Native_Bridge/include/adcs_wheel_bridge.h`.
`NativeWheelSpeed` in `Simulator/native_bridge.py` uses that operation and the
same checked ownership/layout/timing convention as [J1](J1_NATIVE_BRIDGE.md).
The C3 operation remains unchanged. Output uses `AdcsActuatorOutput`; wheel
reference and measured rate have their own explicitly named input fields.

Reproduce with [BUILDING](BUILDING.md) in a fresh `chat_outputs` output root.
`control.wheel_speed` checks saturation without windup, feedback/fault handling,
disable, reference limits, duplicate/variable time, direct C++/ABI parity and
integral reset. `control.wheel_speed_plant` closes the real compiled controller
around the existing coupled plant and writes `wheel_metrics.json` in its build.
The integrated GCC/Clang/Python suite has 60 CTest entries.

The recorded simulation fixture uses `Parameters3D.hypothetical_orthogonal`,
ideal explicitly identified wheel encoders, 10 ms control, 1 ms integration,
torque limits 1 N m, speed guards 400 rad/s, kp=0.025 N m/(rad/s), ki=0.25 N m/rad,
integral bounds 0.2 N m and internal viscous friction 0.0001 N m/(rad/s).
Each axis is commanded separately to 3000 rpm (=314.1593 rad/s) from rest.

| Axis | Settling into 2% and staying there, s | Peak overshoot |
|---|---:|---:|
| W1 / +X fixture | 0.310 | 1.5051% |
| W2 / +Y fixture | 0.317 | 1.4697% |
| W3 / +Z fixture | 0.318 | 1.5028% |

At 3 s, relative errors are below 1e-12 in this numerical fixture. Internal
friction acts equally/oppositely on body/wheel through the plant's net internal
torque; world momentum stays conserved. Refinement to 0.5 ms checks transient
overshoot, settling and terminal speed. Unavailable feedback immediately disables
active torque. Passive physical friction can continue after electrical disable.

This is compiled-code wheel-loop simulation (limited wheel-speed SIL with ideal
encoders), not full-firmware acceptance. The guide's 3000 rpm/<0.5 s/<2% numbers
remain **TBC for hardware**. These gains, friction, limits and inertias are
hypothetical and must not enable physical motors. No calibrated driver, real
encoder, processor timing, PIL/HIL or bench response is claimed. Attitude control
and its integration with the S3 estimate follow separately.
