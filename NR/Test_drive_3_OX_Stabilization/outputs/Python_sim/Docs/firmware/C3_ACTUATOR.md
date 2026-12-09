# C3: motor command, feedback and simulated adapter

`adcs/actuator.hpp` defines the Control-owned request/status boundary on the
canonical S1 metadata and wheel-speed sample. There are three W1/W2/W3 channels,
SI units throughout. It does not change Sensing types or introduce wire commands.

`allocate_body_reaction` solves **A u = -tau_body** for declared unit mounting
axes (columns of A). It rejects non-finite, non-unit, singular/near-singular
mounting atomically; output remains unchanged. Nonorthogonal full-rank mounting
is supported. Gyro compensation belongs to the controller, not this sign mapping.

`WheelTorqueRequest.motor_torque_nm` means electromagnetic motor torque **on each
wheel**, not desired body torque, acceleration, current or speed. `enabled=false`
is an explicit immediate disable; enabled zero torque is a different state.
`MotorFeedback` includes usable relative wheel speed plus a known fault status.
Speed alone does not imply that the device reported no fault.

`limit_motor_command` checks explicit nonzero policy limits, command/feedback
validity, clock/epoch, age and matching provenance. Missing/invalid input and any
reported device fault disable all outputs. It clips torque per channel and
suppresses outward torque at/beyond the configured relative-speed guard; inward
torque is permitted. Each limited channel is reported in a bit mask. This guard
cannot guarantee an absolute speed ceiling under coupled body acceleration,
measurement delay or external torque. It does not invent an active brake.

`simulate_actuator` is a stateless ideal torque-source adapter with those guards
and rejects Hardware/Fixture policies. Its output can feed the existing
`AppliedTorques3D` plant input, preserving the wheel-torque sign. Motor lag,
current-to-torque mapping and bearing friction are separate declared plant/device
parameters. Internal wheel friction must be applied as equal/opposite internal
torque in the plant; gimbal friction is external. No measured parameters are
implied by this adapter.

Defaults cannot enable a motor. The generic limiter alone is not hardware
authorization: the later physical driver/runtime must require verified devices,
mapping, watchdogs, limits and explicit arming. An unavailable physical response
must not be converted to a valid-looking simulated response.

Reproduce with the [host/target recipes](BUILDING.md) in a new `chat_outputs`
output root. `control.actuator` adds allocation/sign, nonorthogonal mounting,
atomic failure, clipping, speed-guard, fault, stale/epoch and simulation-provenance
checks to the existing suite. ESP-IDF and native use the same registered
`actuator.cpp` source. This stage does not claim closed-loop performance, SIL,
physical communication or hardware execution; the native simulator bridge and
wheel/attitude loops are subsequent features.
