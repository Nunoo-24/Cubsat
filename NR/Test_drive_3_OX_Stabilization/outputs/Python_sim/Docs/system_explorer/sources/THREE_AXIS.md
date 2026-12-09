# Coupled three-axis body and three reaction wheels

**Scope:** ideal rigid-body rotation with three balanced, axisymmetric wheels on
fixed body axes. The user confirmed three supplied wheels on 23 October 2026,
superseding the earlier one-wheel interpretation of the guide. This model is
not a calibrated representation of the mounting, gimbal, friction or motor.
The original [DYN1](../../dynamics/DYN1.md) remains a single-axis analytic regression.

## Frames, state and parameters

Body axes are right handed: X forward, Y left and Z up. World axes coincide at
identity attitude. Quaternion `quaternion_wxyz` is Hamilton scalar-first q_WB,
an active rotation from body coordinates to world. Angular velocity is expressed
in body coordinates. Quaternion kinematics use body angular velocity on the
right. Euler presentation uses Rz(yaw) Ry(pitch) Rx(roll); displayed roll/yaw
are wrapped to [-pi,pi). Euler coordinates are singular at pitch +/-pi/2;
the integrated quaternion is not.

`Parameters3D` declares:

- `locked_inertia_kg_m2`: symmetric positive-definite body/assembly inertia with
  wheel axial degrees of freedom locked. Include all fixed and transverse rotor
  contributions; do not omit or double-count hardware contributions.
- `wheel_inertias_kg_m2`: three positive axial wheel/rotor inertias.
- `wheel_axes_body`: three body-frame unit vectors, one per wheel. These are
  the **columns** of allocation matrix A. Full-rank mounting is required for
  the three-wheel configuration; axes need not be orthogonal.
- Effective inertia J_eff = J_lock - A Js A^T must also be positive definite;
  the implementation verifies both inertia matrices and rejects singular or
  severely ill-conditioned allocation. Js is the diagonal axial-inertia matrix.

The angular state contains body angular velocity omega and the three wheel
speeds Omega **relative to the body**, alongside the quaternion. Axial absolute
wheel speeds are Omega_i + a_i^T omega. They are axial projections, not three
independent body rates or the full rotor angular-velocity vector.

`Parameters3D.hypothetical_orthogonal()` is a numerical fixture only:

| Parameter | Value | Provenance |
|---|---|---|
| J_lock, kg m^2 | diag(0.021, 0.026, 0.031) | Hypothetical assembly inertia. |
| Js, kg m^2 | diag(0.001, 0.001, 0.001) | Hypothetical axial wheel inertias. |
| J_eff, kg m^2 | diag(0.020, 0.025, 0.030) | Derived from the fixture above. |
| Wheel axes | +X, +Y, +Z | Ideal orthogonal fixture, not inspected mounting. |
| Maximum RK4 substep | 1000 us default | Adopted numerical test setting. |

Real mounting, mass/inertia identification, friction, response and operating
limits remain separate evidence. A different wheel arrangement is supplied
through A; no hard-coded assumption links wheel number to a measured axis.

## Coupled equations and derivation

Inputs are the three **applied motor torques on the wheels**, u, and external
torque on the body, L_ext, expressed in body coordinates and held over the
requested interval. Desired body reaction torque is a different quantity.

Total body-coordinate angular momentum is

```text
H_B = J_lock omega + A Js Omega
```

The body-frame transport equation is dH_B/dt + omega x H_B = L_ext.
For a balanced axisymmetric rotor the motor's axial torque satisfies
u_i = Js_i (Omega_dot_i + a_i^T omega_dot). This motor equation is the balanced
limit in [Alcorn et al., 2018, equation 42](https://www.hanspeterschaub.info/PapersPrivate/Alcorn2018.pdf).
The reference-frame transport relation is also developed in
[MIT rigid-body dynamics notes](https://ocw.mit.edu/courses/8-09-classical-mechanics-iii-fall-2014/6fe39e8d5ce4ce746ca256dfea665eda_MIT8_09F14_Chapter_2.pdf).

Substitution gives the implemented ideal model:

```text
J_eff omega_dot = L_ext - A u - omega x H_B
Omega_dot       = Js^-1 u - A^T omega_dot
q_dot           = 0.5 q Hamilton-product (0, omega)
```

The gyro term couples the axes even if the fixture matrices are diagonal.
Dropping it and running three unrelated copies of DYN1 is not this model.

For identity attitude, motion and inputs along a single principal axis and
the aligned wheel, the equations reduce to DYN1 with
J_b = J_eff[axis,axis] and J_w = Js[wheel]. Thus a positive wheel torque gives
negative body acceleration when external torque is zero. The relative wheel
acceleration includes the body's acceleration; u/Js alone is the absolute
axial acceleration, not the relative acceleration.

The world angular momentum is H_W = R(q_WB) H_B. With no external torque it
must remain constant even when internal motor torques change the distribution
between wheels and body. H_B need not have constant components as the body
rotates. Rotational kinetic energy is

```text
T = 0.5 omega^T J_eff omega
    + 0.5 sum_i Js_i (Omega_i + a_i^T omega)^2
```

It is conserved with zero external and motor torque. With motor torque,
the motor power is sum_i u_i Omega_i: **relative** wheel speed determines
shaft work. External power is L_ext dot omega. Tests verify the ideal work
balance; friction, saturation and actuator lag must be applied/documented in
the actuator/scenario layer, not silently inside this ideal plant.

`motor_torques_for_body(parameters, demand)` solves A u = -demand. It is a
static motor-reaction allocator only. It does not add gyro compensation,
controller gains, limits or a momentum-unloading actuator.

## API and integration behavior

Module: `simulator.dynamics.three_axis`.

```python
parameters = Parameters3D.hypothetical_orthogonal()
plant = ThreeWheelPlant(parameters, InitialState3D(), run_id="demo")
truth = plant.step(10000, AppliedTorques3D(
    motor_torque_nm=(0.001, -0.001, 0.002),
    external_body_torque_nm=(0.0, 0.0, 0.0)))
```

Imports are explicit from that module; no competing S1 C++ definitions are
created. Initial state, inputs and returned truth are immutable value records.
Snapshots include quaternion, Euler views, body rates, relative/absolute axial
wheel speeds, body/world momentum, kinetic energy, run ID, epoch and simulation
microseconds. Reads do not step. Reset accepts explicit initial state/run ID,
returns time to zero and increments the instance epoch. There is no hidden clock,
socket, sleep or shared model state.

A step requires a positive integer microsecond duration; larger intervals are
split at max_substep_us with a final shorter step when needed. Inputs remain
constant over the declared interval. Simulation scheduling/input changes must
split their boundaries explicitly. RK4 integrates the coupled quaternion/rates;
the quaternion is normalized after each accepted local substep. Invalid input,
time overflow or non-finite arithmetic leaves state/time/epoch unchanged; local
intermediate values are committed only when the full call succeeds.

An external body-frame torque is constant in that frame over the call; it does
not generally represent a constant world-frame torque during rotation. Convert
or update a world-fixed perturbation at the appropriate integration stage in
a later documented force model. Three-wheel count does not establish calibrated
3D gimbal friction/gravity or active hardware operation.

## Verification and evidence limits

Run from the feature checkout:

```powershell
python -B -m unittest discover -s Tests -p "test_dynamics_3d.py" -v
```

The dedicated suite covers independent constant-input solutions and DYN1
reduction for X/Y/Z; a spherical body's analytic axis-angle rotation; general
quaternion transforms and display singularity handling; conserved world
momentum with internal actuation; free-body cross-axis motion and energy;
external torque impulse; motor work; nonorthogonal allocation; replay/instance
isolation and atomic rejection/overflow. The first local run passed **17 tests**.

Unlike the constant-input scalar polynomial, the nonlinear free three-axis
case supports a meaningful step-refinement experiment: 1000/500/250 us results
are compared against a 125 us reference at a common terminal time. The test
checks decreasing error at a rate compatible with fourth-order behavior in
this smooth fixture. This is evidence for that ideal numerical case, not a
proof for every torque schedule, discontinuous friction or calibrated device.

Camera/controller/endpoint tests must independently verify that this truth
actually drives the renderer and observations. None of these host/model tests
alone establish S1 estimation, C++ parity, SIL/PIL/HIL or measured hardware.
