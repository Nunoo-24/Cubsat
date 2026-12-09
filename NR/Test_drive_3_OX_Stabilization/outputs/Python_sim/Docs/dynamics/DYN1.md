# DYN1 model and parameter register

**Retained one-axis regression.** The three-wheel full-system successor is the
[coupled 3D model](THREE_AXIS.md). DYN1's scalar evidence is not a complete kit model.

Revision: DYN1-v1, 22 October 2026. This is a mathematical derivation and host
software verification, not measured hardware evidence.

## Assumptions and derivation

One rigid body and one wheel rotate about aligned +Z axes. The logical frame is
right handed: +X forward, +Y left, +Z up. Positive yaw follows the right-hand
rule. Yaw zero is the declared experiment reference, not geographic north.
There are no other dynamic degrees of freedom, bearing/gimbal friction,
actuator lag, saturation, compliance, or sensor/estimator dynamics in DYN1.

Let theta be continuous body yaw, omega_b the body's absolute yaw rate and
omega_rel the wheel rate relative to the body. The absolute wheel rate is
omega_w = omega_b + omega_rel. J_b excludes the wheel/rotor free axial spin
inertia; J_w is the axial inertia of all parts spinning together.

The body inertia includes fixed components (housing, frame, electronics, etc.)
about the chosen body yaw axis. For an aligned but laterally offset wheel axis,
the rotor centre's orbital contribution m*d^2 belongs in J_b, while its free
spin inertia about its own axis belongs in J_w. Include fixed-body parallel-axis
contributions once. Do not place the rotor's axial J_w in both parameters. This
reduction assumes fixed mounting, aligned axes and no additional translation or
gimbal degree of freedom; misalignment/3D coupling needs a different model.

Motor torque tau_m is applied **on the wheel**. Its internal reaction on the
body is -tau_m. External torque tau_ext acts on the body. The general adopted
equations include signed internal friction tau_f:

```text
J_b * omega_b_dot = tau_ext - tau_m + tau_f
J_w * (omega_b_dot + omega_rel_dot) = tau_m - tau_f
theta_dot = omega_b
```

DYN1 sets tau_f = 0 exactly as an ideal-model assumption, not a measured zero.
Solving for the state derivatives gives:

```text
a_b   = (tau_ext - tau_m) / J_b
a_rel = tau_m / J_w - a_b
theta_dot = omega_b
```

In particular, tau_m/J_w is the **absolute** wheel acceleration, not the
relative wheel acceleration. With tau_ext=0 and tau_m>0, the body accelerates
negative, the absolute wheel accelerates positive, and the relative wheel
accelerates faster than its absolute rate.

The total yaw angular momentum is

```text
H = J_b*omega_b + J_w*(omega_b + omega_rel)
  = (J_b+J_w)*omega_b + J_w*omega_rel
H_dot = tau_ext
```

Thus internal motor torque redistributes H, while external torque changes H.
For constant inputs over an interval t starting at the declared initial state:

```text
omega_b(t)   = omega_b0 + a_b*t
omega_rel(t) = omega_rel0 + a_rel*t
theta(t)     = theta0 + omega_b0*t + (a_b/2)*t^2
omega_w(t)   = omega_b0 + omega_rel0 + (tau_m/J_w)*t
H(t)         = H0 + tau_ext*t
```

These are independent closed-form test oracles. No controller or torque request
conversion is hidden in the plant. Motor Command & Status will own the single
conversion from body-reaction demand to motor-on-wheel torque upstream.

## Register

All values below are revision `fixture-v1` unless specified. Uncertainty of
physical inertia is **unknown**, since no measurement or hardware identification
exists. The fixture values have no physical accuracy or operational-limit claim.

| Category | Name/definition | SI unit | Value | Provenance / reference |
|---|---|---|---|---|
| Model parameter | J_b, effective body inertia as defined above | kg m² | 0.02 | Hypothetical numerical fixture; selected here for visible reactions. No hardware source. |
| Model parameter | J_w, rotor/wheel free axial inertia | kg m² | 0.001 | Hypothetical numerical fixture; selected here, not an actual wheel value. |
| Model assumption | tau_f, internal friction | N m | exactly 0 | Ideal DYN1 scope, DYN1_TASK §4; not identified friction. |
| Initial state | theta0, continuous yaw | rad | 0.3 | Hypothetical example; zeros and wrap-boundary fixtures also used in tests. |
| Initial state | omega_b0, absolute body rate | rad/s | 0.4 | Hypothetical example, not a gyro measurement. |
| Initial state | omega_rel0, relative wheel rate | rad/s | -2 | Hypothetical example, not motor feedback. |
| Solver | max_substep_us | s | 0.001 default; 0.0005 and 0.00025 comparison | Adopted D-PLANT software profile; stored as integer microseconds. Configurable, not an embedded timing measurement. |
| Solver | method | — | fixed maximum-step classical RK4 | D-PLANT / DYN1_TASK §5. Final remainder may be shorter. |
| Time profile | simulation_time_us initial value | s | 0 | Explicit local simulation epoch, not wall-clock. |
| Time profile | MAX_TIME_US | s | (2^64-1)*1e-6 | Local uint64-compatible storage profile aligned with internal S1 time; not the TMTC wire bound. |
| Test input | motor torque in free / motor / external / combined examples | N m | 0 / 0.002 / 0 / 0.002 | Hypothetical constant applied inputs; no motor limit inferred. |
| Test input | external torque in same examples | N m | 0 / 0 / 0.003 / -0.001 | Hypothetical disturbances. |
| Example schedule | reporting interval | s | 0.01 plus final 0.000123 | Numerical output sampling only, not an algorithm/sensor scheduler. |
| Example schedule | terminal instant | s | 2.000123 | Common comparison instant. |
| Validation | relative tolerance | — | 2e-11 | Numerical acceptance choice, DYN1-v1. |
| Validation | absolute tolerance | matching compared field | 2e-12 | Numerical acceptance floor in each SI field, DYN1-v1; not physical uncertainty. |

All additional transient test values appear explicitly in `../../Tests/test_dynamics.py`.
They are numerical fixtures, including deliberately unrealistic extremes used to
check arithmetic rejection. Parameters are mandatory constructor arguments;
the plant does not silently install the example's inertias or initial state.
Actuator limits, real friction, motor response, mass/offset dimensions and
identified inertias remain unknown and are not configurable physical features
of this delivery.

## Numerical interpretation

RK4 evaluates four state derivatives per substep, with integer-microsecond
subdivision. For constant inputs, rate derivatives are constant and angle is
quadratic. Classical RK4 integrates these polynomials exactly in exact
arithmetic. The remaining discrepancies are floating-point accumulation and
representation error; an h^4 ratio is neither expected nor established here.

The 1000/500/250 us comparison checks common terminal states and independent
analytic/impulse oracles. It does not validate future friction, lag, switching,
stiction or impacts. Those extensions need appropriate nontrivial convergence
and discontinuity handling, with a new parameter/provenance revision.

Angles/rates use Python binary64 floats. Extremely large continuous angles lose
small-angle resolution, and timestamp-to-seconds conversions lose microsecond
resolution near the uint64 boundary. Integer timestamps themselves remain exact;
the boundary test is a range/atomicity test, not long-duration accuracy evidence.
Choose practical run lengths and scales and verify tolerances for future cases.

## Source traceability

Adopted baseline commit: `fc0e1467cb79322846f2e7b70928fcbce23482c8`, PR #12.
The isolated DYN1 task was completed before this repository integration.

- [Decision baseline v1.0](../decisions/DECISIONS_BASELINE_v1.0.md), D-PLANT and D-BRIDGE.
- [Shared firmware data contract v0.1](../firmware/SHARED_CONTRACT_v0.1.md),
  frames, relative/absolute wheel rate, simulation time and S1 ownership.
- [Plant API](../../Simulator/dynamics/README.md).
- [Validation evidence](VALIDATION.md).

No external paper, manufacturer value, or measurement was needed or claimed.
