# Ideal Yaw dynamics (DYN1)

Independent physical plant for one body and one aligned reaction wheel.
Standard-library Python 3.10+; no network, sensor, controller or firmware import.
See [model and parameter register](../../Docs/dynamics/DYN1.md) and
[validation evidence](../../Docs/dynamics/VALIDATION.md).

## Run from the repository root

```sh
python -B -m unittest discover -s Tests -p 'test_dynamics.py' -v
python -B -m Simulator.dynamics.examples
```

The example emits twelve hypothetical trajectories and an analytic/error summary
under ignored `chat_outputs/dynamics_model/validation/`. Override the location
with `--output-dir PATH`. No third-party package is required.

## API

```python
from Simulator.dynamics import Parameters, InitialState, AppliedTorques, YawPlant

# HYPOTHETICAL numerical fixtures, not identified project hardware.
plant = YawPlant(Parameters(0.02, 0.001), InitialState(0.3, 0.4, -2.0),
                 run_id="hypothetical-example", max_substep_us=1000)
initial_truth = plant.snapshot()
truth = plant.step(10000, AppliedTorques(applied_motor_torque_nm=0.002,
                                       external_body_torque_nm=0.0))
replay_start = plant.reset(InitialState(0.3, 0.4, -2.0), run_id="replay")
```

| Value/operation | Contract |
|---|---|
| `Parameters(body_inertia_kg_m2, wheel_inertia_kg_m2)` | Immutable finite positive SI inertias, mandatory arguments. Body inertia excludes free wheel axial spin inertia. |
| `InitialState(body_yaw_continuous_rad, body_yaw_rate_rad_s, wheel_speed_relative_rad_s)` | Immutable finite state; all fields explicit. |
| `AppliedTorques(applied_motor_torque_nm, external_body_torque_nm=0)` | Immutable finite applied torques, N m; motor input is torque on wheel, not requested body reaction torque. |
| `YawPlant(parameters, initial_state, *, run_id, max_substep_us=1000)` | Independent single-threaded instance; local epoch 0 and simulation time 0; nonblank run ID. |
| `step(dt_us, torques) -> GroundTruth` | Hold inputs over [t,t+dt), integrate, return truth at t+dt. Strict positive integer microseconds, excluding bool. |
| `snapshot() -> GroundTruth` | Read immutable physical truth without advancing time; previous snapshots remain unchanged. |
| `reset(initial_state, *, run_id) -> GroundTruth` | Explicit state, time zero, local epoch incremented. Inertias and solver settings retained. |
| `parameters`, `max_substep_us` | Read-only public configuration properties. Construct a new instance to reconfigure. |

`GroundTruth` contains:

- `run_id`, `epoch`, `simulation_time_us` (exact integer microseconds).
- `body_yaw_continuous_rad`, `body_yaw_wrapped_rad` in [-pi, pi).
- `body_yaw_rate_rad_s`, `wheel_speed_relative_rad_s`,
  `wheel_speed_absolute_rad_s` (body rate plus relative wheel rate).
- `total_angular_momentum_kg_m2_rad_s`.

Only the wrapped field is constrained to [-pi, pi); the continuous angle is
retained across turns. The caller assigns run IDs across instances and logs the
run/epoch pair. Epochs are instance local and have no global uniqueness claim.
These values are ground truth in the Simulation clock domain, not sensor samples
or S1 AttitudeEstimate values; they do not assert calibration or sensor validity.

## Time and failures

Classical RK4 uses a configurable maximum substep, initially 1000 us. A 2501 us
call becomes 1000+1000+501 us. Inputs are constant during each caller interval.
Split calls at torque changes; no remembered torque, input interpolation,
wall-clock catch-up or hidden advance occurs. Snapshot time zero is valid.

Numeric fields accept built-in int/float only, excluding bool, and require finite
conversion. Inertias must be positive. dt and solver substep must be strict
integers in [1, 2^64-1]. Time addition is checked before integration; the bound
is an internal uint64 profile, not the JSON wire bound. Invalid types raise
TypeError; invalid/range/non-finite values raise ValueError; timestamp addition
overflow raises OverflowError. Non-finite derived acceleration, state, absolute
wheel rate or momentum is rejected. Failed step/reset preserves the old state,
time, run and epoch, even after intermediate local substeps have been computed.

Large intervals require proportionally many substeps. The prototype has no
real-time deadline or throughput guarantee. Large angles and time conversions
near the uint64 boundary lose floating-point resolution; boundary tests establish
range handling, not long-duration physical accuracy. Concurrent calls on one
instance are unsupported.

## Simulator integration boundary

The opt-in `python -m Simulator --profile dynamics --gui` now calls this plant
through the [physical scenario adapter](../../Docs/dynamics/SIMULATOR_INTEGRATION.md).
The page explicitly identifies ground truth; no estimator is implemented.
Simulator owns scenario time, scheduling, applied input selection, measurement
generation and logs. Finish each physical interval at an input-change boundary.
The Level 0 analytic-fixture catch-up policy must not skip physical integration.
Generate timestamped simulated measurements from truth and pass them through the
estimator; do not silently publish truth as an attitude estimate.

The adopted 10 ms algorithm, 50 ms camera and 100 ms telemetry profiles belong
to upstream scheduling. Reconcile this Python API, run/epoch lifecycle, canonical
S1 conversion and requested/applied motor adapter when the corresponding
integration is implemented. Body-reaction-to-wheel sign conversion belongs once
in Motor Command & Status. Native C++17 algorithms/J1 ctypes remain separate.

All physical numbers in the example are hypothetical fixtures. Friction,
actuator response/limits, physical identification and 3D/gimbal dynamics are
outside DYN1. These tests establish no calibrated twin, closed-loop performance,
SIL/PIL/HIL, ESP32 execution or hardware agreement. Constant-input ideal solutions
are polynomial; step-size agreement does not demonstrate fourth-order convergence.
