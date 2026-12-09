# DYN1 repository integration validation

Executed 22 October 2026 on Windows, Python 3.12.14, standard library only.
Base: main at `fc0e1467cb79322846f2e7b70928fcbce23482c8` (PR #12).

## Commands executed from the repository root

```sh
python -B -m unittest discover -s Tests -p 'test_*.py' -v
python -B -m Simulator.dynamics.examples --output-dir <local-output-directory>
```

The actual interpreter was the desktop application's bundled Python executable;
the unavailable WindowsApps alias was not used. Generated trajectories and logs
were retained in ignored local task outputs, outside versioned source files.
Omitting `--output-dir` uses ignored `chat_outputs/dynamics_model/validation/`.

## Results

- **33/33 host tests passed**: 16 DYN1 checks and 17 existing protocol checks.
  Recorded execution time: 0.088 s (not an embedded performance measurement).
- **12/12 hypothetical trajectories passed**: free motion, motor torque,
  external torque and combined torque, each with 1000/500/250 us maximum substeps.
- Each CSV has 202 samples including initial zero and common terminal time
  2000123 us. Analytic state/impulse checks pass at every sample; all terminal
  state fields agree across solver settings within declared tolerances.
- The dynamics implementation is unchanged from the isolated verified DYN1
  plant; imports/example output handling were adapted for repository use.

Maximum absolute discrepancies against analytic states and external impulse:

| Field (units carried in name) | Maximum absolute discrepancy |
|---|---|
| `angle_rad` | 1.89626093e-13 |
| `body_rate_rad_s` | 1.89070981e-13 |
| `relative_rate_rad_s` | 6.99440506e-13 |
| `absolute_rate_rad_s` | 8.88622509e-13 |
| `momentum_kg_m2_rad_s` | 4.66987560e-15 |

Acceptance: relative tolerance 2e-11, absolute floor 2e-12 in the compared SI
field. These are numerical tolerances, not physical parameter uncertainty.

## Coverage and limits

Checks cover zero/positive/negative motor torque, body reaction signs,
absolute/relative wheel distinction, nonzero initial rates, conservation under
internal torque reversals and momentum change under external impulse. They also
cover yaw wrap boundaries/continuous state, partitioned input intervals, final
short substeps, immutable snapshots, reset/replay, independent instances,
invalid/non-finite inputs, uint64 timestamp overflow and atomic failures after
intermediate local substeps.

Constant-input ideal solutions are polynomial. Roundoff-scale agreement does
**not establish fourth-order convergence**, or validate future friction, actuator
response, saturation, impacts or discontinuous dynamics. Hypothetical fixture
inertias are not identified hardware. No closed-loop, calibrated twin,
SIL/PIL/HIL, ESP32 execution or physical agreement is claimed.

## Original isolated-package integration scope

The original isolated-package commit added only `Simulator/dynamics/`, the new dynamics
test, `Docs/dynamics/` and a focused GitHub Actions workflow. It does not include
the active, uncommitted Level 0/dashboard changes from the other checkout.
In that first commit, no existing firmware, Ground Station, protocol or Simulator endpoint was changed.

The workflow repeats the Python regression suite and analytic trajectory checks
on Python 3.12 under Linux. A workflow definition is not itself evidence that a
remote run has passed; inspect the branch/PR checks for current remote status.

The later [physical demo integration](SIMULATOR_INTEGRATION.md) now consumes the
plant with explicit scheduling and run/epoch handling. Its additional validation
is recorded separately there. Sensor-generated measurements, S1/native conversion
and the requested/applied actuator adapter remain future work. See the
[API handoff](../../Simulator/dynamics/README.md#simulator-integration-boundary).
