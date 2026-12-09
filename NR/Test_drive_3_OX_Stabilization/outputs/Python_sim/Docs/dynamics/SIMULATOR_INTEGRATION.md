# Simulator with the DYN1 physical plant

**Historical one-axis integration:** retained as a regression. The current
three-wheel [webcam/3D integration](../simulator/WEBCAM_3D.md) uses the coupled
quaternion plant; the old profile below does not represent the complete kit.

The opt-in `dynamics` profile connects the ideal body/wheel plant to the existing
single-threaded Simulator, local dashboard and TCP telemetry. Default startup
still uses the sine fixture. No firmware, Ground Station or TMTC schema changes.

## Start from the repository root

Python 3.10+; standard library only:

```powershell
python -m Simulator --profile dynamics --gui
```

The dashboard opens at http://127.0.0.1:8000 and the TCP endpoint listens at
127.0.0.1:5000. With `--no-browser`, open the printed address manually. Stop with
Ctrl+C. If these ports are occupied, choose different `--port` / `--gui-port`.

For a motor pulse lasting two simulated seconds, then free rotation:

```powershell
python -m Simulator --profile dynamics --gui --motor-torque-duration-s 2
```

Expected behavior using the hypothetical defaults and zero initial state:

| At simulated time | Continuous body yaw | Body rate | Relative wheel rate | Absolute wheel rate |
|---|---|---|---|---|
| 0 s | 0 rad | 0 rad/s | 0 rad/s | 0 rad/s |
| 1 s | -0.05 rad | -0.1 rad/s | 2.1 rad/s | 2 rad/s |
| 2 s | -0.2 rad | -0.2 rad/s | 4.2 rad/s | 4 rad/s |
| 3 s, after pulse | -0.4 rad | -0.2 rad/s | 4.2 rad/s | 4 rad/s |

The body keeps rotating after torque stops because DYN1 has no friction or
controller. With no external torque, total angular momentum stays at its
initial value, here zero within roundoff. Positive motor-on-wheel torque causes
negative body acceleration. The cube renders wrapped yaw, while the plant keeps
continuous yaw internally.

## Local configuration and provenance

| Option | Meaning / default | Provenance |
|---|---|---|
| `--body-inertia-kg-m2` | Effective body inertia, 0.02 kg m² | Hypothetical fixture-v1, not measured. |
| `--wheel-inertia-kg-m2` | Free axial wheel/rotor inertia, 0.001 kg m² | Hypothetical fixture-v1, not measured. |
| `--yaw-deg` | Initial body yaw, 0 degrees; converted to rad | Declared scenario initial state. |
| `--body-rate-rad-s` | Initial body yaw rate, 0 rad/s | Declared scenario initial state. |
| `--wheel-speed-relative-rad-s` | Initial wheel rate relative to body, 0 rad/s | Declared scenario initial state. |
| `--motor-torque-nm` | Applied torque **on wheel**, +0.002 N m | Hypothetical input, not an operational limit. |
| `--external-body-torque-nm` | Applied external body torque, 0 N m | Hypothetical input. |
| `--motor-torque-duration-s` | Optional pulse duration; default continuous motor torque | Local schedule; after the boundary motor torque is zero, external torque continues. |
| `--plant-substep-us` | Maximum RK4 substep, 1000 us | Adopted software baseline; not measured target timing. |
| `--run-id` | Caller run association, hypothetical-dynamics-demo | Local log/snapshot identity. |

Parameters and torques are validated before listening; non-finite/range errors
are rejected. Arithmetic overflow during integration stops the process with a
local error instead of emitting non-finite telemetry or silently clamping a
state. No actuator dynamics or saturation is added.

Examples:

```powershell
# Opposite reaction signs.
python -m Simulator --profile dynamics --gui --motor-torque-nm -0.002

# Angular momentum changes at external torque * elapsed simulation time.
python -m Simulator --profile dynamics --gui --external-body-torque-nm 0.001

# Publication loss while physics continues; truth remains visible separately.
python -m Simulator --profile dynamics --gui --dropout-start-s 3 --dropout-duration-s 2
```

Restart to choose a new configuration or replay from zero. Programmatic
`DynamicsScenario.reset()` restores the declared initial state, pulse schedule
and availability, increments epoch and reanchors the scheduler on its next call.
It does not reset process uptime or wire sequence. There is no new reset/motor
telecommand or HTTP write endpoint. The existing Reset view/Pause chart controls
remain presentation only.

## Data path and explicit ground-truth demonstration

`YawPlant` -> `DynamicsScenario` -> `SimulatorEndpoint` and scheduler-captured
dashboard state. The physical panel shows wheel-relative/absolute rates, current
applied motor and external torque, total angular momentum, inertias, run/epoch,
hypothetical provenance and simulation lag. The cube/attitude graph use the
body's wrapped physical yaw and body rate in this demonstration.

No sensor model or estimator is implemented. The scenario labels its local
sample and dashboard source **SimulatedGroundTruth**; startup logs identify the
physical demo, and the page says **PHYSICAL GROUND TRUTH**. It does not construct
an S1 AttitudeEstimate or claim an estimated attitude. The unchanged wire
ATTITUDE_DATA carries yaw/body rate only: consumers must know they connected to
this explicit simulator demo; the wire has no provenance/authenticity field.
Wheel rate, torque, run metadata and truth fields are diagnostic-only additions,
not new telemetry payload keys. A future sensor/estimator path must replace this
explicit truth demonstration when claiming estimated closed-loop behavior.

`Simulator/samples.py` generalizes the existing Python-local value/checker;
fixture aliases remain available. These records are not canonical firmware S1
definitions, a C ABI or a ctypes bridge. Dropout suppresses attitude publication,
not integration; the separately labelled physical truth remains inspectable.
HTTP serves immutable serialized snapshots and never calls step/reset.

## Scheduling and delays

The real-time runner targets a 1 ms simulation grid. RK4 integrates every
elapsed physical interval, split internally into substeps of at most the chosen
solver size. Pulse end is an exact integer-microsecond input boundary, including
when it lies between solver/grid instants.

Each scheduler pass advances physical time by at most 50000 us to bound work
before servicing sockets. Any remaining backlog is retained, shown as simulation
lag and integrated on subsequent passes. Physics is never analytically jumped
to current wall time or discarded. If the machine cannot keep up, simulation
falls behind real time; this is not evidence of embedded capacity. Measurements
and truth time share the scenario epoch; process uptime and sender time remain
separate. Sequence numbers and networking keep their original rules.

The old 10 ms latest-boundary evaluation remains appropriate only for the
analytic sine/static fixtures. Telemetry and diagnostics keep their 100 ms
opportunities without a packet catch-up burst. Camera, controller and estimator
scheduling are not introduced here.

## Verification

```powershell
$env:ADCS_NETWORK_TESTS = "1"
python -B -m unittest discover -s Tests -p "test_*.py" -v
Remove-Item Env:ADCS_NETWORK_TESTS
python -B -m Simulator.dynamics.examples
```

The integration run on Windows / Python 3.12.14 passed **97/97 tests with no
skips**, including actual loopback TCP/HTTP and the module CLI with the dashboard.
The 13 added checks cover analytic truth-to-wire mapping, momentum, exact pulse
boundaries, external impulse after motor stops, dropout without stopping physics,
reset/replay/instances, invalid configuration, atomic failure across a pulse
boundary, immutable diagnostics and delayed-scheduler catch-up. Real HTTP and
TCP samples are checked against the same physical solution. This does not claim
a test with the external Ground Station application.

The optional UI was also inspected in a real browser: a 2 s pulse yielded
body rate -0.200 rad/s, relative wheel 4.200 rad/s, absolute wheel 4.000 rad/s,
zero applied torque after the pulse and near-zero total momentum.

GitHub Actions repeats the full suite with ADCS_NETWORK_TESTS=1 on Linux and
the twelve isolated analytic trajectories. Inspect PR checks for remote results.
Constant-input solutions are polynomial, so substep agreement does not establish
fourth-order convergence. No physical identification, actuator limits, control,
SIL/PIL/HIL, ESP32 timing or hardware agreement is claimed.
