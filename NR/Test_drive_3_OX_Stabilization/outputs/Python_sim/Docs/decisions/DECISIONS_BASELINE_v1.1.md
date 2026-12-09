# Cube ADCS — decision baseline 1.1: three wheels and full attitude

23 October 2026. Adopted under the user's explicit confirmation **three wheels
were supplied by the professor** and authorization to adapt the implemented
system, including the camera. This supersedes only the one-wheel/full-system
assumption in [baseline 1.0](DECISIONS_BASELINE_v1.0.md); unchanged transport,
safe integer/framing, operating mode, ownership, native bridge and evidence
boundaries still apply. Wheel count is user-reported; no bench inspection is
claimed.

| Decision | Adopted successor | Missing evidence |
|---|---|---|
| D-PLANT | Coupled quaternion rigid-body model and three full-rank wheel axes; DYN1 retained as scalar reduction/regression. | Measured mounting, inertia tensor, wheel inertias, friction and actuator response/limits. |
| D-VISION | Timestamped 2D point -> full target direction using capture-time attitude; third rotational reference explicitly inertial/world-up. | Real camera calibration/mounting, S1 estimation and latency/pointing validation. |
| D-HARDWARE | Three reported reaction wheels; orthogonal +X/+Y/+Z simulation is an explicit hypothesis. | Exact axes, devices/wiring, signs/scales, acceptance and operational limits. |
| D-CONTRACT-3D | Prospective shared data 0.2; additive ICD 0.3 `ATTITUDE_3D_DATA`; legacy Yaw projection preserved. | Canonical S1 headers/tests, C++ wire/native mapping and GS adoption. |

The [three-axis model](../dynamics/THREE_AXIS.md) declares locked/effective
inertias, relative/absolute wheel rates, Hamilton body-to-world convention and
coupled momentum equations. Three independent scalar plants are not a 3D model.
The [host webcam feature](../simulator/WEBCAM_3D.md) is a demonstration controller
with ideal state and hypothetical parameters. It does not complete C3/C4,
estimation, calibrated vision, firmware, SIL/PIL/HIL or hardware acceptance.

Existing Level 0, DYN1 and firmware startup evidence remains valid within its
original scope. Historical one-axis documents are retained with successor links.
Planner records distinguish integrated main, dependency PR #13 and this feature
branch. Parameter/acceptance decisions remain open; a passing hypothetical
simulation does not close them. No automatic merge follows from this revision.
