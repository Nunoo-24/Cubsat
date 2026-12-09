# Three-wheel host demonstration — validation record

23 October 2026. Feature based on DYN1/Simulator integration
`239998d53bad65d66a25eaa3ec80cf235a7048de` (PR #13), with main `da3c666` retained
separately. No automatic merge or hardware activation.

## Executed evidence

- Python 3.12.14 / Windows: **152 tests passed, no skips**, with
  `ADCS_NETWORK_TESTS=1`. This includes 30 real local TCP/HTTP tests and the
  17 independent physical/rotation tests of the new three-wheel model.
- Five browser-detector checks passed with synthetic RGBA images: centroid,
  dark/blank frames, competing points, borders, threshold and isolated noise.
- Four media-lifecycle checks passed with a mocked DOM/media API: no camera
  request on load/replay, denied/missing camera, preserved aspect ratio and track
  release, including cancellation while permission is pending. They did not
  request real camera permission.
- Browser scripts passed JavaScript syntax checks. A real browser displayed
  synthetic replay with 2D motion, full physical quaternion rendering, both
  reference/virtual feedback selection and explicit stop/hold state. The final
  664-pixel panel shows preview and body together; full pose/wheel/torque values
  and charts remain available below. No real webcam/calibration run is claimed.
- DYN1's 12 standalone analytic trajectories passed. The new nonlinear 3D
  refinement, inertial angular momentum, work/energy and cross-axis/DYN1 reduction
  checks are independently described in [the model record](../dynamics/THREE_AXIS.md).
- Explorer content/planner/guidance/adoption checks passed, as did **1019**
  offline interaction checks using jsdom. This does not render or prove Explorer
  layout. Historical evidence, notes and unmerged feature/main scopes remain
  separate; the catalogue contains four legacy messages plus the additive 3D one.

The host integration tests exercise pointing in both image dimensions,
world-up roll control, bounded torque/reference, lost target for two seconds,
stale/reacquired input, no physical time skips, virtual image response to full
attitude, callback/ingress clocks, restarted-session isolation, null absence,
wire shape/unit quaternion, reserved directions, sequence exhaustion and legacy
profiles. The 3D wheel limiter is a **soft guard**; the stress test confirms
above-guard state is reported without artificial clipping, preserving momentum.

## Reproduce and interpret

Follow [the run and test guide](WEBCAM_3D.md). Local logs, screenshots and the
Portuguese delivery report are under ignored `chat_outputs/simulador_webcam/`.
The CI workflow runs Python/network, browser pure/mock and reproducible Explorer
content checks; its result is a separate remote run, not inferred from local
passes. Firmware C++/ESP32 build, canonical S1, native parity, real GS application,
physical camera quality, measured mounting/inertias and SIL/PIL/HIL are outside
this evidence. The confirmed wheel count does not validate hypothetical
orthogonal mounting, gains or operating limits.
