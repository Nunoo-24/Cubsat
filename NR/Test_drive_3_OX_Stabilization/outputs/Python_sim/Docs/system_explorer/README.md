# Cube ADCS — System Explorer

Edition **0.7-en**, reviewed 23 October 2026 against integrated main
`4db5432bc01f49c4f231ee62e638c5288c508519`. The exact check time is recorded in
`planner.json` and displayed in the application. This is an English offline
documentation/planning tool; it does not contact GitHub, transmit commands or
operate hardware.

## Open and explore

Open `index.html`, `Open.cmd`, or the repository's `Interfaces/System Explorer.cmd`.
Keep the directory together when sharing it. No installation, server or network
access is required for this viewer. GitHub displays its source rather than
executing the HTML; download/update the checkout and open it locally.

1. Start with **Project Overview** for implemented scopes, documented next work,
   blockers and validation boundaries.
2. Compare **Current Implementation** and **Planned Architecture**. Select a
   block or arrow, use Explore and breadcrumbs, drag/zoom the map or press Fit.
3. Open **Guided Walkthroughs**: the implemented host demo, status query, future
   onboard measurement and future onboard pointing paths have 20 steps in total.
4. Use **Task Board**, filters and dependency/impact cards. **Decisions** includes
   resolved choices and the two remaining physical-evidence questions.
5. Inspect **TMTC messages**, source readers and contextual **Glossary**. Global
   search includes blocks, interfaces, tasks, decisions, messages, terms and walks.

## What is implemented, and what the highlights mean

The ideal mathematical plant (DYN1 and coupled three-wheel quaternion model),
Python host endpoint, strict Python codec, host pointing demonstration,
webcam/replay detector and virtual camera, and Windows launchers are integrated.
Simulation orchestration, dynamics and simulated I/O are highlighted inside the
simulator view. These are scoped code deliveries, not completion of the entire
simulator or validation of the physical kit.

`PLANT` tracks mathematical implementation/tests; `PLANT-ID` separately preserves
unmeasured mounting, inertia tensor, wheel inertias, friction, response and limits.
`HOST-VISION` tracks browser/replay/virtual-camera code and synthetic/mock evidence;
`VISION` remains the future onboard calibrated chain. The camera-role highlight
explicitly means host input code. It does not certify the physical camera.

The **ADCS cube** context still means **C1 startup only**. Canonical C++ S1,
C1/S1 integration, native firmware C2, full onboard control/estimation, C ABI/ctypes
algorithm reuse, ESP32 transport and the Ground Station application are not
delivered. Python-local samples and ideal physical state are not S1 or an IMU
estimator. A documentary arrow does not prove integrated operation between all
of its architectural roles; host dispatch/encoding are labelled separately from
their future native counterparts.

The host demo has two-angle point input; world-up/ideal state supplies roll.
Hypothetical orthogonal axes, inertia, gains and soft wheel-speed guard are not
measured hardware or safety limits. Three supplied wheels are user-reported,
not a bench inspection. No Cube_Firmware/SIL/PIL/HIL or physical acceptance follows
from the Python demonstration.

## Contracts, interfaces and evidence

Baseline 1.1, prospective source contract 0.2 and ICD 0.3 are integrated through
PR #15; DYN1 integration is PR #13, Level 0 is PR #14 and launchers are PR #16.
Sources and evidence use immutable commit links, including the current main
snapshot. Earlier publication-stage wording in source documents is retained as
history and labelled in source provenance; it is not current feature status.

The catalogue contains four legacy messages and additive `ATTITUDE_3D_DATA`.
GET_STATUS remains an exactly empty status query, with ACK then SYSTEM_STATUS;
it adds no motor command. Safe integers, bounded NDJSON, negative ACK and fatal
direction/envelope rules are implemented in the host and remain requirements for
other consumers. The full quaternion/body-rate/relative-wheel payload is checked
separately from the common envelope and the legacy projection.

In general 3D motion legacy `yaw_rate_rad_s` is the Euler-Yaw projection derivative,
not body-Z rate. It is suppressed at the specified projection singularity while
full attitude may remain usable. Body XYZ rates are not Euler derivatives or
wheel-relative spin. Configurable telemetry opportunities are initially 10 Hz;
GS receive age >=500 ms is stale and reconnect clears availability. The GS
application remains unimplemented, so these are requirements rather than a
claimed GS UI demonstration.

CLI defaults are TCP 5000 / dashboard 8000. The Windows simulator launcher uses
5002 / 8002. Browser scenario HTTP metadata is local input, not TMTC or a new GS
control channel. The native bridge arrows remain prospective.

## Planner maintenance and manual reviews

`planner.json` contains 21 scoped tasks and ten decision records. Development,
host execution, target compilation and physical execution are separate. Fresh
review results are distinguished from dated PR records. No project-completion
percentage, deadline or private teammate activity is inferred.

`planner-notes.json` is human-owned and preserved byte-for-byte. Notes are plain
text, shared through normal commits/PRs, and bundled with `build_planner.py`.
The earlier history entries remain intact; this review appends the exact previous
and new main SHAs. The banner is a dated snapshot and does not poll GitHub.

Use the [on-demand review contract](WEEKLY_REVIEW.md). Reviews remain manually
started, restricted to this directory, validated and published as a PR for human
review. No recurring execution or automatic merge is enabled by this update.

Maintain `data.js` for roles/maps/messages, `guidance-data.js` for interpretation
facts and walks, and `planner.json` for reviewed state/evidence. Implemented
highlights derive from implemented task scopes and explicit context projections;
do not add a second progress-state list. Preserve stable IDs and historical
records when separating delivered code from physical identification or native
delivery. `build_sources.py` reads only committed snapshots/manifest and records
source commits, original-byte hashes and normalized snapshot hashes. Do not use
ignored local logs as evidence links that teammates cannot open.

## Development checks

Run `node verify.cjs`, `node verify_planner.cjs`, `node verify_guidance.cjs`,
`node verify_adoption.cjs`, `node verify_review.cjs`, and both Python bundle builders
with `--check`. `pnpm check` runs the content/model checks. For interaction checks,
install the pinned development dependency with `pnpm install --frozen-lockfile
--ignore-scripts`, then run `pnpm test` (Node 24.15+ in 24.x, or Node 26+).
Runtime has no external dependencies.

See [the dated review](REVIEW_2026-10-23.md) and [validation scope](VALIDATION.md).
Offline DOM tests do not render layout. A real-browser visual review of this
Explorer edition remains pending under the previously reported preview policy.
