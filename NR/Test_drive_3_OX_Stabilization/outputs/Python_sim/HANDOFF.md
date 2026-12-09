# Snapshot handoff — 3 axis motor manual control - 6.12.26

**Snapshot date:** 2026-12-06

**Project:** `cube-adcs-2026`
**Snapshot checkout:** `Snapshot_3_axis_motor_manual_control_6.12.26`
**Published commit:** resolve the snapshot tag/branch on GitHub (the immutable
  commit is reported in the GitHub release and verification record).
**Published tag/branch:** `3-axis-motor-manual-control-2026-12-06` /
`snapshot/3-axis-motor-manual-control-2026-12-06`
**GitHub release:** <https://github.com/Simons-3/cube-adcs-2026/releases/tag/3-axis-motor-manual-control-2026-12-06>

**Canonical setup:** [README.md](README.md) and
[`Docs/SETUP_ALL_PLATFORMS.md`](Docs/SETUP_ALL_PLATFORMS.md).

**Canonical board:** [`Docs/integration/COMMISSIONING_KANBAN.md`](Docs/integration/COMMISSIONING_KANBAN.md).

**Development lessons and recovery index:**
[`Docs/DIFFICULTIES_AND_RECOVERY.md`](Docs/DIFFICULTIES_AND_RECOVERY.md).

## First session checklist for a new agent

1. Read this file, README, and the Kanban before changing source.
2. Run `git status --short --branch`; preserve user changes and do not assume
   the working tree is disposable.
3. Use the README's platform setup. Run the simulator/GS first if no hardware
   is available.
4. For the real Cube, use Wi-Fi/TCP for runtime and USB only for flashing or
   read-only probes. Read the Cube endpoint and current password from the
   owner; never put the password, NVS, or a full flash backup in Git.
5. Before any motor work, verify a single GS process, Cube identity, fresh
   measured X/Y/Z feedback, battery state, zero targets, controller mode/fault,
   and operator readiness. Do not equate ACK with actuation or target with
   measured RPM.
6. Do not flash in this snapshot handoff. If future work needs a flash, first
   make and hash a private full-flash backup, record exact image/hash/offset,
   confirm NVS is not erased, and agree on rollback.
7. Check `git diff --check`, run the relevant tests, and update the Kanban and
   progress record with facts, failures, and next actions.

## Verified project state

### Software and runtime

- The Ground Station is a Tk desktop application. It contains Overview,
  Control, telemetry/diagnostics and event-log views. UI modules call reusable
  feature/model/controller modules; the tabs are display areas, not separate
  copies of features.
- The Control view has independent X/Y/Z target-versus-measured RPM plots and
  manual signed-RPM controls. Manual requests use the Cube's Wi-Fi/TCP TMTC
  endpoint. Only one wheel may be commanded nonzero at a time. The operator
  reported manually moving all three physical wheels; the third encountered a
  current-threshold block. Preserve that as an operator observation. It is not
  evidence that all three check sequences passed without interruption.
- The operator manual interface is intentionally usable between actions.
  It does not remove the Cube's checks. A host lease refreshes an active
  request; Cube task logic refreshes the moteus watchdog. On stale feedback,
  fault, battery critical state, lease expiry, or link loss, the firmware
  requests stop/inhibit. The watchdog is an independent backstop, not proof
  that a wheel has already physically stopped.
- The separate measured speed comes from motor-controller feedback. Check
  `MOTOR_SPEEDS` and `MOTOR_DIAGNOSTICS` freshness/mode/fault/current. Stop
  completion needs fresh feedback and coast-down evidence; an accepted STOP
  acknowledgement alone is not physical stop confirmation.
- Z telemetry has historically had more CAN timeouts/errors than X and Y. A
  later live capture had a large accumulated Z timeout count; the current
  sample could still be fresh. This needs further reliability work.
- Latest GUI evidence recorded in the progress file showed Wi-Fi/TCP connected,
  all targets at zero, and near-zero measured RPM. That captured session had
  X/Y fresh samples and a Z freshness gap. Battery was about 25.0 V pack and
  no low warning. This is a timestamped observation, not a guarantee of current
  runtime state. No nonzero target was sent in the final snapshot-preparation
  session.
- At the final cleanup review on 2026-12-06, no Ground Station Python process,
  Cube TCP connection, or USB VID:PID `303a:1001` was visible to the agent
  session. The Ground Station/Cube are therefore **not confirmed connected
  now**. Recheck before operation; the earlier ~25 V and axis-freshness values
  are historical readings, not live status.
- The active application image previously read back from the Cube matched the
  local built app: 1,198,720 bytes, SHA-256
  `bccd4bf4c4279d857a525e49c003c75755b93fac7f669b9b9c77d3287db0ff7c`, app
  offset `0x20000`. This snapshot session did not flash the Cube. The binary
  is excluded from publication because the local board profile embeds a
  private Wi-Fi AP password.
- Dated Ground Station screenshots and the raw stationary IMU CSV are excluded
  from the public snapshot. The final cleanup removes the superseded local
  evidence copies; their measured conclusions and limitations are summarized
  in this handoff and the motor progress record.
- The tracked default firmware board profile is intentionally inert. The
  working hardware image depends on an ignored local board profile with the
  physical CAN/SPI map, sensor/battery configuration, output enables, and
  network credential. A clean clone can build the portable host project and
  run the simulator, but cannot recreate the exact physical runtime image
  until the owner supplies/reviews a sanitized hardware profile and keeps
  credentials local. Do not silently use the inert default as if it were the
  active hardware configuration.
- Battery warning is 3.8 V/cell-equivalent average (22.8 V pack for 6S).
  Critical is 3.5 V/cell-equivalent average (21.0 V pack). The pack ADC
  measures pack voltage; per-cell values are averages, not individual cell
  measurements. Critical inhibits configured motor outputs while the ESP
  stays awake and continues telemetry. Do not restore deep sleep, light sleep,
  or intentional low-battery reboot behavior.

### Hardware values and assumptions

- Logical wheel X/Y/Z to physical axes was confirmed by operator-observed
  manual turns. Node/bus routing and the current three-controller map are
  board-profile configuration, not global assumptions for other hardware.
- User-set project request/display range is ±3,000 RPM. Do not call this an
  independently verified moteus hardware speed clamp.
- The previous 12 V motor-phase limit, 5 A basis, 2.5 A tripwire, and 0.05 N·m
  velocity torque cap were guesses; the user said the 12 V value was made up
  and that the other current/torque values were assumptions. None should be
  presented as a verified rating or factory setting. Current-threshold checks
  remain an open hardware/configuration question; do not bypass them.
- The assembled cube's buzzer GPIO44 produced an audible SOS test on
  2026-12-04. The supplied board drawing labels GPIO2. The assembled-board
  observation is stronger evidence for this cube, but keep the drawing/runtime
  discrepancy recorded until the board documentation is corrected.
- The professor's PDF proposes an earlier pinout and lists a one-wheel setup.
  The current assembled project was expanded to three wheels and has different
  profile evidence. Do not copy the professor's old pin list into the current
  board profile without hardware verification.

## Architecture and data flow

```text
Operator
  └─ Ground Station Control tab (target request, UI lease refresh)
       └─ shared TMTC command + NDJSON framing
            └─ Wi-Fi/TCP, Cube server at configured endpoint
                 └─ Cube command/session validation
                      └─ per-axis arbitration and firmware output checks
                           └─ CAN-FD/SPI transport → moteus controller → wheel

moteus speed/current/mode/fault ─┐
IMU / magnetometer / camera ─────┼─ Cube telemetry snapshot → TMTC/TCP
battery monitor / buzzer state ──┘                         → GS models
                                                           → plots/cards/log
```

| Area | Responsibilities and entry points |
|---|---|
| Ground Station | `Ground_Station/ground_station/ui/main_window.py` builds the shell; `ui/tabs/` assembles screens; `ui/features/wheel_rpm_control.py` owns manual wheel interaction; `features/motors/` owns RPM plotting/timed-run models; `application/session_controller.py` coordinates endpoint and actions; `transports/` handles TCP/serial/legacy links; `telemetry/` validates and routes measurements. |
| Cube firmware | `Cube_Firmware/main/app_main.cpp` enters ESP-IDF; `components/adcs_runtime/` owns board profile, tasks, Wi-Fi/TCP, camera, sensor/battery acquisition and motor polling/output; `components/adcs_tmtc/` parses commands and serializes responses; `components/motor_transport/` handles SPI/MCP2518FD/moteus transport. |
| Shared contract | `Shared/protocol/TMTC_ICD.md` is the human-readable wire contract; `Shared/python/` contains Python message validation/builders. Firmware has its C++ session/codec. Keep both sides compatible. |
| Simulator | `Simulator/` provides a deterministic host endpoint and UI. It is software evidence only; it does not prove a live CAN bus, battery reading, physical stop, camera optics, or motor mapping. |
| Native bridge | `Native_Bridge/` exposes portable C++ model/runtime code to host tests and simulator integrations. |

## Commands and UI meaning

- **Manual target:** choose exactly one axis, enter signed RPM, press `APPLY /
  HOLD`. A nonzero target remains requested while the lease is refreshed; it
  is not a one-shot pulse. Applying a different target changes that request.
- **STOP MOTOR / STOP ALL WHEELS:** direct wheel-speed path requests
  `STOP_WHEELS`; all enabled motor paths receive a stop request. Wait for fresh
  near-zero measured RPM and idle diagnostics.
- **Red top-bar STOP:** separate emergency command, zero torque and latches
  general control mode as `STOPPED`. It is not `STOP_WHEELS`, and neither
  command mechanically brakes a wheel.
- **VERIFY STOP / RE-ARM:** host/UI re-arm sequence checks fresh stopped
  feedback and diagnostics before allowing motor requests. It does not itself
  command motion.
- **Target vs measurement:** target RPM is setpoint; measured RPM is controller
  feedback. Missing/stale feedback is not zero. Plots should retain gaps.
- **Timed motor check:** separate supervised timed feature; manual controls do
  not require starting a timed trial. Only an operator-supervised, wheel-clear
  procedure should command motion.

## Build and verification record

- Fresh remote clone of the published tag in WSL: Python environment created
  from `requirements.txt`; **541 tests passed, 88 skipped**. Skips are opt-in
  network/live checks; the output reported no failure.
- Fresh remote clone of the published tag in WSL: native CMake build succeeded
  and **82/82 CTest tests passed**.
- The GitHub release title is `3 axis motor manual control - 6.12.26`. Verify
  the branch/tag commit and fresh clone after publishing documentation changes.
- ESP-IDF 6.1 runtime build was not verified in the final local environment;
  its active shell exposed ESP-IDF 5.3.5-dirty and the required IDF 6.1 Python
  environment was unavailable. The project CMake explicitly requires IDF
  6.1.x. Do not claim a fresh clone can produce the flashed image until the
  6.1 build and hardware profile are reconstructed.
- WSL setup was followed from the remote clone, including a new virtual
  environment, dependency installation, Python tests, C++ build and CTest.
  The GUI was not opened in this final verification session. Native Windows,
  Linux and macOS instructions are documented but not exercised here.
- No motor movement, firmware flash, or battery discharge test occurred during
  snapshot documentation/preparation.

## Professor objectives retained in the roadmap

Source: `4_-_Cube_Reaction_Wheels_STUDENTS_EN.pdf` in the course/project
directory; it is not redistributed in this public snapshot. The following are
the instructor's stated objectives, not claims that this snapshot achieves
them:

- Pages 3 and 10: autonomous vision-guided pointing; center a target from 30°
  in under 6 s, hold within ±2° for 60 s, recover after an approximately 20°
  disturbance in under 4 s, follow a moving target, and recover after a 2 s
  target occlusion.
- Pages 11–13: staged levels 0–6, from startup/telemetry, wheel speed and
  attitude control through target detection, centering and real-world tests.
  The sheet lists 3,000 RPM in under 0.5 s with <2% speed error at Level 1;
  it labels the requirement TBC, so it remains a target to clarify, not an
  achieved acceptance value.
- Pages 14–15: proceed from hardware-free development and simulation through
  Model, SIL, PIL, and HIL validation. Keep model validity and real hardware
  evidence separate.
- Page 17: original course hardware/pinout baseline. The project now has a
  user-confirmed three-wheel setup; the old drawing is not authority for the
  present assembled Cube's exact routing.
- Pages 18–20: firmware phases, deliverables and semester sequence: telemetry,
  motor command/state, IMU/MAG control, camera, target detection, centering,
  and final integrated demonstration. Keep every stage on the Kanban.

## Open problems and next action

1. Determine the exact third-wheel current-threshold block from Cube/GS logs
   and reviewed controller/profile values; keep the interlock intact.
2. Quantify Z CAN telemetry reliability and fix its gaps without sacrificing
   stable X/Y updates. Keep target and measured plots independent.
3. Reconstruct a reviewed, credential-free ESP-IDF 6.1 runtime profile and
   verify a fresh firmware build. The active hardware profile and image are
   intentionally absent from the public snapshot; do not flash in this handoff.
4. Verify native Windows, Linux and macOS setup on actual machines before
   marking those platform rows complete.
5. Continue the professor's Model, SIL, PIL and HIL milestones from the Kanban.
   Preserve the current project's Wi-Fi/TCP runtime protocol and keep USB for
   flashing and read-only probes.

Use the Kanban for status categories and the chronological motor progress log
for detailed evidence. Avoid treating old entries in the long historical log
as current state if they conflict with the summary above; the entries preserve
what was believed/measured at their timestamps.
