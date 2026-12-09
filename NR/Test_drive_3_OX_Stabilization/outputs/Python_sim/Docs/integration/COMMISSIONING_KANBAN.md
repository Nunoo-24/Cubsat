# Project Kanban — snapshot 2026-12-06

## 2026-12-09 — reproducible +OX source/profile build

- [x] Added the reconstructed +OX board profile as tracked source at
  `Cube_Firmware/runtime/board_profile_cube_ox.hpp`; it contains no Wi-Fi
  credentials. Added the ESP-IDF configuration defaults at
  `Cube_Firmware/sdkconfig.ox.defaults`; credential-like fields are empty.
- [x] Rebuilt from those tracked profile/config inputs using ESP-IDF 6.1.1
  for ESP32-S3. Build passed and the app fits the factory partition:
  1,207,408 bytes of 0x280000. Image SHA-256:
  `28564f7d013f3dc00bb74c53978bcdc6fb9577046c2340770dacc8c171ac9659`.
  No tests or hardware flash were run in this build step.
- [x] Added `Docs/integration/OX_CURRENT_STATUS.md` with the profile values,
  evidence/assumption labels, current CAN/Z-feedback problems, build identity,
  and reproduction command.
- [ ] GitHub publication is prepared but not pushed. In this agent environment
  `gh auth status` reports the saved Nunoo-24 token invalid, and `gh repo view`
  could not reach the API. The configured `origin` is
  `Simons-3/cube-adcs-2026`, not the requested `Nunoo-24/Cubsat`; do not push
  this work to `origin`. Reauthenticate in the Codex environment, verify the
  requested repo, then publish to an explicit `Cubsat` remote/branch.

## 2026-12-09 — offline build/profile comparison

- [x] Confirmed an ESP-IDF build is available; a “missing board profile” does
  not prevent compilation. The progress copy has a built ESP32-S3 candidate
  and CMakeCache selecting
  `chat_outputs/ox-rpm-candidate/board_profile.hpp`.
- [x] Compared the progress profile against the earlier all-axis manual-RPM
  reconstruction profile from the source snapshot. Their hardware, sensor,
  CAN, wheel-map, and direct-RPM configuration lines are identical; the
  progress profile adds the stabilization controller/output settings. The
  manual profile SHA is `b0edafce19453a7e9938e1517a44c635d840aa33cf133563751a660f4e56bd23`;
  progress profile SHA is `9acf9ab8d9129f43cd4b63e8c11bd9ed600404f0ba07acb49de1110d8d311677`.
  This comparison is against the reconstructed manual profile, not the exact
  profile that produced the saved installed manual binary.
- [x] Confirmed the source snapshot contains no matching ELF/map/CMakeCache
  for the saved manual app hash `bccd4bf4…`; the available ELF/build folders
  produce different application hashes. This missing build provenance makes
  exact reproduction harder, but does not prevent building another image.
- [ ] Continue diagnosing the candidate/reference behavior difference. Current
  transport-source diff adds diagnostic register reads and sets BRS off for
  diagnostic queries; the BRS-off candidate was already tested and still got
  no replies. The exact cause remains unproven. Compare runtime init/query
  behavior and, where possible, effective controller registers before another
  energized trial.

## 2026-12-09 — latest manual-reference feedback capture

- [x] Analyzed the operator's 60.013 s read-only capture
  `chat_outputs/ox-rpm-candidate/manual-feedback-latest.jsonl` (SHA-256
  `eb3471b3e2a5514136c0ee54f50025cdb7fbf999a5f1a833e9e6cab15eb934a4`).
  The running image advertises manual `SET_WHEEL_RPM` and `STOP_WHEELS` with
  ±3,000 RPM, but does not advertise `STABILIZATION_COMMAND` or
  `GET_STABILIZATION_STATUS`; this is the manual-reference image, not the
  +OX candidate.
- [x] X/Y feedback remains strong: 575/575 valid speed frames each; query
  totals are X 551 replies / 562 sent and Y 570 / 570. Z is substantially
  weaker than the prior reference capture: 28/575 valid speed frames, only 6
  accepted replies from 115 sent, with 109 timeouts. Its last valid sample
  occurred at 59.20 s, but the low total means Z was intermittent throughout.
- [ ] Restore and explain reliable Z polling, and compare the working
  reference image with the reconstructed +OX candidate's effective bus
  configuration. The new capture is read-only and does not demonstrate motor
  actuation or stabilization. The reference image lacks +OX endpoints; the
  candidate endpoints exist in source/build artifacts but its CAN queries
  previously produced no replies and its first live output faulted.

## 2026-12-09 — manual-reference comparison and USB visibility

- [x] Compared the saved read-only 60 s reference-image capture with both
  stabilization-candidate captures. The pre-station manual reference produced
  576/576 valid X samples and 576/576 valid Y samples; Z produced 62/576
  valid samples (10.8%). X accepted 548/561 queries, Y accepted 571/571, and
  Z accepted 13/155. The Z path is weak, but the X/Y result proves the Cube's
  motor network and read path can return live feedback on the reference image.
- [x] Confirmed the progress candidate with normal query BRS and the BRS-off
  diagnostic candidate both produced 0/90 valid samples on each wheel, with
  all three buses reaching TX error-passive / TX FIFO error and zero accepted
  replies. Disabling BRS on read-only queries alone did not restore feedback.
- [ ] Diagnose the image/configuration regression between the manual reference
  and progress candidate before another stabilization attempt. Compare the
  built-in CAN bit-timing registers, SPI device registration/CS mapping,
  initialization order, and query frame bytes against the exact reference
  source/build if available. The reconstructed 40 MHz, 1/5 Mbit/s, three-bus
  profile is still not proven to match the reference image.
- [ ] Restore sustained read-only feedback on all three buses; track X/Y and Z
  separately and do not treat the 60 s capture duration as 60 s of valid
  samples. Do not send actuator commands until the user confirms all wheels
  physically stopped before the next energized trial.
- [x] User supplied Windows `usbipd list` and WSL `/dev/ttyACM0` output showing
  BUSID 1-1 attached and the device node present in their WSL shell. This
  agent's command environment currently does not expose `/dev/ttyACM0`, so no
  new probe was run from this session. Keep those two visibility states
  distinct; retry a read-only probe once the device is exposed to the tool.
- [x] Updated the interpretation of sensor sampling: the prior 60 s candidate
  capture observed about 200.1 IMU, 77.0 magnetometer, and 9.9 battery samples
  per second, with heavy overruns against the configured 1 ms observer loop.
  Motor sampling was invalid throughout that candidate capture. The reference
  image's 576 valid X/Y frames in 60.16 s demonstrate ongoing feedback during
  the reference capture, while Z remains intermittent.

## 2026-12-09 status check

- [x] USB serial became visible again. A fresh read-only probe reported all
  three MCP2518FD buses ready (`bus_ready_mask=7`), motor poller ready, ICD 0.7,
  and the expected ±3,000 RPM and stabilization capabilities. Battery was
  24.60 V (`motion_safe=true`); Cube was in STANDBY.
- [x] Captured 60.068 s of read-only telemetry at
  `chat_outputs/ox-rpm-candidate/motor-feedback-read-only-60s-2026-12-09.jsonl`
  (SHA-256 `f8706f59b28f9b0e0142bccda11e83372b5234c3deba77551c30eb8c98807884`).
  No motor commands were sent.
- [ ] Resolve the common CAN TX/no-ACK fault. Across all three buses the final
  poll snapshot reports 79 attempts, only 4 transmitted, 75 busy, 4 timeouts,
  zero replies, TX error count 128, TX error-passive status 16, TX FIFO status
  32, and zero RX errors. All 90 speed frames per wheel were invalid; speed
  telemetry stopped after about 11 s as the poller faulted. This is not a
  completed motor-feedback sampling window.
- [x] Reuse the operator-confirmed physical module settings already recorded
  in the baseline: all three JP1-JP2 clock selectors Right (40 MHz), and JP4
  transceiver selectors Right (ON).
- [x] Apply existing operator hardware confirmation: all three Click modules
  have JP1-JP2 Right (40 MHz) and JP4 Right (transceiver ON), as recorded in
  `PHYSICAL_HARDWARE_BASELINE.md`. Do not repeat this check as an open question.
- [ ] Resolve the remaining no-ACK cause by checking CANH/CANL continuity and
  polarity, controller supply, ground/reference, bus termination, and measured
  bit timing. The profile uses 40 MHz and 1/5 Mbit/s; the driver calculates
  75% sample points while current moteus guidance specifies 66.6%. Treat timing
  as a concrete candidate, not a proven root cause; use one changed variable
  per iteration.
- [ ] The sensor path is active but misses its requested 1 ms cadence: final
  diagnostics count 27,255 observer starts, 20,657 overruns, 30,985 skipped
  starts, 5,982 us maximum lateness, 11,652 IMU samples, and 4,487 magnetometer
  samples. Keep configured cadence distinct from measured successful samples.
- [x] Between the first and last sensor-status records (58.13 s), counter
  deltas correspond to approximately 200.1 IMU samples/s, 77.0 magnetometer
  samples/s, and 9.9 battery samples/s. These are observed rates for this
  window; the sensor observation loop itself still overruns heavily.

## Resume status — 2026-12-08 23:20 UTC

- [x] Read the active goal objective and checked the latest saved serial probe.
- [x] Restored the preserved app image `candidate-before-can-error-detail.bin`
  app-only at `0x20000`. esptool readback exactly matches SHA-256
  `37088d06f81b48eb99bad7e85ca89153e76bc0998b1d188bb5babe8695c5560a`;
  NVS and other partitions were not written.
- [x] Captured a new read-only probe at
  `chat_outputs/ox-rpm-candidate/post-resume-restore-readonly-2026-12-08.txt`.
  It reports STANDBY and battery 24.65 V (`motion_safe=true`), but capabilities
  are ICD 0.5 with no motor or stabilization commands. CAN init stage is
  `[4,0,0]` (`ControllerInitFailed` on bus 0), `bus_ready_mask=0`, poller not
  ready, and all 130 speed samples per wheel are invalid.
- [ ] Resolve the intermittent controller-init discrepancy. The same 37088
  app hash previously booted with ICD 0.7, CAN stages `[5,5,5]`, and ready mask
  7; the new exact app readback and boot image match, but runtime CAN init now
  fails. Do not send motor commands or launch a live trial until controller
  initialization is stable and read-only feedback returns.
- [x] Reconcile the earlier ICD 0.5 boot: it reported CAN stage 4 and therefore
  had motor capabilities gated off. The current 37088 app reports all three
  buses ready. The 61bc... image also booted with CAN stage 4; evidence does not
  show a build-profile mismatch. CAN initialization has varied between boots.

## Active +OX RPM implementation goal — 3,000 RPM revision, 2026-12-08

- [x] Align the progress-copy Cube capability, direct-RPM parser, motor-speed
  guard, stabilization clamp, and shared command schema to ±3,000 RPM. This
  matches the GS motor-panel capability limit. The accepted velocity torque
  ceiling remains 0.05 N·m.
- [x] Build the revised app candidate after adding wheel-specific RPM failure
  details and routing stabilization STOP through the shared RPM adapter.
  Size: 1,207,280 bytes; SHA-256
  `4db235e22c005969b7766db82f26fdfd5c1b74d31eeb614d10ed90cace1baa8c`.
  The build fits the app partition and `git diff --check` passes; tests were
  not run.
- [x] After operator confirmation that all wheels were physically stopped,
  capture fresh preflash evidence and flash only the factory app at `0x20000`.
  esptool verified the written image hash and reset the Cube. NVS, OTA data,
  bootloader, and partition table were not written.
- [x] Postflash probe confirms fresh boot, stabilization commands present, and
  live wheel capability `[-3000, 3000]` RPM. The GS manual RPM capability
  predicate accepts this range; command preflight still needs fresh wheel
  feedback.
- [x] Add per-wheel validation/lock/busy/CAN send failure detail to the Cube
  stabilization fault status and `OX_PID` log. Preserve the first send cause
  across the best-effort stop attempt. Route stabilization STOP through the
  shared RPM adapter's explicit mode-0 operation rather than the legacy torque
  adapter.
- [ ] Confirm stop feedback physically during a run. The shared STOP call
  currently reports whether mode-0 frames were sent; that alone does not prove
  all wheels reached zero speed. Postflash telemetry still has no fresh wheel
  replies (0/90 per wheel).
- [ ] Once safe stop confirmation and a successful bounded run are established,
  capture the one-minute characterization, analyze its trace, and iterate
  toward 45° initial error, ≤1° attitude error, ≤2°/min rate, 2 s dwell by 4 s.

## Latest live trial and diagnostic revision — 2026-12-08

- [x] The ±3,000 RPM candidate above was flashed app-only at `0x20000` after
  the operator confirmed the wheels were stopped. esptool verified the image
  hash and reset the Cube. The postflash probe confirmed the factory app booted
  and advertises `[-3000, 3000]`; battery was 24.73 V and `motion_safe=true`.
  NVS, OTA data, bootloader, and partition table were not written.
- [x] Ran a supervised characterization attempt with that image. START was
  accepted, but the control loop faulted after about 0.25 s on the first wheel
  output: `wheel=1 CAN_TX_FIFO_FULL`. The shared STOP also failed to transmit;
  STOP_WHEELS was rejected. This is not a one-minute characterization and no
  attitude-stabilization result is claimed.
- [x] The trace shows all three MCP2518FD buses initialized, then reached
  `TEC=128`, TX error-passive (`bus_error_status=16`), TX error flag
  (`tx_fifo_status=32`), zero accepted motor replies, and no RX errors.
  Before START, each bus had 19 query attempts, only 4 sent, 15 busy returns,
  and 4 timeouts. This identifies CAN transmit/acknowledgement failure as the
  immediate actuator-path issue; the evidence does not establish a motor
  defect or isolate bitrate, wiring/termination, transceiver, or node routing.
- [x] Preserve the original actuator fault detail when a subsequent STOP
  fails. The candidate builds at 1,207,408 bytes, SHA-256
  `37088d06f81b48eb99bad7e85ca89153e76bc0998b1d188bb5babe8695c5560a`.
  It is now the installed app; esptool verified the app-only write.
- [x] Get a new physical stopped-state confirmation after this failed STOP;
  the operator reconfirmed all wheels are physically stopped.
- [ ] Diagnose CAN TX error / no-ACK cause before repeating +OX.

## Follow-up CAN comparison — 2026-12-08 22:42 UTC

- [x] Compared the progress copy's MCP251XFD timing algorithm and `mcp_bus.cpp`
  with the working three-motor snapshot: both files are byte-for-byte identical.
  The reconstructed and candidate profiles retain the same 40 MHz oscillator,
  1 Mbit/s nominal / 5 Mbit/s data rates, and three-bus routing.
- [x] Calculated current driver sample points: 75% nominal and 75% data (40 and
  8 time quanta respectively). Moteus integration guidance specifies 66.6%,
  but this difference alone does not explain the regression because the same
  driver/profile settings were present in the previously working snapshot. Do
  not change timing speculatively.
- [x] Fresh read-only probe and app-only diagnostic deployment completed.
  The probe repeated the no-reply/TX error-passive pattern. A follow-up build
  that attempted to expose CiBDIAG0/1 entered a software-reset loop; it was
  immediately replaced with the preserved 1,207,408-byte candidate above.
  NVS and non-app flash regions were preserved in both writes.
- [x] Confirmed the restored candidate boots, advertises stabilization and
  `[-3000, 3000]` RPM, reports STANDBY and 24.61 V / `motion_safe=true`, and
  continues to report zero motor replies and TX error-passive on all buses.
- [ ] Diagnose why the CiBDIAG0/1-read variant resets before trying another
  telemetry change. The failed image is preserved as
  `chat_outputs/ox-rpm-candidate/can-diagnostic-reset-loop-2026-12-08.bin`
  (SHA-256 `7ad9338387aff8fb1bde912e0241ca4796e37571e72cee34c3ba1382045771b3`).
- [ ] Continue isolating the no-ACK condition using direct CAN electrical /
  transceiver checks or a CAN-FD capture, and verify installed controller
  timing/routing against the physical board before another energized trial.

Preflash, postflash, and run evidence is preserved in owner-only files under
`chat_outputs/ox-rpm-candidate/`, including
`ox-characterization-2026-12-08-run02.jsonl`. The one-minute characterization
and final four-second acceptance have not passed.

## Prior +OX state before the 3,000 RPM revision — 2026-12-08 21:40 UTC

- [x] Add Cube-local +OX RPM PID, preset selection/editing, GS START/STOP and
  state endpoints, coordinated XYZ references, local trace, and explicit
  zero-RPM reference vs STOP behavior in the isolated snapshot copy.
- [x] Improve TMTC rejection reporting: a rejected START now also returns the
  Cube controller's `STABILIZATION_STATUS` detail, alongside ACK/rejection.
- [x] Build and app-only flash at `0x20000`; esptool verified the write.
  Candidate SHA-256:
  `c56b9288d7c5b0ffda534d502f0f707e20a5dba62fafc0b2c341c0145ae7335c`.
  NVS, bootloader, partition table, and OTA data were not written.
- [x] Capture fresh preflash telemetry: battery 24.79 V and motion-safe;
  IMU/magnetometer and all three CAN controllers initialize. Wheel feedback
  remains 0/90 valid per wheel with no accepted replies.
- [x] Commissioning logger loaded the existing saved alignment, sent
  `APPLY_SENSOR_CALIBRATION`, waited for fresh attitude, then sent +X-to-+OX
  START with `BALANCED`. START was accepted and Cube reported RUNNING.
- [ ] Diagnose the first control tick: after about 0.23 s Cube reported
  `Coordinated RPM write failed; all-wheel stop requested`, then FAULT. The
  requested stop was not confirmed by the stabilization output path; the
  logger's STOP_WHEELS fallback was rejected. The RPM output adapter makes a
  best-effort all-wheel mode-0 write on a partial/failed vector, but current
  telemetry cannot confirm wheel state. No one-minute characterization was
  completed and no four-second performance claim is made.
- [ ] Preserve this FAULT as a stop condition. Before another energized trial,
  determine the exact per-wheel CAN send result and bring all-wheel STOP onto
  the same RPM motor-output path. Do not retry until physical stop is confirmed.

Run evidence is in the owner-only file
`chat_outputs/ox-rpm-candidate/ox-characterization-2026-12-08.jsonl`; preflash
read-only evidence is in `chat_outputs/ox-rpm-candidate/preflash-readonly-2026-12-08.txt`.
The one-minute characterization remains pending.

## Earlier +OX state — 2026-12-08 21:11 UTC

- [x] Add the Cube-local +OX RPM controller, named preset commands, GS preset
  controls, stabilization START/STOP and status endpoints, and local tick
  diagnostics in the isolated progress copy. The latest candidate exposes
  `STABILIZATION_COMMAND` and `GET_STABILIZATION_STATUS`.
- [x] Build and flash the latest app-only image at `0x20000`; esptool verified
  the written app hash. Current image is
  `chat_outputs/ox-rpm-candidate/build/cube_adcs.bin`, SHA-256
  `289cc4e41aa6311e13f485763243f627120147121bbe072784d83491ed43c4f9`.
  Bootloader, partition table, OTA data and NVS were not flashed.
- [x] Compare the progress copy’s manual motor path to the snapshot. The
  low-level RPM-to-output-turn conversion, MCP bus driver, and motor poller
  sources are byte-identical. The profile's SPI/CAN route and rates match the
  saved profile input. Integration changes add a coordinated three-wheel RPM
  writer; the shared manual RPM adapter changes only for the user-approved
  6,000 RPM ceiling and the distinct zero-RPM velocity reference.
- [x] The latest read-only USB probe confirms monotonic boot, battery
  `24.76 V`, `motion_safe=true`, `critical_shutdown=false`, all three CAN buses
  initialized, and stabilization state `IDLE`. No motor command was sent.
- [ ] Resolve the discrepancy with the earlier working-snapshot probe, which
  showed 26 valid speed samples per wheel and 9/9 controller replies per bus.
  The current app reports 0/85 valid samples per wheel, zero accepted query
  replies, and no motor diagnostics. This is not evidence that the motors are
  defective, and the source comparison has not found a changed CAN poll/driver
  path. Keep the known CAN settings fixed while isolating the image/runtime
  difference; do not change hardware limits to mask missing telemetry.
- [ ] Verify a START request reaches the Cube controller and that STOP/status
  endpoints report the actual state. The earlier attempts were rejected and
  never entered the control loop. Do not claim a stabilization run until START
  is accepted and Cube-side tick telemetry confirms control is active.
- [ ] Once a supervised run can proceed, capture the one-minute
  characterization and iterate toward the agreed four-second +OX criterion.

Current firmware is flashed and the command/status endpoints are present, but
the physical characterization has not run. The new probe sees the battery as
safe yet still receives no wheel feedback. The original snapshot's known-good
motor telemetry is the reference; current no-reply evidence is being treated
as an integration discrepancy, not as a motor failure.

## Earlier +OX implementation and deployment record

- [x] Implement the Cube-local attitude controller as a three-axis RPM PID.
  The Cube captures the calibrated +X attitude at START, targets +OX, uses the
  selected named preset, and computes all three wheel RPM targets locally.
- [x] Route the coherent RPM vector through the existing Cube velocity/CAN
  path. A zero RPM target remains a velocity request; explicit STOP remains a
  separate all-wheel mode-0 operation. Manual and stabilization ownership are
  mutually exclusive.
- [x] Add/retain disarmed-only named RPM PID preset editing and selection in
  the GS, with Cube-side active preset ownership and no GS control refresh.
- [x] Add Cube-side one-second `OX_PID` timestamped trace fields and the
  1-degree, 2-degree/minute, 2-second dwell status criterion.
- [x] Build the private ESP-IDF v6.1.1 candidate from this progress copy with
  the staged all-axis profile. Final app:
  `chat_outputs/ox-rpm-candidate/build/cube_adcs.bin`, 1,207,024 bytes,
  SHA-256 `10aba87d9c498b138c9799a8df319ad6d46c9a7be33c61efc3d20ce1da9e4ff0`.
  The profile applies 6,000 RPM and 0.05 N·m command ceilings. An initial
  flashed build did not expose START/STOP because its 5 s stop-confirm timeout
  exceeded the adapter's 1 s maximum; corrected the profile to 1 s, rebuilt,
  and reflashed.
- [x] Preserve the private full-flash rollback image and NVS slice. Full image
  SHA-256 `69a0ff3bfb2e590870557432486558317ee037363de6c22c565367d948b7cdad`;
  NVS slice SHA-256 `76e327043480d4366113932f03305898532fb51421fa658165c5614a7d1b14fc`.
  Staged files and candidate profile/config are owner-only mode 0600.
- [x] Build all native targets. The five focused runtime/TMTC/PID tests pass,
  and the full native CTest suite passes 84/84 after correcting the outdated
  RPM-bound test expectation. `git diff --check` passes.
- [x] Read-only preflash probe confirmed the attached device was a diagnostic
  image with no RPM command and no valid wheel samples. Elevated command access
  exposed `/dev/ttyACM0`; default sandbox access did not.
- [x] Flash the corrected candidate app-only at `0x20000`; esptool verified
  each write and reset. Current final app SHA-256 is
  `d85d5fff084e925acd70da1a6a97bbe3e32fa7cba2ea2d9f0b7257f995d529be`.
  NVS, bootloader, partition table, and OTA data were not flashed. The image
  advertises `STABILIZATION_COMMAND` and `GET_STABILIZATION_STATUS`.
- [x] Postflash probe and GET_PID_PRESETS verified the feature, `BALANCED`
  active gains `[0.08, 0.0, 0.06]`, and no corrupt preset records. The firmware
  seeded this default because pre-goal NVS had no PID record. The NVS partition
  was not flashed or erased; its post-boot hash differs as expected from the
  newly stored preset. Battery reported 24.82 V without critical shutdown; all
  three CAN buses initialized.
- [x] One +X-to-+OX START preflight was rejected (`NOT_ALLOWED_NOW`); Cube
  stayed IDLE. The rejection detail is generic, so its specific guard is
  unknown. No RPM target/STOP command or stabilization run occurred.
- [ ] Diagnose why the current Cube has 0/90 valid motor-speed samples on
  each wheel and no motor diagnostics (0 accepted replies in the captured
  polling sample). Do not begin the one-minute run until START can enter the
  controller with fresh required feedback. Detailed evidence is in
  `chat_outputs/ox-rpm-candidate/live-commissioning-2026-12-08.txt`.
  The Cube START gate now logs its rejection reason, but the latest command
  response remains generic NOT_ALLOWED_NOW and the relevant log was not
  returned in the TMTC capture.
- [ ] Once a supervised run can start, capture the one-minute characterization,
  analyze its Cube/GS telemetry, and iterate toward the agreed final criterion.
- [ ] Iterate one measured cause at a time toward the final 45-degree initial
  error criterion: attitude error <=1 degree and rate <=2 degrees/minute,
  held for 2 seconds and achieved by t0+4 seconds. Report estimator-based
  virtual-frame evidence as such; no independent truth sensor is available.

The corrected candidate is flashed and its feature is visible, but no
stabilization run has started. The physical motor-feedback path is currently
unusable in the probe (all three speed channels invalid, no diagnostics), and
Cube rejected START with a generic NOT_ALLOWED_NOW response. Do not erase NVS;
the staged app-only rollback evidence is preserved.

## Latest +OX commissioning action — 2026-12-08 11:35 UTC

- [x] Corrected the read-only Moteus config whitelist mismatch and flashed the
  diagnostic app to factory app offset `0x20000`; app readback hash verified.
- [x] Verified the preserved post-BALANCED NVS partition unchanged after the
  app-only flash. No motor command was sent.
- [ ] Get successful per-wheel moteus config reads; the corrected path still
  returns `NOT_ALLOWED_NOW`, so controller current/thermal settings remain
  unavailable.
- [ ] Build and flash the Cube-local +OX RPM START/STOP trial image from the
  existing firmware, then run supervised trials and iterate on measured
  attitude and motor feedback. This 11:35 record says the diagnostic app was
  flashed then; a later operator-pasted probe advertised manual RPM, and the
  current installed app must be rechecked before deployment.
- [ ] Compare results with the agreed 4 s +OX criterion and document each run.

## Current +OX evidence update — 2026-12-08 10:58 UTC

- Fresh read-only 8 MiB flash readback completed; private backup is owner-only
  mode 0600. The installed factory app at `0x20000` is identified by an exact
  1,198,720-byte match to the known manual-control app, SHA-256
  `bccd4bf4c4279d857a525e49c003c75755b93fac7f669b9b9c77d3287db0ff7c`.
  Full-flash and NVS digests remain in the private recovery sidecar.
- The Cube hard-reset into normal firmware; a follow-up read-only probe showed
  monotonic uptime and valid X/Y/Z speed telemetry throughout 130 samples.
  Z still had 4 timeouts and 1 reply error during 125 queries; the earlier
  60-second run remains disqualifying (198 Z timeouts, only 170/371 replies).
- Motor temperature remains 0 °C with a valid bit; capability reports are
  inconsistent. Current/thermal thresholds, sensor validity, physical stop,
  torque mode and axis mapping remain unresolved. Keep output gates closed.
- Stabilization source now has a fail-closed per-wheel diagnostic guard in
  preflight, every active tick and fault clear. Hardware thresholds remain
  deliberately unset; focused host tests use synthetic fixtures only. See
  `USB_MOTOR_CHECK_PROGRESS.md` and the implementation plan.
- The focused native stabilization and recovery-plant tests rebuilt and passed
  2/2; `git diff --check` passes. This is host-test evidence only.
- The full native CTest suite passed 83/83 in 75.61 s, including the focused
  stabilization/recovery cases. No physical control validation is implied.
- ESP-IDF v6.1.1 rebuild of the guarded current source succeeded. Private
  unflashed image:
  `chat_outputs/recovery/ox-stabilization-candidate/cube_adcs-guarded-fail-closed-20261208.bin`
  (1,212,016 bytes, SHA-256
  `af521f0f08b1378c198463a4fd99cdd48a54a991498bbbb1747b21ad5fba3b78`). Its
  reconstructed profile has empty stabilization/output settings. Deployment
  remains open; it is not the reviewed assembled-board profile.

## Live +OX preflight update — 2026-12-08 10:37 UTC

- A 60.233 s read-only USB Ground Station capture is saved at
  `chat_outputs/recovery/can-diagnostic/live-ox-preflight-2026-12-08.jsonl`
  (SHA-256
  `80443ff3d99e01ec73ce68f8ce1a57285c5df8faa73fbbbcb838c2a5d2c8a106`).
- X/Y controller polling was 570/570 successful each. Z was 170/371, with 198
  timeouts, 4 reply errors and 34 unmatched frames; exported Z feedback was
  valid in only 70.33% of samples and reached 490.884 ms age. The host serial
  receive stream itself had no sequence gaps. The specific CAN Z path remains
  a hardware blocker for +OX commissioning.
- All controllers were observed mode 0/fault 0 with near-zero current; battery
  reported 25.216 V with no warning. Motor temperature remains 0 °C while
  marked valid. The observation task reported 19,238 overruns and 30,397
  skipped periods over 57.5 s at a configured 1 ms cadence; this is not
  stabilization-task timing evidence.
- The Cube still advertises manual RPM only and did not report its application
  hash. No stabilization command, motor command, flash, or NVS write was sent.
  Keep stabilization output gates closed. See the detailed evidence and
  caveats in `USB_MOTOR_CHECK_PROGRESS.md`.

This is the single authoritative board for this snapshot. Read
[`../../HANDOFF.md`](../../HANDOFF.md) for architecture, setup, operation,
evidence, and the next-session procedure. The instructor objectives below are
from `4_-_Cube_Reaction_Wheels_STUDENTS_EN.pdf` in the course directory; that
PDF is not included in this repository.
For recurring failure modes and their source/log references, see the
[`development difficulties and recovery guide`](../DIFFICULTIES_AND_RECOVERY.md).

## Current motor-telemetry recovery — 2026-12-07

- Use the operator-confirmed baseline in
  [`PHYSICAL_HARDWARE_BASELINE.md`](PHYSICAL_HARDWARE_BASELINE.md): SPI GPIO
  7/8/9, three CAN buses 0/1/2, node 1 on each, 40 MHz clock, 1 Mbit/s
  nominal and 5 Mbit/s data timing. The MCP2518FD driver supports SPI mode 0
  or 3 with an 8 MHz software SCK ceiling. Do not treat the sensor-capture
  mode-3/100-kHz profile as proof of the motor profile's SPI mode.
- The operator reports all three Click modules have JP1-JP2 Right (40 MHz)
  and JP4 Right (transceiver ON). This agrees with the current profile and
  removes the most obvious selector mismatch; it does not verify physical CAN
  signaling or ACKs. [Manufacturer settings](https://www.mikroe.com/mcp2518fd-click).
- The operator checked all three modules: JP1-JP2 Right (40 MHz), JP4 Right
  (transceiver ON). Both mode-3 (60.114 s) and mode-0 (10.02 s) probes returned
  no valid X/Y/Z speeds or controller diagnostics. SPI mode 0 did not restore
  feedback.
- Iteration 3 changed only SPI mode 3 to mode 0 and added read-only MCP2518FD
  error/FIFO snapshots; GPIOs, 1-MHz SCK, 40-MHz clock, CAN rates, topology,
  node IDs, and actuator-disabled settings were held fixed. A fresh 8 MiB
  backup preceded the app-only write at `0x20000`. Exact app readback matched
  the image and exact NVS readback matched its preflash baseline.
- Latest counters are identical on the three buses: TEC 128, REC 0, TREC
  status `0x10` (TX error-passive), TX FIFO status `0x20` (transmission error),
  4 queries sent, 4 timeouts, 0 replies, 0 receive errors, and 0 overflow.
  The bus transmitter is failing; firmware telemetry does not establish the
  precise electrical or timing cause. Next, capture each CAN-FD bus
  electrically at 1 Mbit/s nominal / 5 Mbit/s data, checking frame edges,
  BRS/data phase, ACK slots and error frames. Hold the confirmed baseline fixed
  until the trace gives a specific cause.
- Ground Station is open on USB in explicit read-only mode. Every actuator
  path remains disabled, targets remain zero, and no movement/actuator command
  was sent. See `USB_MOTOR_CHECK_PROGRESS.md` and the private
  `chat_outputs/recovery/can-diagnostic/` folder for captures and hashes.
- **Reference-image comparison:** restored the saved pre-station app
  (`bccd4bf4…`, 1,198,720 bytes) app-only after a new verified full backup;
  app readback matched and NVS was unchanged. This app restores valid X/Y/Z
  replies. Over a 78-second read-only interval, X replied 886/889 times and Y
  890/890; Z replied 461/695 with 194 timeouts and 4 errors. All controller
  diagnostics were mode 0/fault 0 and latest feedback ages were below 250 ms.
  The Z plot still shows approximately one-second gaps, so it fails the
  500-ms freshness criterion. The known-good image proves the buses can
  communicate; focus the next diagnosis on the Z-specific module, route,
  wiring, termination, or node assignment. Keep Ground Station read-only and
  targets at zero; no actuator command was sent.
- Moteus controller mode 0 means stopped; mode 10 means position control.
  Mode 10 is only being observed as telemetry in this recovery. The success
  condition remains fresh mode 0/fault 0 and near-zero measured speed on all
  three axes.

## +Ox stabilization continuation — 2026-12-07

- Reuse the snapshot's existing Cube-local path:
  `StabilizationRuntime` → `LocalAttitudeStabilizer` →
  `MoteusStabilizationOutput`. Do not create a second controller or replace
  the manual one-wheel RPM mode. Ground Station remains a START/STOP/status
  client; the Cube owns the feedback calculation and motor output.
- Source implementation and recovery-transition logic are present in this
  snapshot. The physical torque adapter stays unavailable unless the board
  profile verifies mapping, limits, feedback and all-wheel stop behavior.
- Stabilization stop confirmation now also requires per-wheel mode 0, fault 0,
  and near-zero measured speed through a configured dwell. Its query transaction
  serializes against the shared MotorPoller. Native output tests pass; the board
  profile still leaves stabilization disabled, and physical speed/coast-down
  limits and stop-frame behavior remain to be verified.
- Native build and CTest now pass 83/83. In the ideal compiled plant, existing
  `BALANCED` reaches its hold state in 7.31 s including dwell and misses the
  accepted 4-second project criterion. A separate `MODEL_4S` test-only tuning
  candidate reaches it in 3.63 s but hits the full 0.05 N m torque ceiling.
  Exploratory ±25% inertia and 10–20 ms actuator-lag cases take 4.09–4.51 s;
  a small gain search bottoms out at 4.19 s in the combined slow-plant case.
  The anisotropic three-axis coupling fixture reaches 3.87 s with wheel-spin
  gyroscopic coupling enabled in the synthetic model. These bounds are
  hypothetical, so this is model evidence only; `MODEL_4S` is not installed or
  selected as the physical PID preset. Simulation assumptions and results are in
  [`OX_STABILIZATION_IMPLEMENTATION_PLAN.md`](../firmware/OX_STABILIZATION_IMPLEMENTATION_PLAN.md).
- 2026-12-08 regression update: stop-dwell tests now inject above-band speed
  independently on each of X, Y, and Z and require each wheel's own fresh
  samples to span dwell. Focused output test passed 1/1 and full native CTest
  passed 83/83. This is synthetic host evidence only; no physical stop,
  feedback scale, or CAN behavior is accepted by it. The matching
  `2ff8a32c…` ESP-IDF image remains an unflashed build artifact with output
  verification gates closed.
- Additional 2026-12-08 regression coverage confirms stale-only X, Y, and Z
  feedback each invalidate the combined transport sample, and a fault bit on
  any one wheel makes the active stabilizer request all-wheel stop. Full
  native CTest passes 83/83. This does not close the live Z feedback or stop
  confirmation commissioning gate.
- The coupled plant now includes each rotor's body-rate contribution in its
  absolute axial spin momentum for the wheel gyroscopic term (still an
  orthogonal-axis, axial-inertia synthetic fixture). The compiled plant test
  passes; the 294-point candidate search still has no four-second pass across
  its tested nominal and disturbance cases (best worst case 4.10 s). No gains
  are promoted to hardware from this model-only result.
- A deterministic 64-corner synthetic sweep independently varied X/Y/Z body
  and wheel inertia by ±25%, with 20 ms lag, coupled dynamics, and the 300 ms
  three-axis pulse. All cases held eventually; 6/64 met 4 s, and the worst
  case was 4.25 s. Per-wheel peak rate is now max(abs(X), abs(Y), abs(Z)) to
  match the individual-wheel speed guard; earlier vector-norm figures are
  superseded. This illustrates tuning sensitivity only; it is not a measured
  parameter envelope.
- Expanded the simulation-only grid to 336 gain/rate combinations across the
  same corners. 165 completed within simulated limits, none met 4 s across all
  64 cases. Best complete point was Kp 1.00, Kd 0.25, 45 deg/s at 4.010 s
  worst case. This is not a global optimum or hardware tuning decision. Full
  native CTest passed 83/83 after the metric correction and expanded search.
- The persisted attitude mapping is PD-only (`Ki` must be zero). A 30 s
  synthetic sustained-bias run found 0.0964° final error at 0.001 N m bias;
  larger tested biases (0.005–0.020 N m per X scale, with fixed Y/Z ratios)
  reached the modeled 40 rad/s per-wheel guard and ended outside hold. These
  are not measured Cube disturbance levels and do not justify adding integral
  trim; wheel momentum saturation would need its own measured treatment.
- An explicit synthetic disturbance pulse `(0.002, -0.0015, 0.001)` N m from
  1.0–1.15 s was added to the coupled plant, including wheel-spin gyroscopic
  reaction. That case reached model hold at 3.87 s, under the 0.05 N m command
  ceiling and 40 rad/s wheel guard. The pulse is not measured hardware data.
- A 10-case synthetic pulse sweep (0/0.5/1/2/4×, 150/300 ms) stabilized by
  4.36 s in every case; seven cases met 4 s. The 1×/300 ms and larger 4× cases
  miss the criterion. This supports further parameter identification/tuning, not a
  hardware PID selection.
- A 294-point minimax simulation search including the nominal 45° step selected
  Kp=1.00, Ki=0, Kd=0.25, 75°/s as the best tested grid point. It still misses
  the nominal case at 4.06 s and has a 4.10 s worst case (4×/300 ms pulse); it
  is not a hardware preset. None of the 294 tested combinations passes all
  modeled cases. The search and caveats are in the stabilization plan.
- Added synthetic 10 ms estimator age and 7–10 ms task jitter. At lower
  injected noise the candidate reaches hold in 3.665 s; at higher injected
  noise it remains RUNNING rather than falsely reporting `STABILIZED`. A
  30 ms stale attitude sample triggers fail-closed handling against the
  configured 20 ms freshness limit. Noise values are not measured Cube data.
- A synthetic 2° sensor cross-axis bias also produced estimator `STABILIZED`
  while true +X pointing error remained 2°. Physical acceptance must use the
  independent attitude reference described in the commissioning plan.
- Injected X-, Y-, and Z-controller fault bits separately; each test caused
  STOP and a latched core FAULT. This verifies software propagation only, not
  physical fault reporting or all-wheel stop delivery.
- The transport feedback bank test refreshed X/Y but kept Z stale; combined
  feedback became invalid until Z refreshed. This is software aggregation
  evidence only; installed motor-to-axis identity still requires hardware
  verification.
- Stabilization polling now runs in a dedicated Cube-owned 100 Hz FreeRTOS
  task (priority 4), separate from TCP/USB network tasks (priority 3). The
  updated ESP32-S3 build succeeds and is saved as an unflashed persistent
  artifact with SHA-256
  `2ff8a32cd96f3bfd41e6c4eb3eb018d2c887ca85597bd69c59921cbb4a09f0c3`; it
  includes starts and clock-fault fields in the serial timing report, plus
  near-zero-speed stop dwell serialized with MotorPoller. Task timing and stop
  coast-down have not been measured on the assembled Cube.
- Ground Station no longer calculates a duplicate target quaternion/attitude
  error or waits for host attitude telemetry before START. It sends face,
  origin, preset and intent; Cube firmware captures fresh local attitude and
  calculates its target. Display-free START/preview tests pass.
- The current execution environment has no `/dev/ttyACM0` or
  `/dev/ttyUSB0`. Hardware status, flash, and motor-output behavior cannot be
  rechecked in this continuation. No physical command was sent.

## DONE — implemented or demonstrated

- [x] Portable C++17 core, ESP32-S3 application/runtime structure, TMTC
      protocol, host bridge, simulator, Ground Station, and tests are present.
- [x] Ground Station communicates with the project's Cube firmware through
      Wi-Fi/TCP TMTC; USB is retained for flashing/read-only probes.
- [x] Target and measured RPM are separate, with plots for Wheel X/Y/Z.
- [x] Manual signed-RPM interface exists. Firmware arbitrates one nonzero
      wheel at a time and uses a host lease plus controller watchdog.
- [x] Battery warning at 3.8 V/cell-equivalent pack average and critical
      inhibit at 3.5 V/cell-equivalent pack average. Critical state keeps the
      ESP awake and recoverable; no deep/light sleep or low-battery reboot.
- [x] Operator observed physical motion from each of X, Y, Z in manual checks.
      This does not mean every planned timed test completed successfully.
- [x] WSL host verification: native CMake build and CTest passed 82/82 on the
      recorded run. GUI and Wi-Fi/TCP endpoint were observed in WSL.
- [x] Published **3 axis motor manual control - 6.12.26** on branch and tag
      `snapshot/3-axis-motor-manual-control-2026-12-06` /
      `3-axis-motor-manual-control-2026-12-06`; the GitHub Release uses the
      requested display name.
- [x] Independently cloned the published tag in WSL, installed requirements in
      a new `.venv`, passed 541 Python tests (88 skipped), and passed 82/82
      native CTest tests.
- [x] Added cross-platform setup and Cube connection instructions for WSL,
      Windows, Linux and macOS. WSL clone/dependency/test steps were exercised;
      the other operating systems remain documented, not tested.
- [x] Added an evidence-linked development difficulties and recovery guide so
      future agents can find prior causes, fixes, and unresolved questions.

## NEXT — proceed in this order

1. **Continue the PC-hosted hotspot check.** Windows Mobile Hotspot is enabled
   on 2.4 GHz at `192.168.137.1/24`; upstream Wi-Fi stayed connected (TCP/443
   succeeded; HTTPS returned 200). Serial is accessible on Windows COM7. The
   Before the flash the Cube reported `192.168.4.1` in its own AP mode, with no
   hotspot lease or Windows TCP/5000 listener. After user
   authorization, the station candidate was flashed app-only at `0x20000`;
   NVS was not written. Windows then found the Cube at `192.168.137.108` and
   TCP/5000 succeeded. A later Cube status query confirmed station link state 3
   and the same DHCP address. WSL requires the existing relay at
   `127.0.0.1:15000`; one Ground Station is connected through it in read-only mode. The detailed
   result is in the [PC-hotspot procedure](PC_HOTSPOT_CUBE_STA.md).
   Current ignored `Cube_Firmware/sdkconfig` has empty station credential
   fields. A gated read-only 8 MiB backup is complete in ignored `chat_outputs/recovery/backups/`;
   its full-flash and NVS hashes are in a mode-restricted sidecar, and the
   factory-app rollback slice was verified against the dump. The supplied
   profile is a reconstruction with unresolved hardware assumptions, not a
   verified match for the assembled Cube. A station-mode candidate was built
   privately with only its AP/station profile setting changed and station
   credentials matched locally to the Windows hotspot. It fits the factory app
   partition and its partition table matches the backup. It is now installed;
   the original profile remains absent. Review the profile assumptions and
   recover motor telemetry before any motor command or check.
   See `PC_HOTSPOT_CUBE_STA.md` and the private candidate manifest.
2. **Resolve the third-wheel current-threshold block.** Retrieve the exact GS
   rejection and Cube diagnostics associated with the operator report. Compare
   those with the active local profile and controller readback. Do not remove
   or raise the threshold without measured evidence and explicit review.
3. **Restore all three axes' read-only feedback.** The installed mode-3
   diagnostic ran for 60.114 s and produced 0/577 valid speed samples on X/Y/Z
   and no controller diagnostic frames. Each four-entry TX FIFO filled after
   four queries; no receive errors or replies arrived. Candidate iteration 3
   changes SPI mode to 0 and adds read-only MCP2518FD error/FIFO status while
   holding the operator-confirmed GPIO, CAN topology, node IDs, clock and CAN
   rates constant. Native tests and ESP-IDF build pass, but the image is not
   flashed. First obtain a fresh full-flash backup and app/NVS hashes. The
   current execution cannot see `/dev/ttyACM0`, and Windows USB enumeration
   fails through WSL interop. Preserve the no-motion/read-only requirement and
   earlier STOP UNCONFIRMED hold.
4. **Keep the hardware build reproducible without secrets.** Use the
   operator-confirmed CAN baseline recorded above; keep Wi-Fi credentials out
   of Git and preserve Cube NVS. ESP-IDF 6.1.1 is available in the
   ignored local toolchain. A private reconstructed all-axis profile and
   command-capable manual-RPM image have been built from the live capability
   and board-profile records; the original profile remains absent. Its SPI,
   scale, acceleration and stop values are documented as reconstructed
   assumptions. The image is preserved under `chat_outputs` and the durable
   `Cube_ADCS_Persistent/All_Axis_Profile_Reconstruction_2026-12-07/` folder.
   The station image is installed for network testing. Its unresolved
   reconstructed assumptions coincide with missing motor telemetry after
   boot; do not use it for motor checks. The snapshot contains Cube-local
   stabilization source, but the currently selected profile/image has not
   passed the hardware gates or demonstrated +Ox operation. Do not equate
   source presence or a model test with an active hardware controller.
5. **Verify native Windows, Linux and macOS setup.** Follow README and
   `Docs/SETUP_ALL_PLATFORMS.md`; record results only after actual runs on
   those platforms, including Tk GUI and USB discovery where hardware permits.
6. **Continue the professor's staged validation.** Advance Model → SIL → PIL →
   HIL, keeping hardware data separate from simulator results. Prepare the +OX
   stabilization test only after the motor, sensor alignment, and stop behavior
   are measured and accepted.

## BLOCKED — needs evidence or environment

- The exact cause and axis of the reported third-wheel current-threshold block
  are not established in the latest summarized evidence.
- Z's historical CAN timeout/error counts are materially higher than X/Y;
  root cause is not confirmed.
- A fresh ESP-IDF 6.1.x build of the exact active Cube profile was unavailable
  in the final WSL shell, which exposed ESP-IDF 5.3.5-dirty. The working local
  board profile includes a private Wi-Fi AP credential and is ignored; the
  published source must not expose it.
- The final runtime state could not be checked during cleanup: no live GS or
  Cube USB device was visible in the agent session. Reconnect and verify before
  any hardware operation.
- Windows, native Linux and macOS whole-project setup/USB instructions are
  documented, but only WSL was exercised in this snapshot pass.

## FUTURE — preserve the course goal and useful ideas

### Professor's required outcomes (source pages 3, 10–20)

- [ ] **Level 0:** reliable startup, build, and telemetry.
- [ ] **Level 1:** reach 3,000 RPM in under 0.5 s with <2% speed error. The
      instructor labels this target TBC; clarify the acceptance test and
      controller configuration before claiming it.
- [ ] **Level 2:** attitude error <2° and drift <2°/min.
- [ ] **Level 3:** a 45° step settles within ±1°.
- [ ] **Level 4:** detect the target in >98% of frames at >=15 fps.
- [ ] **Level 5:** point at the target from 30° in under 6 s.
- [ ] **Level 6 / final demo:** hold within ±2° for 60 s, recover from an
      approximately 20° disturbance in under 4 s, follow a moving target, and
      recover after a 2 s occlusion.
- [ ] Validate from model to SIL, PIL, and HIL, recording model assumptions and
      hardware evidence separately. The professor's page 17 pinout is an
      original course proposal; verify it against the assembled three-wheel
      Cube before use.

### Engineering follow-ups

- [ ] Implement and tune PID/attitude control only after measured motor and
      attitude loops are accepted; the Control UI should retain independent
      targets, measurements, and gains.
- [ ] Prepare the +OX stabilization test plan, then execute only after its
      sensor-to-body alignment, stop behavior, and control limits are verified.
- [ ] Improve camera refresh/latency while preserving gyro quality and stable
      motor feedback; test sampling/publishing frequencies and bandwidth rather
      than assuming faster polling is better.
- [ ] Calibrate battery pack-voltage sensing at multiple measured voltages;
      retain the fact that per-cell values are pack averages.
- [ ] Verify buzzer wiring and SOS audibility across assembled board revisions.
- [ ] Consider a versioned/binary telemetry transport only if measured NDJSON
      bandwidth/latency is limiting; retain backward compatibility and record
      protocol tradeoffs.
- [ ] Extend the simulator with hardware-derived wheel dynamics and fault/
      telemetry dropouts, while clearly labeling simulated readings.

## Limits and facts that must not be conflated

- ±3,000 RPM is the project firmware/request range, not a verified independent
  moteus hardware clamp.
- 12 V motor-phase limit, 5 A basis, 2.5 A tripwire, and 0.05 N·m velocity
  torque value were guesses, not validated motor ratings/factory settings.
- Do not add a sleep or intentional reboot at critical battery. Keep the Cube
  awake, telemetry-capable, and recoverable.
- A command ACK confirms command handling, not motor motion or physical stop.
- The colleague's Wi-Fi demo and this project's TMTC firmware are different
  software/protocol paths; evidence from one is not automatically proof about
  the other.
