# USB motor check progress

## Corrected diagnostic app flash and read-only config result — 2026-12-08 11:35 UTC

- The Cube now runs a corrected **read-only diagnostic app**, flashed only to
  factory app offset `0x20000`. App verification passed for the exact
  1,212,448-byte image (`ccc49fa04e07c9961f7bc4c52fd2fb0dda61d2e88ec9e0f8b37d042169cf1653`).
  The preserved 24,576-byte NVS partition at `0x9000` also verified byte-for-
  byte against the post-BALANCED backup. No NVS erase/write occurred.
- This diagnostic profile keeps RPM control, motor check, pulse and
  stabilization outputs disabled. It does not provide the +OX controller or
  restore the Ground Station manual RPM controls. No motor command was sent.
- The first 48 read-only config attempts exposed a source mismatch: the TMTC
  parameter parser accepted the expanded current/temperature whitelist, but
  the lower-level CAN diagnostic encoder allowed only the original eight
  parameters. Those denied calls reset the polling state. The lower-level
  allowlist was expanded to match and the focused `control.motor_transport`
  test passed; the firmware was rebuilt, flashed app-only, and verified.
- After that correction, a single `servo.max_current_A` read still received
  `ACK accepted=false` / `NOT_ALLOWED_NOW`; no config value was returned.
  Thus controller config values are not yet available from this path. The
  failed read does not prove a hardware fault; the exact rejection point is
  unresolved. The recent zero-valid-speed probe likewise followed diagnostic
  requests that reset the poller, so it is not being treated as new standalone
  evidence of hardware failure.
- Private image, profile and raw request evidence are under
  `chat_outputs/recovery/moteus-config-readonly/` with owner-only permissions.
  The current app hash and NVS digest are kept in the private manifest.
- Next: restore the commissioning app path with Cube-local +OX START/STOP,
  using the saved BALANCED preset and user-approved command ceilings; retain
  the firmware’s runtime freshness/fault/stop checks. Then run the requested
  supervised +OX trial and iterate against Cube telemetry. The current
  diagnostic app is an intermediate read-only build, not the stabilization
  trial image.

## Fresh flash identity and post-readback probe — 2026-12-08 10:58 UTC

- A fresh read-only 8 MiB flash capture completed at 10:55 UTC using esptool
  4.14.0, ESP32-S3, `/dev/ttyACM0`, `read_flash 0x0 0x800000`. The Cube was
  hard-reset after readback and returned to its normal application. No flash
  or NVS write and no motor command occurred. Private artifact:
  `chat_outputs/recovery/backups/cube-full-flash-20261208-104333.bin`, exactly
  8,388,608 bytes, mode 0600. Its full-flash SHA-256 and partition digests are
  kept in the owner-only sidecar beside the artifact; do not copy NVS or the
  full-flash digest into public project files.
- The factory application partition begins at `0x20000`. Its first
  1,198,720 bytes match byte-for-byte the saved pre-station/manual-control app
  (`bccd4bf4c4279d857a525e49c003c75755b93fac7f669b9b9c77d3287db0ff7c`). The
  ESP image checksum and validation hash pass. This identifies the installed
  application as the known manual-control image; the full padded 0x280000
  partition hash differs because the partition includes trailing bytes beyond
  the image. Boot logs independently show the factory image at `0x20000`.
- The fresh NVS slice is preserved in the full backup. Its digest differs from
  the 2026-12-07 post-restore NVS snapshots; this read-only operation did not
  write NVS. Treat the new complete backup as the current rollback baseline
  and preserve this captured NVS exactly. Do not substitute an older NVS
  snapshot or erase it. No cause for the historical NVS difference has been
  established.
- After hard reset, `python3 tools/usb_tmtc_probe.py` completed over USB
  without sending an actuator command. Uptime samples increased
  `1082/4118/7150/10179/13284 ms`; no reboot was observed during this short
  probe. All X/Y/Z speed frames were valid in 130/130 samples each. Latest
  diagnostic reported controller mode 0/fault 0 and near-zero speeds/currents;
  latest per-wheel query counts were X 130/130, Y 130/130, Z 120 accepted of
  125 queries (4 timeouts, 1 reply error, 4 drained frames). This confirms
  telemetry resumed after readback, not sustained all-axis reliability.
- Motor temperature again read 0.0 °C while `valid_fields=31`; it is not a
  verified physical motor-temperature signal. Capabilities varied within the
  same probe (`camera=NONE`/empty sensors in one response, then
  `JPEG_CHUNKS`/IMU/MAG in later responses), while consistently advertising
  manual RPM and no stabilization START/STOP. The cause of the reporting
  mismatch is open.
- The 60 s capture above remains the stronger reliability evidence: Z replies
  170/371 with 198 timeouts and 4 reply errors; therefore no torque or
  stabilization trial is justified. The installed image is identified, but
  wheel mapping/sign, torque-mode settings, reviewed current/thermal limits,
  real motor-temperature sensing, and physical three-wheel stop response are
  still unverified. Keep stabilization output gates closed.
- After the per-wheel current/thermal guard and its test fixtures were reviewed,
  the two focused native cases rebuilt and passed:
  `control.local_attitude_stabilizer` and
  `control.stabilizer_recovery_plant` (2/2, 14.04 s). `git diff --check` also
  passes. These are host-side checks; they do not prove the board build,
  controller readback, or physical stop behavior.
- The complete native CTest suite then passed 83/83 in 75.61 s, including the
  focused stabilization and recovery cases. This broadens regression coverage
  but remains host-side evidence; the Cube has not run this candidate.
- ESP-IDF v6.1.1 rebuilt the current Cube firmware source against the local
  reconstructed profile. The 1,212,016-byte image validates with esptool and
  has SHA-256
  `af521f0f08b1378c198463a4fd99cdd48a54a991498bbbb1747b21ad5fba3b78`.
  The profile SHA-256 is
  `b0edafce19453a7e9938e1517a44c635d840aa33cf133563751a660f4e56bd23`; its
  `stabilization` and `stabilization_output` settings are empty, leaving the
  stabilization output gates closed. Private copy and build manifest are in
  `chat_outputs/recovery/ox-stabilization-candidate/`, both mode 0600. This is
  an unflashed compile artifact, not a reviewed assembled-board configuration.
- No flash was performed: Z feedback remains intermittent, motor-temperature
  sensing and thresholds are unresolved, and the reconstructed profile has not
  been approved as the assembled unit's profile. The exact known working app
  and current NVS are protected in the fresh full-flash readback, but rollback
  availability alone does not close those runtime safety gates.

## Direct-session USB read-only preflight capture — 2026-12-08 10:37 UTC

- The agent's default sandbox could not see WSL USB devices. A read-only
  escalated device check showed `/dev/ttyACM0`; the previously reported
  read-only Ground Station owner had exited, so the project logger could open
  the port. The documented `tools/ground_station_telemetry_watch.py` ran in
  explicit read-only mode for 60.233 s. No motor command, flash or NVS write
  occurred.
- Raw capture:
  `chat_outputs/recovery/can-diagnostic/live-ox-preflight-2026-12-08.jsonl`
  SHA-256 `80443ff3d99e01ec73ce68f8ce1a57285c5df8faa73fbbbcb838c2a5d2c8a106`.
  Capture UTC start `2026-12-08T10:37:21.536667+00:00`; transport USB serial
  `/dev/ttyACM0`; recorded `read_only=true`.
- Across the 57.469 s motor-poll window, X and Y each had 570/570 accepted
  replies, with no timeouts or reply errors. Z had 371 queries, 170 accepted
  replies, 198 timeouts, 4 reply errors, and 34 unmatched frames; bus receive
  errors and FIFO overflows remained zero. The exported `MOTOR_SPEEDS` and
  `MOTOR_DIAGNOSTICS` each marked Z valid in 403/573 messages (70.33%), versus
  573/573 for X and Y. Z sample age reached 490.884 ms (p95 443.899 ms), close
  to the configured 500 ms feedback-freshness window. Z remains unqualified for
  stabilization; do not treat short periods of valid samples as closing this
  issue.
- All controllers reported mode 0 and fault 0 in the latest diagnostics;
  measured q-current was near zero. Controller-board temperatures were around
  20 °C. Motor temperature remained reported as 0 °C with `valid_fields=31`,
  so that field is still not qualified as a physical thermal measurement.
  Battery telemetry reported 25.216 V, six cells, and no low/critical warning.
- Host receive sequence had no gaps or reorder/reset events. The initial
  direct probe during this session returned increasing uptime values
  1083/4177/7270/10293/13327 ms; the longer logger recorded one system-status
  frame, so it does not independently establish a full-window uptime trend.
  The earlier decreasing values are therefore not reproduced here, but their
  cause remains unproven.
- The 60 s capture received 573 IMU and MAG frames each; Cube timestamp
  intervals were about 100 ms. The observation scheduler reported 27,244
  starts over 57.5 s, a 5.368 ms maximum observed duration, 6.289 ms maximum
  lateness, 19,238 overruns and 30,397 skipped periods against a configured
  1 ms period. This is observation-task timing under this capture, not a
  measurement of the separate stabilization task.
- Capabilities continued to expose manual RPM only (±3000 RPM, axes 1/2/3);
  no stabilization START/STOP capability was advertised. Boot output says the
  factory application at `0x20000` loaded, but no application hash was
  reported. Installed image identity remains open. The capture also had no
  incoming message sequence gaps, but that does not repair the Z-specific CAN
  response loss.
- This live capture reproduces the Z feedback reliability problem and clears
  the earlier uptime decrease only as a present observation, not as a root
  cause. Keep stabilization output disabled. Next: resolve the physical Z CAN
  loss and read the installed app identity without modifying flash; continue
  the software current/thermal guard work independently.

## Operator-provided USB TMTC read-only probe — 2026-12-08

- The operator attached Espressif USB JTAG/serial (`303a:1001`) to WSL and ran
  `python3 tools/usb_tmtc_probe.py` from the project directory. This is a
  read-only capture (`GET_CAPABILITIES`, `GET_STATUS`, and telemetry reception);
  no actuator command was issued. The terminal transcript did not include a
  wall-clock timestamp or a saved raw log.
- The Cube returned 1 `CAPABILITIES`, 3 `SYSTEM_STATUS`, 26
  `MOTOR_SPEEDS`, and 26 `MOTOR_DIAGNOSTICS` frames in the probe interval.
  Every received wheel-speed frame marked X/Y/Z valid (26 each, zero invalid).
  Latest relative speeds were approximately `+0.0136`, `-0.0046`, and
  `-0.0403 rad/s`; all three controllers reported mode 0 and fault 0. The
  latest diagnostics reported all three controllers valid, 24.57–24.89 V
  input, 17.88–18.39 °C controller-board temperatures, near-zero q-current,
  and 3 ms maximum observed query/reply latency. Poll stats showed 9 accepted
  replies per wheel, with zero timeouts, reply errors, receive errors or
  overflows in the latest sample. This resolves the immediate question of
  whether all three feedback channels can answer over USB at this moment; it
  does not establish sustained freshness, installation mapping, or stop
  behavior.
- The probe reports `SYSTEM_STATUS=STANDBY`, link state 3 at `192.168.4.1`,
  and startup log text selecting the factory app at `0x20000`. Capabilities
  advertise wheel RPM limits of ±3000 and no stabilization START/STOP
  commands. The Cube image hash is not present in this output; identify the
  running image before any firmware deployment. The capabilities also say
  `camera=NONE` and an empty sensor list despite camera chunks and IMU,
  magnetometer, battery, motor and status telemetry appearing in the same
  capture. Treat this as a firmware capability/telemetry reporting mismatch
  to investigate, not proof those devices are absent.
- Three status uptime values were `[1137, 1075, 1076]` ms, which are not
  monotonic. This short capture began near startup and includes boot logs;
  determine whether the device rebooted during capture or uptime reporting is
  inconsistent before using it as a stable baseline.
- `motor_temperature_c` was reported as `0.0` for all axes while its
  diagnostic-valid bit was included in `valid_fields=31`. Do not interpret
  that as a qualified physical motor temperature or use it for thermal
  protection until the controller register/sensor semantics are verified.
  Controller-board temperature is live and plausible, but no approved
  stabilization current/thermal thresholds are established. Hardware
  stabilization remains fail-closed.
- Next safe action: capture a longer read-only run with wall-clock and raw
  records saved, verify whether uptime restarts, and identify the installed
  firmware image. Do not issue RPM, torque, stabilization or flash commands
  based on this read-only result.

## +Ox continuation — reuse the snapshot and keep simulation separate — 2026-12-07

- The local 3-motor snapshot remains the firmware base. Its Cube-local
  `StabilizationRuntime`, `LocalAttitudeStabilizer`, and
  `MoteusStabilizationOutput` are the existing control path; the work does not
  create a parallel firmware/controller. GS requests START/STOP and reports
  Cube status. Manual one-wheel RPM control remains a separate mode.
- The stabilization adapter is still fail-closed unless the selected local
  board profile verifies the wheel map, torque ceiling, feedback path, and
  all-wheel stop behavior. Do not copy the simulation-only `MODEL_4S` values
  into the board profile or persist them to the Cube.
- Current session has no `/dev/ttyACM0` or `/dev/ttyUSB0`; the Cube is not
  reachable from this environment. No hardware query, flash, or actuator
  command was issued during this continuation.
- Fresh native build succeeded and CTest passed 83/83. The compiled
  stabilization-plant case keeps the original `BALANCED` result visible:
  7.31 s including the required dwell, so it misses the user-approved 4-second
  requirement. A separate simulation-only `MODEL_4S` candidate
  (`Kp=0.80`, `Ki=0`, `Kd=0.25`, 0.05 N m torque cap, 90 deg/s reference-rate
  cap) reached the hold state in 3.63 s in the same idealized plant. It used
  the entire torque ceiling and has not been tested against physical or
  parameter-range evidence. See the candidate and limitations in
  `Docs/firmware/OX_STABILIZATION_IMPLEMENTATION_PLAN.md`.
- ESP32-S3 build integration is complete for the current reconstructed
  all-axis profile: ESP-IDF v6.1.1 linked the runtime and generated a 1,209,456
  byte app image (54% of the 0x280000 app partition remains). The build uses
  the existing snapshot source and does not enable stabilization hardware
  verification flags. It is compile evidence only; it has not been flashed.
- Moved the stabilization runtime poll out of the TCP `network_task` into a
  dedicated Cube-local `adcs_stabilize` task at 100 Hz (priority 4, observation
  5, network 3). The network path remains responsible for START/STOP/status
  and link-loss stop; it no longer clocks the feedback controller. The source's
  five-second serial timing report now includes starts, max duration/lateness,
  skipped periods, overruns, clock-fault state and stack high-water mark;
  these timing counters are not exposed through TMTC/GS. The latest
  project-local ESP-IDF v6.1.1 image also includes measured-speed/dwell stop
  confirmation serialized with MotorPoller. It is 1,210,784 bytes, SHA-256
  `2ff8a32cd96f3bfd41e6c4eb3eb018d2c887ca85597bd69c59921cbb4a09f0c3`, and is
  saved unflashed with its manifest/checksum in the persistent profile folder.
  Real task jitter, coast-down, and stop behavior still require hardware
  observation.
- The observation owner is configured at a nominal 1 ms cadence. The
  reconstructed profile requests 100 ms motor polls and 500 ms feedback
  freshness, while its stabilization profile remains empty/unverified. The
  100 Hz control task may therefore reuse the latest wheel reply between polls;
  actual CAN cadence and freshness must be measured before enabling it.
- Removed Ground Station's duplicate stabilization target/error calculation
  and its requirement for a host attitude sample before START. It now sends the
  selected face/origin/preset and shows the Cube-reported state; the Cube
  captures fresh local attitude and calculates its target. Display-free tests
  for START payload and preview behavior pass. The real Tk app test suite is
  skipped in this headless environment, so visual rendering is not exercised.
- Display-free Ground Station unittest selection passed 28/28, including the
  new stabilization-owner checks, existing control definitions, and device
  handling tests.
- Extended the compiled controller plant with first-order actuator lag,
  per-axis inertia variation, and an anisotropic Euler coupling scenario. The
  nominal `MODEL_4S` still reaches hold at 3.63 s; it misses 4 s in exploratory
  body-inertia/actuator-lag cases (4.09–4.51 s). A small gain/rate search only
  improved the combined slow-plant case to 4.19 s, still a miss. A synthetic
  three-axis coupled case now reaches hold at 3.87 s with wheel-spin
  gyroscopic coupling included. These bounds are assumed,
  not measured Cube properties, and none of these results selects a hardware
  preset. Full limitations/results are in the stabilization plan.
- Added synthetic estimator and scheduler perturbations. With 10 ms sample age,
  0.02° attitude noise, 0.00005 rad/s per-axis rate-noise amplitude, and a
  repeating 7–10 ms task period, the model reached hold in 3.665 s. At 0.10°
  and 0.0002 rad/s noise, it remained RUNNING after about 13.25 s rather than
  falsely reporting STABILIZED. Injected 30 ms attitude age correctly caused
  a fail-closed stop against the 20 ms freshness limit. Noise and delay values
  are synthetic; use measured estimator logs for physical conclusions.
- A separate synthetic 2° cross-axis sensor alignment bias produced a
  `STABILIZED` status at 3.99 s while independent plant truth still showed
  2.00° physical +X pointing error. This reinforces the requirement to compare
  telemetry against an independent attitude reference.
- Injected a device fault from each wheel independently after START; X, Y, and
  Z each caused the core run to request STOP and enter FAULT. This is a
  software fault-path check, not proof that physical controllers report faults
  or receive stop frames.
- A combined wheel-feedback sample older than 20 ms and an 11 ms control tick
  against the 10 ms maximum each produced STOP/FAULT in the core test. Physical
  feedback freshness and stop-frame delivery remain unverified.
- Closed a stop-confirmation software gap: stabilization stop now requires
  mode 0, fault 0, and measured speed within the configured per-wheel band for
  a distinct-sample dwell. The conversion uses each wheel's output-turn scale.
  The stop query/dwell transaction serializes with MotorPoller to avoid stealing
  or interleaving feedback replies. Native tests cover speed rejection, dwell,
  timeout, lock failure, and partial-write stop attempts. Physical coast-down,
  the reviewed scale/threshold/dwell, and actual stop-frame behavior remain
  unverified. ESP-IDF 6.1.1 rebuilt the updated source into a 1,210,784-byte
  unflashed image (SHA-256
  `2ff8a32cd96f3bfd41e6c4eb3eb018d2c887ca85597bd69c59921cbb4a09f0c3`); its
  persistent copy checksum and byte comparison both pass. Full native CTest
  passes 83/83. No hardware query or motor command was sent.
- Added transport coverage that refreshes X/Y but leaves Z stale: the bank
  retains per-wheel timestamps, invalidates the combined sample, and withholds
  `faults_known` until Z is refreshed. This verifies software aggregation, not
  physical axis identification.
- Improved the synthetic coupled plant to include gyroscopic reaction from
  spinning-wheel momentum as well as rigid-body coupling, 10 ms motor lag, and
  initial attitude/rate error. With the 150 ms pulse
  `(0.002, -0.0015, 0.001)` N m from 1.0 s, the `MODEL_4S` run held at 3.87 s;
  peak command was 0.05 N m and peak relative wheel-rate norm was 21.333 rad/s.
  These model parameters are not measured hardware values.
- Repeated the 0/0.5/1/2/4×, 150/300 ms pulse sweep with the corrected coupled
  model. All ten cases stabilized within 4.36 s and respected modeled limits;
  seven met 4 s. The 1×/150 ms case took 3.87 s; 1×/300 ms took 4.08 s and
  4×/300 ms took 4.36 s. Pulse bounds remain synthetic, not a physical
  disturbance envelope.
- Expanded simulation gain search: 294 Kp/Kd/reference-rate combinations over
  the nominal 45° step plus the nine coupled pulse cases found a minimax point
  of Kp=1.00, Ki=0, Kd=0.25, 75°/s. The nominal run still misses at 4.06 s;
  overall worst is 4.10 s (the 4×/300 ms pulse). Eight of ten pulse cases meet
  4 s. This improves the original candidate's 4.36 s synthetic worst case but
  none of the 294 tested combinations meets 4 s across every case. The result
  remains simulation-only and is not selected for hardware. The updated focused
  regression passes.
- After adding those cases, the full native CTest suite passed 83/83; the
  focused stabilization plant test and `git diff --check` also pass.
- Next offline work: review whether telemetry exposes enough Cube-task timing
  for commissioning and exercise link-loss/status sequencing in both TCP and
  USB session tests.
  Hardware commissioning still waits for a connected Cube with valid fresh
  feedback and reviewed stop/torque gates.

## Pre-station reference firmware comparison — 2026-12-07

- The user correctly noted that the outputs-disabled reconstructed diagnostic
  image may not represent the known-good profile. I restored the exact
  pre-station app from the private rollback slice after taking a fresh 8 MiB
  read-only backup. The reference app is 1,198,720 bytes,
  SHA-256 `bccd4bf4c4279d857a525e49c003c75755b93fac7f669b9b9c77d3287db0ff7c`;
  esptool write verification and exact app readback both match. A previous
  stubbed targeted read stalled, so the exact app readback was completed with
  esptool's non-stub reader.
- The fresh full backup is
  `chat_outputs/recovery/can-diagnostic/backups/cube-full-flash-pre-working-image-restore-20261207.bin`,
  8,388,608 bytes, SHA-256
  `8eba9bbe81d3f1fe3b24e42d6f26ef25efd343ed0f4880b4349a0c1e1cd1b090`.
  Rollback app slice SHA-256 is
  `f3b3417718aa4d56f423568a7d05fa578c9ee71e5b37ddf8d3a38f48336c9066`.
  NVS was unchanged before/after, SHA-256
  `127c3afa8c3a08a6de201e88c5b59790e3fd6db9cac690baf5e7bdd72860e819`.
- Ground Station's visible read-only diagnostic view showed valid X/Y/Z speed
  and controller telemetry on the reference app. At 22:30:03, X and Y each
  had 3712/3712 replies with no timeout/error; Z had 2113/2979 replies, 835
  timeouts and 30 errors. All three modes were 0, faults 0, speeds within
  0.057 rad/s of zero, and latest speed/current ages 0.08–0.10 s.
- Over a later observed 78-second read-only interval, X advanced 110→886/889
  replies, Y 111→890/890, and Z 43/80→461/695; Z added 194 timeouts and 4
  errors. Latest diagnostics remained mode 0/fault 0, speed/current ages
  0.14–0.24 s, with speeds near zero. The Control-tab plot showed roughly
  one-second Z gaps, beyond the 500-ms freshness limit. Ground Station was
  reopened in `--read-only`; the motor controls remained disabled and target
  fields blank. No actuator command or movement was performed.
- Conclusion: the reference firmware restores actual three-axis CAN replies;
  the reconstructed profile used by iterations 1–3 does not. X/Y are stable;
  Z remains intermittent. This shows the Cube's CAN network is not completely
  down and makes a Z-specific hardware/profile issue the next focus. The goal
  is not complete until Z stays fresh without gaps beyond 500 ms for 60 s.
- Private screenshots and exact hashes are in
  `chat_outputs/recovery/can-diagnostic/`. Ground Station remains open on the
  live Control view in read-only mode.

## SPI mode-0 CAN diagnostic result — 2026-12-07

- Iteration 3 was flashed app-only at `0x20000` after a fresh, verified 8 MiB
  backup. The app readback hash matches the candidate
  (`b7deafab26d3b2b16a36cf33861762ba7de7a57cbc8acdc323f39c4b4e5a4316`);
  NVS readback matches its preflash baseline byte-for-byte. The private
  backup, rollback app, NVS slices, image and capture are recorded in
  `chat_outputs/recovery/can-diagnostic/FLASH_PLAN.md` and `SHA256SUMS`.
- A 10.02 s read-only probe returned 81 `MOTOR_SPEEDS` frames, 9 poll timing
  frames, no controller diagnostic frames, and zero valid speed samples on
  X/Y/Z. Every bus sent four queries, then recorded 75 Busy attempts with its
  four-entry transmit FIFO full; each had four reply timeouts and zero
  accepted replies. Receive errors/overflow/unmatched frames remained zero.
- All buses reported TEC 128, REC 0, TREC status `0x10`, and TX FIFO status
  `0x20`. The driver register definitions identify `0x10` as TX error-passive
  and `0x20` as a transmission error. This localizes the failure to CAN
  transmission, but does not identify whether the cause is timing, wiring,
  termination, transceiver path, or controller connection. SPI mode 0 did not
  restore replies.
- Ground Station is open and visibly connected to `/dev/ttyACM0` in explicit
  read-only mode for live viewing. All actuator output paths remain disabled;
  all wheel targets are zero and no actuator command was sent.
- Next discriminator: electrically capture each CAN-FD bus at 1 Mbit/s
  nominal / 5 Mbit/s data while the Cube emits its normal read-only queries.
  Check for frame edges, BRS/data phase, ACK slots and error frames against
  the confirmed Right/Right 40 MHz/ON module settings. Do not change another
  firmware setting until the trace identifies a specific mismatch.

Capture: `chat_outputs/recovery/can-diagnostic/live-after-iteration3-10s.jsonl`.
Build, readback hashes, and rollback details are in the private recovery folder.

## Operator-confirmed CAN baseline and next diagnostic — 2026-12-07

- Treat the operator's supplied assembled-Cube facts as the reference for this
  recovery: MCP2518FD Click SPI GPIOs are SCK/MISO/MOSI 7/8/9; CAN buses are
  0/1/2 with node 1 on each; oscillator is 40 MHz; nominal/data CAN rates are
  1/5 Mbit/s. Click JP1-JP2 clock select is Right = 40 MHz and Left = 20 MHz
  (factory Right); separate JP4 is transceiver STBY/ON (Left = STBY,
  Right = ON). The driver accepts SPI mode 0 or 3, with an 8 MHz software
  SCK ceiling. The separate sensor-capture profile used mode 3 at 100 kHz;
  that does not establish the motor profile's SPI mode or clock.
- The operator reports inspecting all three Click modules: JP1-JP2 Right
  (40 MHz) and JP4 Right (transceiver ON) on each. This makes a wrong clock
  selector or intentionally standby transceiver less likely, but does not
  prove CAN wiring, termination, electrical signaling, or frame acknowledgments.
- Keep the reconfirmed wiring/topology, clock/rates, and node IDs fixed while
  testing SPI mode 0 against the already-flashed mode-3 result. The current
  private diagnostic candidate adds read-only MCP2518FD transmit/receive error
  counters and TX FIFO status, sampled no faster than 4 Hz. It leaves every
  actuator-output path disabled.
- Distinguish SPI mode from moteus controller mode: mode 0 means stopped;
  mode 10 means position control. The local velocity command encoder uses
  protocol mode 10 with a NaN position sentinel and a velocity target. This
  recovery only reads the reported mode and must not send a mode-10 command.
  The end-state check requires fresh mode 0 with near-zero speed and no fault.
- Latest mode-3 evidence remains 577 `MOTOR_SPEEDS` frames in 60.114 s, with
  zero valid samples on X/Y/Z and no controller diagnostics. Each physical CAN
  bus accepted four query frames, then its four-entry transmit FIFO stayed
  full; the MCP driver returns `Busy` when that FIFO is full. There were no
  receive errors, overflow events, unmatched frames or accepted replies.
  This supports a CAN transmission-not-completing hypothesis, not a confirmed
  root cause. The built mode-0 candidate exposes controller error counters
  and FIFO flags so the next capture can discriminate further.
- Native CMake build and CTest passed 83/83 after adding the read-only status
  telemetry; focused TMTC tests passed 2/2 after the wire-field assertions. The
  ESP-IDF diagnostic build and image checks passed. The mode-0 image is not
  flashed: first check each module's JP4 is ON and JP1-JP2 matches the assumed
  40-MHz clock. No motor target or actuator command has been sent.

> **Hardware selector correction:** older entries in this log called the clock
> selector JP4. That label was incorrect. MikroElektronika identifies JP1-JP2
> as 20/40-MHz clock selection and JP4 as transceiver standby/on. The official
> board settings are [here](https://www.mikroe.com/mcp2518fd-click). This
> correction supersedes prior JP4 clock-position statements in this log.

## Recovery continuation: source search and device access recheck — 2026-12-07

- Rechecked the current snapshot and all locally available profile/build
  artifacts. The original assembled-Cube `board_profile.hpp` and original
  CMake cache/build manifest are still absent. The file in ignored
  `chat_outputs/recovery/profile-input/` remains explicitly identified as a
  reconstruction. A private search report records the local findings and the
  public GitHub branch/tree inspection.
- The public GitHub trees for all seven exposed branches were checked for
  physical profile headers and build artifacts; none contained the original
  profile, CMake cache, ELF/map, or build manifest. Authenticated `gh` CLI
  access still fails because its saved token is invalid; private repository
  history/artifacts therefore remain unchecked.
- On this continuation, `/dev/ttyACM*` was absent. The Windows `usbipd list`
  query could not run because WSL interop returned
  `UtilBindVsockAnyPort: socket failed 1`; a running relay session was also
  reporting repeated `SocketException` connection failures. No fresh device
  probe or full-flash readback was possible in this state. No reset, flash,
  NVS write, or actuator command was issued.
- The actuator-disabled CAN diagnostic image remains built and hash-verified,
  but is not flashed. Before continuing to a fresh backup and app-only
  diagnostic flash, restore WSL USB visibility and coordinate the required
  download-mode reset. Keep all wheel targets at zero.

> **Reading this historical log:** this file preserves dated test evidence and
> earlier hypotheses. Some old entries contain assumptions later withdrawn by
> the operator. They are not current requirements. The latest status is
> summarized in [`../../HANDOFF.md`](../../HANDOFF.md), current actions are in
> [`COMMISSIONING_KANBAN.md`](COMMISSIONING_KANBAN.md), and cross-platform
> setup is in [`../SETUP_ALL_PLATFORMS.md`](../SETUP_ALL_PLATFORMS.md). The
> 12 V motor-phase limit, 5 A basis, 2.5 A tripwire, and 0.05 N·m velocity
> torque cap were guesses and are not verified ratings. No deep/light sleep or
> low-battery ESP restart is permitted.

## Snapshot preparation read-only check — 2026-12-06 19:08 WET

- The recorded Ground Station session used Wi-Fi/TCP at `192.168.4.1:5000`.
  The latest control capture showed all requested targets at zero and the
  measured RPM plot near zero. The latest Diagnostics capture showed battery
  about 24.998 V filtered / 24.942 V raw, X/Y/Z mode 0 and fault 0, with fresh
  per-wheel samples at capture time.
- Over the longer sample window X/Y remained fresh. Z had a maximum gap of
  1.179 s and 557/597 valid speed packets; cumulative Z CAN counters were
  markedly worse than X/Y. This was accepted as monitorable for the previous
  supervised checks, not as perfect telemetry.
- The operator reports that all three wheels moved during their manual checks;
  the third encountered a current-threshold block. Exact rejection reason is
  not established by the visible latest event-log tail. Record the report as
  an observation and keep the cause open.
- No nonzero motor command, flash, erase, battery discharge, or configuration
  change was performed for snapshot preparation. The Cube runtime was observed
  over Wi-Fi/TCP; the GUI screenshots, raw serial captures, and full-flash
  backups remain local and are excluded from Git.
- Current image identity in prior readback/build evidence: app size 1,198,720
  bytes, SHA-256 `bccd4bf4c4279d857a525e49c003c75755b93fac7f669b9b9c77d3287db0ff7c`,
  app offset `0x20000`. This hash identifies an app image, not a credential-free
  public release artifact; the binary is intentionally omitted.

## Manual Ground Station live state re-verified — 2026-12-06 18:01 WET

- Continued the operator-controlled manual-interface goal without changing the
  Cube firmware, TMTC protocol, Wi-Fi/TCP path, or motor configuration. No
  nonzero motor target was sent. The only Cube action was the existing safe
  `VERIFY STOP / RE-ARM` action after the UI displayed the earlier
  `NOT_ALLOWED_NOW — CAN_TX_FIFO_FULL` rejection.
- The existing post-flash application readback and matching local image are
  both 1,198,720 bytes with SHA-256
  `bccd4bf4c4279d857a525e49c003c75755b93fac7f669b9b9c77d3287db0ff7c`; the
  existing flash record places the app at `0x20000`. This continuation did not
  flash or reset the Cube.
- The safe recovery completed in the existing Ground Station. Its status
  changed to `READY — all enabled wheels have fresh confirmed stopped
  feedback.` The UI showed all three axes enabled, target RPM at +0, and live
  measured RPM near zero. The Control tab is left selected at its top position
  with X/Y/Z manual fields, `APPLY / HOLD`, per-axis `STOP MOTOR`, and the
  global `STOP ALL WHEELS` control available. Manual targets remain subject to
  the existing command lease/watchdog and one-active-wheel behavior.
- Verified exactly one visible Ground Station window and process: PID 430726,
  launched from `./.camera-deps/wsl-venv/bin/python` with
  `--transport tcp --host 192.168.4.1 --port 5000 --auto-connect`. The
  established socket was `192.168.4.2:44680 -> 192.168.4.1:5000`.
- Live Diagnostics at 18:00 showed battery 25.100 V filtered / 25.148 V raw,
  about 4.183 V/cell average estimate, and no low-battery warning. X/Y/Z
  controller modes were 0, faults 0, and measured RPM was approximately
  -0.9/-0.5/-0.5 with sample ages 0.13/0.13/0.15 s. Z's cumulative CAN health
  remains weaker (18,479/22,335 replies, 3,360 timeouts, 496 errors; max reply
  75 ms) than X (25,478/25,594, 95 timeouts, 21 errors) and Y (25,692/25,692,
  no timeouts/errors). Z's current sample was fresh, but its history remains
  a limitation; this does not change the recorded status of the physical Z
  test.
- Focused Ground Station checks passed: `.venv/bin/python -m unittest
  Tests.test_wheel_rpm_heartbeat Tests.test_timed_motor_run -v` — 49 tests.
  `git diff --check` passed. No Cube build or flash was done.
- Screenshots and SHA-256:
  - `chat_outputs/operator-manual-motor-control-2026-12-06/ground-station-control-top-2026-12-06.png`
    — `6ec0ec44fd428e78c7ee63f129a8ed776eeb333d674d8f67615b50defcbe3adc`
  - `chat_outputs/operator-manual-motor-control-2026-12-06/ground-station-live-diagnostics-2026-12-06.png`
    — `ae3e73d81b3d7a5b7b5bb1ed089a051bdfcfe8371c5e691e26a5dd0152c50d77`
  - `chat_outputs/operator-manual-motor-control-2026-12-06/ground-station-after-rearm-2026-12-06.png`
    — `01183ca2dbc0323b88853d6c165bd746516abc9e0ef544d31b567c665299c4e8`
- The Ground Station remains open for the operator. To use it, enter a signed
  target in the chosen wheel's field and press that row's `APPLY / HOLD`; edit
  and apply again to change target/direction. Press its `STOP MOTOR` or the
  global `STOP ALL WHEELS` to stop. Keep only one wheel active. If the panel
  locks after a restart or stop, use `VERIFY STOP / RE-ARM` and wait for the
  explicit READY status before starting a target. Do not treat target RPM as
  measured feedback.

## Operator-controlled Ground Station manual RPM interface verified — 2026-12-06

- Resumed the manual-control readiness goal from the observed Z run. The
  operator had reported that Wheel Z moved and then stopped; the Ground Station
  had shown `STOP UNCONFIRMED` and blocked further movement. This remains a
  failed/unconfirmed timed check, not a passed Z test.
- Preserved the existing branch and worktree. No GitHub operation, reset, NVS
  erase, or virtual-environment modification was performed.
- The active Ground Station was already running as PID 429529 using
  `./.camera-deps/wsl-venv/bin/python`, over Wi-Fi/TCP from `192.168.4.2` to
  Cube endpoint `192.168.4.1:5000`. An attempted launch through the project
  `.venv` could not access the display, so it was retried with the existing
  desktop environment; that briefly created a second window. The extra process
  (PID 429790) was immediately terminated without connecting or sending a
  command. Final verification shows exactly one Ground Station process and
  one established TCP socket, PID 429529. The original process remains open.
- On the existing Control tab, pressed only `VERIFY STOP / RE-ARM`. This sent
  the firmware's safe all-wheel STOP request and waited for the Cube's ACK,
  fresh post-STOP telemetry, fresh diagnostics, mode 0/fault 0, near-zero
  measured RPM, the configured stopped-current allowance, and the sample
  dwell. The UI reached `READY — all enabled wheels have fresh confirmed
  stopped feedback.` No nonzero RPM command or physical movement command was
  sent during this manual-interface goal.
- A live Diagnostics screenshot at 17:26:47 showed battery 25.153 V
  (4.192 V/cell average estimate), X/Y/Z mode 0 and fault 0, and RPM sample
  ages of 0.12/0.14/0.11 seconds. RPMs were +0.1/+0.4/+0.4 respectively.
  Z's cumulative CAN counters remained poorer (5,301/5,967 replies, 573
  timeouts, 93 errors) than X (6,389/6,466, 65 timeouts, 12 errors) and Y
  (6,529/6,529, no timeouts/errors). These counters are since boot; the current
  Z sample was fresh, but its intermittent history remains a limitation.
- The Control tab was returned to its top position and visibly showed three
  separate target/measured RPM plots, per-wheel editable targets, `APPLY /
  HOLD`, `STOP MOTOR`, and a ±3,000 RPM display limit. The current targets
  were all +0 RPM; current measured samples were about +0.3/+0.2/+0.4 RPM.
  The UI states that manual RPM holds until changed/stopped and that the Cube
  permits one active wheel. `STOP MOTOR` issues the Cube's all-wheel STOP
  request. The timed-check buttons remain as an existing optional feature.
- Operator workflow: after connecting to the Cube's existing Wi-Fi/TCP endpoint,
  confirm the green `CONNECTED` indicator and fresh battery/motor readings. If
  the panel says it is locked, use `VERIFY STOP / RE-ARM` and wait for the
  explicit READY message. Enter a signed RPM in only the chosen wheel's box
  (current UI-advertised range ±3,000 RPM), then press that row's `APPLY /
  HOLD`. To change speed or direction, edit that wheel's target and press
  `APPLY / HOLD` again. Press that row's `STOP MOTOR` or the bottom `STOP ALL
  WHEELS` control to stop; both use the all-wheel STOP request. Keep only one
  wheel active. A Cube lease/watchdog remains responsible for link-loss stop.
  Never treat target RPM as measured RPM; the separate green trace/number is
  feedback. The operator will perform movement tests; this goal did not.
- The manual-control software changes and previous checks are recorded above
  and in the current worktree. Relevant validation from this implementation
  pass: Python compilation succeeded; targeted Ground Station motor-control
  unit tests passed 38/38; native firmware motor-check runtime CTest passed
  1/1. Earlier full project validation is recorded in its chronological
  entries. No new test suite was run during this UI-only final verification.
- Firmware identity currently active: application image SHA-256
  `bccd4bf4c4279d857a525e49c003c75755b93fac7f669b9b9c77d3287db0ff7c`,
  flashed at `0x20000`; app readback SHA-256 matches. The fresh pre-flash
  full-flash backup is 8,388,608 bytes with SHA-256
  `b18d6d803b981780f9ffea155c44b57ec319f1f641abac3a34c7fb7b8ce1ac42`.
  The manual-control firmware adjustment added measured STOP/re-arm recovery
  for non-critical direct-RPM faults and set a 1.2 A stationary Q-current
  allowance based on the observed −1.00 A idle Z reading. This allowance is a
  software stopped/idle feedback tolerance, not a running current limit or a
  moteus controller setting. Existing battery-critical lock, command lease,
  watchdog, axis arbitration, and ±3,000 RPM requested range remain in place.
- Final screenshots and hashes:
  `chat_outputs/operator-manual-motor-control-2026-12-06/ground-station-final-control-top.png`
  SHA-256 `6d0331f289c3656c39d623d8a747a7cc239e52d9815f8d8b557708bba68e7e8a`;
  `chat_outputs/operator-manual-motor-control-2026-12-06/ground-station-final-diagnostics.png`
  SHA-256 `5eceacdbec37eacafc96ac47f59e49303aa77547dd5cfe916bcb3314f4631976`.
- Remaining limitations: no physical motor movement was commanded during this
  goal; the manual UI is visibly enabled after measured re-arm, but the operator
  must perform and supervise their own tests. Z CAN reply gaps remain visible
  in cumulative diagnostics. Timed-run controls remain present; they are not
  needed for manual hold operation.

## Manual-control continuation: reopened after process exit — 2026-12-06

- On the next verification, the prior PID 429529 was no longer present and
  there was no established Cube TCP socket. Confirmed no Ground Station window
  existed before launching exactly one instance. PID 430273 is now running
  with `./.camera-deps/wsl-venv/bin/python`, using the same
  `192.168.4.1:5000` Wi-Fi/TCP endpoint. WSL reports one established socket
  from `192.168.4.2:48278`; one Ground Station window is visible.
- The reopened Overview showed `CONNECTED`, live IMU/attitude and camera frames;
  X/Y RPM were live and Z briefly displayed stale feedback. Diagnostics then
  showed a fresh battery sample of 25.131 V (4.188 V/cell average estimate),
  controllers mode 0/fault 0, RPM ages 0.12/0.12/0.08 seconds, and speeds
  −0.7/−0.3/−0.6 RPM. Z's cumulative CAN count was 7,401/8,300 replies,
  760 timeouts and 139 errors; X had 79 timeouts/15 errors and Y had none.
- Because a newly started UI correctly begins locked, used its explicit
  `VERIFY STOP / RE-ARM` control again. The UI returned to `READY — all
  enabled wheels have fresh confirmed stopped feedback.` No setpoint or
  movement command was sent. Returned the sole window to the Control tab.
  The latest screen visibly shows all three separate plots, `APPLY / HOLD`
  and `STOP MOTOR` controls enabled, targets all +0 RPM, and fresh measured
  RPM approximately −0.6/−0.2/−0.2. `STOP ALL WHEELS` remains available below.
- Expanded the manual-control regression tests to cover zero-target clearing,
  the STOP ALL button, manual refresh cadence/path, battery lock, controller
  fault, link-loss lockout, and successful/failed measured re-arm in addition
  to the existing start/change/stale-feedback tests. Re-ran
  `.venv/bin/python -m unittest Tests.test_timed_motor_run
  Tests.test_wheel_rpm_heartbeat -v`: **46 tests passed**. `git diff --check`
  passed. These are software-only tests and sent no hardware commands.
- Latest evidence: Control screen
  `chat_outputs/operator-manual-motor-control-2026-12-06/ground-station-final-control-current.png`
  SHA-256 `ed79f0f11a543ec855b803e4673454d307d86e94b3cc09cb8c9afcbac287edbb`;
  reopened Diagnostics
  `chat_outputs/operator-manual-motor-control-2026-12-06/ground-station-reopened-diagnostics.png`
  SHA-256 `0394cf8e6c023e1419aca4bbd84d7397c94ed366bf371467a2587b4334623a63`;
  post-rearm status
  `chat_outputs/operator-manual-motor-control-2026-12-06/ground-station-reopened-rearm.png`
  SHA-256 `45070142fd96bbe1fce3af1451b7650d940cc4d0536cad290e28763cddaeac67`.
- The Ground Station must be re-armed after each application restart; restarting
  does not preserve the host-side “confirmed stopped” state. It is currently
  running and re-armed. No physical motor test was performed by this goal.

> **Current limit-status correction:** The user clarified that the 5 A current
> basis, 2.5 A check ceiling, and 0.05 N·m velocity torque value were guesses
> used as working assumptions, not verified motor ratings or controller
> limits. Earlier entries that call them user-confirmed/verified are superseded
> by this correction. Keep all three provisional and eligible for evidence-
> based adjustment or removal. The values remain in the already flashed local
> profile for now; this documentation update does not rebuild or flash the
> Cube. The user-directed 3,000 RPM test ceiling remains distinct from those
> guesses and is not an independently verified controller-side clamp.

## Read-only freshness build flashed and monitored — 2026-12-05

- The operator authorized proceeding with the read-only freshness-fix plan.
  The Ground Station/monitor was stopped to release serial; the elevated WSL
  session confirmed `303a:1001` at `/dev/ttyACM0`, with no process holding the
  port.
- Source review found two different timers had been conflated inside
  `FeedbackBank`: the 50 ms CAN reply deadline and the age at which a last
  successful motor sample stops being fresh. Added `freshness_timeout_us`
  (default 500 ms) separately from `reply_timeout_us`; the read-only board
  profile explicitly uses 50 ms for reply matching, 100 ms poll cadence and
  500 ms telemetry freshness. Diagnostic freshness now uses that same setting
  rather than a hard-coded 500 ms.
- Important correction: the TMTC `MOTOR_SPEEDS` serializer already uses the
  per-wheel sample timestamp and a 500 ms age check. Therefore the 50 ms
  `FeedbackBank` aggregate threshold alone does **not** explain null/invalid
  per-wheel packets. The change fixes aggregate freshness semantics for
  internal consumers, but telemetry gaps still need CAN request/reply
  instrumentation and an overflow counter; no RX overflow cause is proven.
- Added a regression proving that a sample remains fresh at a 100 ms
  publication point with a 50 ms response deadline, then becomes stale only
  after the configured 500 ms sample-age window. The targeted
  `control.motor_transport` test passed; full native CTest passed 82/82.
  `git diff --check` passed.
- Rebuilt with ESP-IDF 6.1.1. App size 1,173,088 bytes. App SHA-256:
  `c42f2db1ac1156c52f0063953633e2dc7ffc513944ee079ed0477f805fd353da`.
  Board profile SHA-256:
  `e019d33f8f38e4a63ff04de5bec95b284ec4c7da94f93ae78ada0291230d5b6e`.
  Both `enable_three_axis_motor_check` and `enable_wheel_rpm_control` are
  false; this is a read-only image.
- A first backup attempt at 460800 baud ended with a short serial transfer at
  about 4%; it is not a valid backup. Retried at 230400 baud and read the full
  8,388,608 bytes to
  `chat_outputs/recovery-2026-12-05/cube-flash-before-freshness-fix-230400.bin`.
  SHA-256:
  `29b8a2740f7570989bb36ec72700e3ca68dc703566ef1700623931ccb1aa3641`.
- Flashed only the app image above at `0x20000`. Esptool write verification
  passed, followed by independent `verify-flash` digest verification. No
  bootloader, partition table, NVS, OTA metadata or other flash range was
  written. No motor command was sent.
- Reopened the actual Ground Station read-only and logged its own received
  `MOTOR_SPEEDS`/`MOTOR_DIAGNOSTICS` to
  `chat_outputs/ground_station_motor_watch_freshness_fix_2026-12-05.jsonl`.
  In the first 60-second window, X/Y/Z were valid in 574/598, 574/598 and
  570/598 speed packets; the most recent 10 seconds were 100/100 valid for all
  axes. The newest packet had all axes valid. Diagnostics showed all three
  controllers valid, mode 0, fault 0, with near-zero current/torque. The 60 s
  window still contains brief gaps, so stable recent feedback is encouraging
  but not proof that CAN reply loss is resolved. The preceding pre-flash trace
  had a roughly 31.5 s all-invalid interval; the improvement cannot be
  attributed to the freshness code alone because flashing also rebooted the
  controllers and no overflow/retry counters exist yet.
- Ground Station remains open on USB in read-only mode. The flashed firmware
  still cannot command a motor. Do not start the physical check until a
  command-enabled image has been prepared and independently reviewed against
  the 3,000 RPM cap, feedback-loss stop behavior, verified route and controller
  configuration. Require the operator beside the Cube and a named countdown
  before each movement.

## Independent moteus/MJ5208 research and current live stream — 2026-12-05

- The operator reports that the motor readings now look consistent in the
  Ground Station. The same Ground Station's serial log is receiving
  `MOTOR_SPEEDS` continuously, but its latest packet at 01:33:50 UTC marked all
  axes invalid. In the preceding 10 seconds, X/Y/Z were valid in 62/100,
  62/100 and 58/100 samples; in the preceding 60 seconds they were valid in
  364/599, 364/599 and 269/599. This points to feedback freshness still
  alternating even though the UI may currently retain/show the last real
  values. The operator's visual report and the logger's per-packet validity
  are both preserved; continuous fresh feedback is not yet demonstrated. No
  motor command was sent.
- The archived colleague demo directory contains the packaged firmware image,
  flash script, hashes and flashing/readme material, but no colleague source
  code. Its binary cannot be treated as inspectable motor-command source.
- Independent public project examined: `harrison-powe/hello-motion`, a
  bench notebook using the exact `moteus r4.11` + `mj5208` combination. It
  documents a Python velocity sweep that logs commanded versus measured
  rev/s, torque and ratio. Its measurements exposed a silent configured
  `servo.default_velocity_limit = 8 rev/s` plateau: requests above 8 rev/s
  tracked at 8 without a controller fault. After raising the configured
  default limit and `servo.max_velocity`, its bare motor tracked the tested
  points through 32 rev/s. This is strong evidence that telemetry must include
  command and measured speed plus controller configuration; a zero fault code
  does not prove that the commanded setpoint was reached. It is another
  project's bench result, not a measurement of this Cube's controller
  configuration. Source: https://github.com/harrison-powe/hello-motion
- Official moteus documentation confirms the local packet construction is a
  velocity-control command implemented through protocol mode 10 (named
  **position mode**): write NaN to position register `0x020`, the requested
  output-shaft velocity in rev/s to `0x021`, plus torque limit `0x025`,
  watchdog `0x027`, velocity limit `0x028`, and acceleration limit `0x029`.
  The NaN position means “current position”; the moteus integrated
  position/velocity controller then runs the requested velocity trajectory.
  Mode 10 should not be described as a distinct protocol “velocity mode”.
  The measured velocity register `0x002` is output-shaft Hz (rev/s), so the
  correct conversions are RPM = Hz × 60 and rad/s = Hz × 2π. Sources:
  https://mjbots.github.io/moteus/guides/control-modes/
  https://mjbots.github.io/moteus/protocol/registers/
- The official register docs also distinguish mode 12 (`zero velocity`) from
  mode 10 position/velocity control; changing the command to mode 12 would
  not be an equivalent way to request a chosen RPM. The documented register
  watchdog requires commands at least every 100 ms by default or enters mode
  11 timeout. Our Cube's refreshed command and watchdog behavior must therefore
  remain explicit and independent of GS graph refresh timing.
- The public independent project has a more reusable measurement approach:
  record each time point as commanded rev/s, measured rev/s, ratio and torque,
  then compare to configuration limits before attributing a speed shortfall
  to voltage or motor capability. For our read-only telemetry investigation,
  the immediate next step is to log poll-cycle/request/reply timestamps and
  overflow/retry counters together; do not clear FIFO on ordinary reads. A
  clearable overflow event is evidence of an overflow only when that status
  bit is observed, and current logs do not yet count such events.
- The official Microchip MCP2518FD datasheet defines `RXOVIF` as the sticky
  “receive FIFO overflow occurred” status flag, cleared by application code.
  The ordinary FIFO not-empty/full flags are separate status. Therefore
  acknowledging the overflow flag is not an instruction to flush queued CAN
  messages; our code should only acknowledge a detected overflow and should
  instrument its count. The current trace cannot establish that overflow is
  causing the intermittent replies. Source:
  https://ww1.microchip.com/downloads/en/DeviceDoc/External-CAN-FD-Controller-with-SPI-Interface-DS20006027B.pdf
- Research did not enable motor output or change the flashed image. Keep the
  3,000 RPM test ceiling and the battery thresholds at warning 22.8 V pack /
  critical 21.0 V pack. Preserve this distinction between public-project
  findings, Cube telemetry evidence and operator visual observations.

## Timestamped telemetry capture and live Ground Station restart — 2026-12-05

- The operator clarified the symptom: each motor plot draws a few lines just
  after launch, then appears blank. The scale remains fixed at ±3,000 RPM as
  requested. No motor command or movement was attempted.
- Temporarily closed the read-only Ground Station, then ran
  `.venv/bin/python tools/usb_motor_feedback_capture.py --port /dev/ttyACM0
  --duration 30 --output chat_outputs/usb_motor_dropout_2026-12-05.jsonl`.
  The probe sent only `GET_CAPABILITIES` and `GET_STATUS`; no actuator command
  was sent. Capture SHA-256:
  `f2695a2d33f9f8abad34fdd725c4d58246c5c3a1c6a00d3e1ee7061300a97160`.
- Received 281 `MOTOR_SPEEDS` packets and 246 `MOTOR_DIAGNOSTICS` packets in
  30.07 seconds. Each wheel had 279 valid speed entries (99.3% of speed
  packets), and all three continued through the final packet. Median sample
  age was 70–72 ms; maximum was 489 ms (below but close to the 500 ms freshness
  limit). Diagnostics showed all three controllers valid, mode 0, fault 0.
  Battery telemetry continued at 24.843 V pack / 4.140 V average per cell;
  warning and critical flags were false. At the end, measured speeds were
  approximately -0.71, +0.78 and -0.46 RPM, so on the fixed ±3,000 RPM plots
  stationary feedback sits almost on the zero line. Raw values and timestamps
  are preserved in the JSONL capture.
- This independent serial capture did **not** reproduce a permanent telemetry
  dropout: the Cube kept publishing valid measurements. It does show the
  samples can approach the 500 ms stale threshold. This does not yet prove the
  Ground Station's rendering path is healthy, because the probe owned serial
  while capturing. Restarted the Ground Station in read-only mode afterward;
  PID 88405 is the only process currently holding `/dev/ttyACM0`. Motor plots
  and command controls remain read-only/disabled.
- Focused motor tests pass 11/11; `git diff --check` passes. The next check is
  to compare what the operator sees in the restarted Control tab with the
  continuously arriving stream. If it still blanks, instrument the Ground
  Station's own receive/render path rather than changing the plot scale or
  assuming the Cube stopped telemetry.

## Fixed-scale reversion and telemetry dropout investigation — 2026-12-05

- The operator clarified that the plots show a few readings immediately after
  startup and then go blank; the core issue is stale/missing motor telemetry,
  not the y-axis scale. Reverted the graphs to the requested fixed ±3,000 RPM
  scale. The earlier automatic-scale experiment is superseded. Sample markers,
  stale gaps and the explicit LIVE/STALE age remain so received feedback can be
  identified without changing the user-selected range.
- The last read-only capture showed 132 `MOTOR_SPEEDS` packets, with about
  50/132 valid values per wheel and the latest packet invalid for all three.
  This confirms sparse feedback but not whether channels stop entirely after
  startup. Next gather a timestamped read-only stream per packet to determine
  when the X/Y/Z channels become stale. Send only `GET_CAPABILITIES` and
  `GET_STATUS`; do not move a wheel.
- No motor check is running and no motor command has been sent.

## RPM graph visibility correction — 2026-12-05

- The operator reported that the Control-tab plots showed no signal. Reviewing
  the graph code confirmed a fixed ±3,000 RPM y-axis and no sample markers; the
  stationary/slow read-only telemetry (near zero, and prior manual-spin data
  around tens of RPM) was compressed against the center line. The one-point
  target series also drew no line, and measured lines bridged long missing-data
  gaps.
- Updated the three graph views experimentally to select a readable symmetric scale from
  ±25 RPM up to the hard ±3,000 RPM plotting bound, draw each valid measured
  sample as a marker, and break measured lines when the interval exceeds the
  0.5-second freshness bound. A single target now renders as a horizontal held
  setpoint; setpoint changes render as steps. The latest measured value/status
  line reports `LIVE` or `STALE <age>` and does not synthesize zero.
- Added graph-model/UI regressions for automatic scaling, visible one-target
  holds, low-speed sample markers, and no line across stale gaps. Focused motor
  suite now passes 11/11; Ground Station Tk/UI suite passes 48/48 when run with
  desktop access. Python compilation and `git diff --check` pass. The first
  sandbox-only UI run skipped all 48 because it had no Tk display; that was
  superseded by the successful desktop-enabled run.
- The currently running GS process was started before this graph correction.
  It has now been restarted from the current local source and is connected in
  read-only USB mode. The agent cannot capture WSLg pixels (`X_GetImage
  BadMatch`), so the operator still needs to confirm the new plots are visible.
  No motor test or command has been sent; keep the physical check on hold.

## Ground Station stale motor-value visibility fix — 2026-12-05

- The operator reported no motor readings in the Ground Station after the
  read-only image refresh and asked to hold the motor check. No movement or
  motor command has been attempted.
- Source review confirmed the GS was receiving independent `MOTOR_SPEEDS`
  messages, but the reusable `MotorTelemetryModel` discarded its last actual
  numeric RPM once the sample age exceeded 0.5 s. Because the live read-only
  capture contains frequent invalid/stale intervals, the display could show a
  dash instead of the most recent measured value.
- Changed the shared Overview/Diagnostics model to retain the last real RPM
  while marking the row `STALE` and showing its age. It remains muted, and
  consumers still see the explicit stale state; this does not relabel old data
  as live. The 20-second Control graph retains only valid received samples and
  labels its current measured reading unavailable/stale when out of date.
- `.venv/bin/python -m unittest Tests.test_motor_speeds -v`: 9/9 passed,
  including a regression that a repeated sample does not refresh its age and
  its real RPM remains visible with state `STALE`. `git diff --check` passed.
- The currently open GS process predates this UI edit. It must be restarted to
  display the change. The Cube is still on the actuator-disabled profile; do
  not run the motor check until the operator explicitly releases the hold and
  feedback reliability is accepted.

## Read-only telemetry image refresh and Ground Station check — 2026-12-05

- The operator's Ubuntu shell confirmed USB JTAG `303a:1001` at
  `/dev/ttyACM0`, and an elevated command session in this environment then
  confirmed access to the same device. The earlier visibility mismatch was
  specific to the sandboxed command session, not a bad cable or bad usbipd
  attachment.
- Before changing flash, read and saved the full 8,388,608-byte flash to
  `chat_outputs/recovery-2026-12-05/cube-flash-before-motor-velocity.bin`.
  SHA-256: `44b3627af3bdf23f5f7aa67f0eb067005fc70338794c7790beaa4271853041c4`.
- Stopped the read-only GS, then flashed **only** the factory app at `0x20000`
  with `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin` (1,172,720
  bytes; SHA-256
  `6b612dc6bcaa07bf6b711be4ca639cef782fba84ce97ee28ceed95acad19b9ae`).
  Esptool write verification and a separate `verify-flash` digest both passed.
  Bootloader, partition table, NVS, OTA metadata and OTA slots were untouched.
  Its profile SHA-256 is
  `a4f5175b3cfa4a82368ac7f2e8567a4a207b031c7f5e990adf8e62f6ab1519bc` and
  keeps both motor command flags false with empty output profiles.
- A 15-second read-only probe sent only `GET_CAPABILITIES` / `GET_STATUS` and
  received 132 `MOTOR_SPEEDS` messages, 24 `MOTOR_DIAGNOSTICS` messages, 133
  each of IMU/MAG/battery samples, and 107 camera chunks. Valid RPM entries:
  X 51/132, Y 50/132, Z 50/132 (about 38%, 38%, 38%). The first diagnostic
  sample had all controllers valid, mode 0, fault 0 and near-zero q-current;
  later latest feedback was stale/invalid. Battery was 24.841 V (4.140 V/cell
  average), warning false, critical false. No motor command was sent.
- Reopened Ground Station on `/dev/ttyACM0` with `--read-only`; the process is
  currently running and owns the serial port. The operator reports that motor
  readings are still not visible, and asked to hold the motor check. No test
  start or RPM command has been sent. A screenshot could not be captured in
  this WSLg display (`X_GetImage BadMatch`); visual display acceptance is not
  claimed.
- The new firmware improves valid feedback from the previous capture's
  28/132, 28/132, 14/132 to about 50/132 on each wheel, but this remains too
  intermittent for the GS's 0.5-second fresh-data requirement. Next: diagnose
  poll scheduling/reply timing and verify GS model freshness behavior while
  leaving actuator flags disabled. Do not start a physical motor check until
  the readings are reliable and the user explicitly confirms readiness beside
  the Cube.

## ESP-IDF target build restored — 2026-12-05

- Restored the ESP-IDF 6.1.1 Python environment under ignored local
  `chat_outputs/idf-tools6.1`; ESP-IDF compiler tools were made available via
  its local `tools` symlink to the existing shared `$HOME/.espressif/tools`
  store. Built the current Cube source for ESP32-S3 using the existing
  read-only three-controller profile. The project's Python `.venv` and tracked
  SDK configuration were left unchanged.
- Target build passed with a 1,172,720-byte app image, below the 2,621,440-byte
  factory-app partition. Image SHA-256:
  `6b612dc6bcaa07bf6b711be4ca639cef782fba84ce97ee28ceed95acad19b9ae`.
  Profile SHA-256:
  `a4f5175b3cfa4a82368ac7f2e8567a4a207b031c7f5e990adf8e62f6ab1519bc`.
- This build uses `enable_three_axis_motor_check=false`,
  `enable_wheel_rpm_control=false`, and empty actuator-output profiles. It is
  only a read-only telemetry image; flashing it would not exercise the newly
  implemented velocity commands. It has not been flashed.
- Windows `usbipd list` reports the ESP32-S3 attached, but this agent's device
  namespace has no `/dev/ttyACM*`, and libusb initialization returns `-99`.
  This is consistent with the Windows USB device being assigned to the WSL VM
  while the agent's isolated execution environment does not receive that device
  node. This agent therefore cannot take the mandatory fresh full-flash backup
  or flash from this session. Check visibility from the user's Ubuntu shell
  separately; Windows `Attached` alone does not demonstrate visibility inside
  this execution namespace.
- Physical motor test remains unready for a separate reason: the selected
  profile still contains a conflicting/unverified three-CS/three-bus mapping,
  and the supplied design drawing instead documents one MCP2518FD at CS GPIO3
  and INT GPIO4. Feedback history is intermittent. The 3,000 RPM command guard
  is software-side and the measured-speed abort only operates when a sample
  arrives. There is no verified between-sample hardware speed clamp. Preserve
  the last successfully flashed read-only image until those items and rollback
  backup are established; do not call this read-only build the motor image.

The immediately preceding “ESP-IDF target build could not start” note below is
superseded by this successful build record; the earlier statement remains as
the historical state before restoring the ignored tool environment.

## Runtime-adjustable motor feedback stale window — 2026-12-05 11:13 UTC

- The operator chose to control both the Ground Station stale/abort window and
  the Cube-local motor stop/inhibit window. Added the setting below the Wheel Z
  RPM plot in Control. It is labelled as the RPM-check window to distinguish it
  from the separate one-shot motor-pulse profile.
- Added ICD 0.7 commands `GET_MOTOR_FEEDBACK_TIMEOUT` and
  `SET_MOTOR_FEEDBACK_TIMEOUT`, plus a Cube `MOTOR_FEEDBACK_TIMEOUT_STATUS`
  readback. The command is advertised only when direct wheel-RPM control and
  both timeout handlers are configured. The GS reads the active value on
  connection and updates its motor LIVE/STALE labels, plot-gap rendering and
  timed-run checks only after Cube readback.
- The supported range is 100–1500 ms; the firmware profile defaults to 500 ms.
  The value is volatile and resets on reboot. Setting it is rejected while a
  direct/sequential check is active or stopping, during critical battery lock,
  after a direct-path latched fault, or while link loss is latched. Firmware
  updates both the MotorPoller speed/diagnostics validity window and its
  direct/sequential motor-check stale STOP logic; it does not change moteus's
  own watchdog or the host lease. Longer values delay the Cube's stale-feedback
  stop, so the control is explicitly explained in the GS.
- Added strict payload/status validation and tests for the 100–1500 ms bounds,
  GET/SET/readback semantics, GS freshness model updates, idle-only update rule,
  and MotorPoller applying a changed age threshold.
- Validation on the local host: CMake configure/build succeeded; all 82 CTest
  cases passed; Python unittest discovery ran 491 tests (86 skipped by their
  existing opt-in environment gates), all passed; `compileall` for GS/shared
  Python passed. Four focused CTest reruns for session, runtime, motor-check and
  motor-check-runtime also passed.
- No image was built for ESP-IDF, flashed or sent to the Cube during this
  change; no motor commands were sent. The currently reported Cube image is
  still outputs-disabled and does not advertise these new timeout commands.
  The new control therefore remains disabled until a separately reviewed
  command-enabled image is built and flashed. The existing required hardware
  gates (verified output mapping, limits and stop path) still apply; accepting
  the current Z idle readings does not itself verify those items. No serial
  owner was opened or stopped.
- Next safe action: review the generated diff and obtain/confirm the missing
  command-enabled motor profile evidence. Then build the ESP-IDF image, take and
  hash a fresh full-flash backup before any flash, read back the advertised
  timeout/current configuration, and only then return to the supervised
  countdown procedure. The user's selected runtime timeout is not assumed;
  choose and read it back in the GS before any physical run.

## Velocity-mode commissioning and per-wheel readout recovery — 2026-12-05

- The three-axis sequencer now sends moteus position-mode velocity targets
  (mode 10), one wheel at a time for the existing one-second slot. Its input
  percentage is currently retained under the legacy wire field name
  `power_percent`, but now explicitly means a percentage of the reviewed RPM
  ceiling, not PWM or torque. At a 3,000 RPM ceiling, 10% requests 300 RPM.
  The existing per-controller torque bound, acceleration bound, watchdog,
  feedback checks, stop sequence, 3,000 RPM target cap and measured-speed
  feedback abort at 3,000 RPM remain in force. The feedback check is an abort
  after a sample arrives, not an independent between-sample hardware clamp.
  The sequential check's existing maximum of 50% means up to
  1,500 RPM; direct `SET_WHEEL_RPM` remains the explicit RPM interface.
- The runtime now exposes the sequential check only when its reviewed velocity
  profile is enabled. The Ground Station labels the check as speed percentage
  of the RPM ceiling. The pure torque-mode encoder remains available in source
  but is marked reserved for future work; it is not the mode used by the
  three-axis check. The separate one-shot current-mode feature is unchanged.
- Motor-poll recovery now retries only controller slots that missed their
  response. X/Y samples received in a cycle are no longer discarded or
  needlessly requeried because Z missed its reply. The existing per-wheel
  timestamp and stale/unavailable behavior remains; no stale sample is
  presented as zero or as a new measurement. This reduces unnecessary gaps
  but cannot repair missing replies caused by unverified wiring, timing or a
  controller-side problem.
- Host build succeeded. The full native CTest suite passed 82/82 and the full
  Python suite passed 467 tests with 86 skipped. Focused native CTest passed 5/5 (`control.runtime`,
  `control.motor_check`, `control.motor_check_runtime`,
  `control.single_motor_pulse`, `control.single_motor_pulse_runtime`), and the
  Ground Station motor telemetry suite passed 9/9. `git diff --check` passed.
- ESP-IDF target build was attempted using the project-local IDF 6.1 checkout,
  but could not start: its expected Python environment
  `$HOME/.espressif/python_env/idf6.1_py3.14_env/bin/python` is missing,
  so `export.sh` did not provide `idf.py`. The project's `.venv` was left
  untouched. Hardware build/flash verification remains outstanding.
  These are software-only results; no Cube was flashed and no motor command
  was sent. The existing read-only flashed image still has actuator output
  disabled. The candidate physical CAN map and velocity bounds remain gated
  on profile review and fresh full-flash backup before any flash.
- Follow-up contract cleanup: replace the legacy `power_percent` and
  `motor_check_power_percent` wire/capability names with explicit
  `speed_percent` names in a versioned ICD change, without breaking older
  Ground Stations. Torque-mode PID/control is future work and must stay
  separate from this direct velocity commissioning path.

Motor-control objectives and the 2026-12-04 STOP/coast-down requirement are
maintained in [`MOTOR_CONTROL_OBJECTIVES.md`](MOTOR_CONTROL_OBJECTIVES.md).

## Current state

Development branch: `feature/usb-three-axis-motor-check`. Snapshot tag unchanged;
no GitHub operation performed. On 2026-12-04, WSL enumerated the attached
ESP32-S3 as `/dev/ttyACM0`. After a fresh 8 MB full-flash backup, the
motor-output-disabled read-only three-controller telemetry image was written
to factory app offset `0x20000`; esptool verified the image hash and the app
booted. IMU, MAG, camera and battery telemetry are live. Battery telemetry is
currently about 24.96–25.00 V pack (4.16 V/cell average), warning/critical
false. Read-only motor feedback has intermittently included all three
controllers, but is not yet repeatable enough for any motor command test. The
Ground Station was started in read-only mode; the separate hardware capture
below is the authoritative telemetry record. No wheel command has been sent.

## Read-only motor telemetry flash and five-session recheck — 2026-12-04

- Fresh pre-flash 8 MB backup:
  `chat_outputs/recovery-2026-12-04/cube-flash-before-readonly-motor-telemetry.bin`,
  8,388,608 bytes, SHA-256
  `c9a551dc53d17febdd641f0620fda8db65a3214745b6dbbe3dead617b94dd69d`.
  The existing boot selection was erased OTA metadata, so the bootloader chose
  the factory app. The partition table, bootloader, NVS, OTA metadata and OTA
  slots were not written.
- Flashed only the app at `0x20000`:
  `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin`, 1,172,912 bytes,
  SHA-256
  `d2741fe39106387082ad87acb5193e5142c01089ed0f7cba8fc1f50e836d3154`.
  Esptool write verification passed. ROM output confirmed `Defaulting to factory
  image` and `Loaded app from partition at offset 0x20000`.
- The profile enables CAN read/query polling, sensors, camera and battery
  telemetry. `enable_three_axis_motor_check=false`,
  `enable_wheel_rpm_control=false`, and every actuator output profile is
  default-empty. The advertised capability list contains no motor-start or
  wheel-RPM command. No motor command was sent; the probe sent only
  `GET_CAPABILITIES` and `GET_STATUS`.
- Five approximately 15-second read-only sessions produced these valid RPM
  sample counts (X/Y/Z, out of about 132–133 frames per axis):
  `0/0/0`, `14/14/5`, `16/16/7`, `45/45/38`, `22/22/10`. One session reported
  `controller_valid=[true,true,true]`, all modes 0 and all faults 0. Other
  sessions had missing or stale feedback; the newest sample was often invalid.
  This proves that the candidate profile can receive responses from all three
  controller slots, but also proves the receive path is intermittent. Do not
  enable motor output or treat the mapping/timing as commissioned.
- IMU and MAG each produced 132–133 samples per session; camera chunks advanced
  throughout the 15-second captures. Battery samples after the operator
  connected the pack ranged 24.958–24.995 V, or 4.160–4.166 V/cell average;
  `low_warning=false` and `critical_shutdown=false`. Earlier 7.5255 V telemetry
  was the USB-only state with the battery disconnected, as clarified by the
  operator; it was not a steady-state or calibration result. The earlier demo
  firmware had reported about 24.74–24.77 V with the battery connected. Do not
  change ADC gain without a simultaneous independent pack-voltage reference.
- Valid controller diagnostics showed idle mode 0, fault 0, near-zero speed and
  q-current, and about 23.7–24.2 V controller input. The supplied SPI status
  fields still do not identify the three MCP devices. The combined profile
  (SPI 7/8/9, CS 2/3/4, one node per bus, shared 40 MHz) remains a candidate;
  intermittent replies do not verify its physical pin or clock configuration.
- A Ground Station session was opened in USB `--read-only` mode and later
  closed briefly to release the port for the repeated probe captures. A local
  screenshot could not be captured from this WSL display, so visual popup
  rendering is not claimed from this run. The critical battery alert was not
  expected while the connected-pack voltage was above 21 V.
- The host build and full native CTest passed 82/82 after correcting a float
  rounding edge in the velocity encoder: converting a target such as 900 RPM
  through `2*pi` could round the target float above a trajectory limit that
  had been rounded down, falsely rejecting the Y-wheel command before CAN send.
  The regression test now accepts the simulated Y-wheel target; this is host
  evidence only and does not enable physical output.
- No wheel was driven and no buzzer test was requested in this run. The Cube
  remained awake; low-battery deep sleep remains prohibited.

## Control tab layout correction — 2026-12-04

- The PID sliders were still being created, but the Control tab exceeded the
  window's visible height; its non-scrollable layout pushed lower content off
  screen. I made the tab scrollable and placed PID tuning at the upper left and
  three wide RPM plots in a vertical stack at the upper right. Mission controls
  and camera remain available below; the three-motor check is now in its own
  full-width card.
- Fixed a composition bug where reusing the `body` variable put
  `MotorTestPanel` inside the RPM card and left the separate MOTOR CHECK card
  empty.
- Added a GUI regression asserting that PID and RPM panels exist, X/Y/Z plots
  occupy successive rows, and motor check has its own parent container.
  `PYTHONPATH=Tests:. .venv/bin/python -m unittest test_ground_station_app -v`
  passed 47/47 with the Tk display enabled. Python compile and `git diff
  --check` also passed.
- The read-only Ground Station was reopened after the edit so the operator can
  view live telemetry. No serial write or motor command was made by the UI
  tests. Because all panels exceed the height of a short display when expanded,
  the Control tab provides a vertical scrollbar; PID and RPM are the first
  visible sections.

## Deep-sleep removal and next motor-check image — 2026-12-04

- The active ESP runtime has no `esp_deep_sleep_start`, `esp_light_sleep_start`,
  or ESP sleep-enable path. Critical battery behavior is an awake actuator
  inhibit and telemetry response. Third-party MCP2518FD vendor sleep APIs are
  unrelated and are not called by the Cube runtime.
- Fresh pre-recovery full-flash backup:
  `chat_outputs/recovery-2026-12-04/cube-flash-before-nosleep-recovery.bin`,
  8,388,608 bytes, SHA-256
  `e31fdc7e1cdd4a4f78d5744d1210d93e00ff9c7fb1550f9ebd77fe8e39e7a1fc`.
- Recovery app written at `0x20000`:
  `chat_outputs/buzzer-audio-safe-build/cube_adcs.bin`, 1,171,968 bytes,
  SHA-256 `cca64626235faa3f19c47e1b7caebe0a01cd5419d22133f731649770e118f7da`.
  A readback of `0x20000..0x13e200` has the same SHA-256. It has the calibrated
  battery gain `1.8459822`, no boot SOS, and motors/sensors disabled.
- Esptool write verification succeeded. A read-only TMTC probe then received
  ROM output `boot:0x1 (DOWNLOAD(USB/UART0))` and `waiting for download`, with
  no TMTC packets. `esptool run` with hardware reset returned to download mode;
  the software-reset option is unsupported on ESP32-S3. This shows the app has
  not booted; it does not mean the sleep call remains in source. Release any
  held BOOT strap and reset/power-cycle with GPIO0 high to start the app.
- Prepared a next-stage, read-only three-wheel feedback image:
  profile `chat_outputs/usb-motor-check-readonly/board_profile.hpp`, image
  `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin`, 1,172,928 bytes,
  SHA-256 `f0bb3d21acff49f2ea02dc3b62eca14586445b62567314666cb105907b6c8fa8`.
  ESP-IDF 6.1.1 target build passed and the image fits the 0x280000 factory
  partition. It enables X/Y/Z read-only feedback with timeout retry, IMU/MAG,
  camera, and calibrated battery telemetry. Every actuator path remains
  disabled: `enable_three_axis_motor_check=false`, RPM control false, and all
  output profiles default-empty. It cannot spin a wheel.
- The read-only profile uses SPI GPIO7/8/9, candidate CS GPIO2/3/4, one node 1
  on each bus, shared 40 MHz clock, and 1/5 Mbit/s CAN. The CS set comes from
  the colleague demo boot log while the SPI signal set comes from the current
  board baseline; this combined map and per-module clock assignment remain
  unverified. The earlier USB candidate produced complete three-wheel feedback
  in only 2 of 5 sessions, so live reliability must be retested before enabling
  commands.
- Motor-check implementation status: the C++ sequencer, USB/TMTC plumbing,
  independent motor speed telemetry, Ground Station shared model/panels, and
  critical battery interlocks are implemented. The latest native CTest run
  passed 82/82. This is host/software evidence only. The physical Wheel X
  movement previously observed was through the colleague Wi-Fi image, not this
  USB motor-check code. The required 3,000 RPM ceiling, current/voltage profile,
  fresh feedback, physical stop/coast-down confirmation, and repeatable
  three-controller mapping still gate a motor-enabled image.
- No image was flashed after the recovery image; the read-only three-wheel
  candidate is prepared but not flashed. No motor command was sent. Before a
  supervised motion test, build a reviewed actuator profile that can enforce
  the hard speed/current limits, re-read and verify a fresh full backup, ensure
  the Cube has booted, and give the operator the required named countdown.

Earlier read-only Cube evidence (2026-12-03): 8 MB ESP32-S3 rev 0.2; active
slot `ota_0`, project `cubo`, version `9a1c297-dirty`, built 2026-11-16 11:15:51.
A full read-only flash backup from that prior state is under ignored
`chat_outputs/usb-motor-backup/` and verified by SHA-256
`c54bfed2bdb2cd139e76eb5682dc0e1de7230001417b04f9564521c5a9e3aae8`.

Completed in source so far:
- Added strict Python MOTOR_SPEEDS payload validation and a shared motor model.
- Added independent C++ MOTOR_SPEEDS publication before the attitude validity
  return and reserved MOTOR_SPEEDS/MOTOR_DIAGNOSTICS in the command direction.
- Added reusable compact/detailed motor view instances in Overview and Cube
  Diagnostics and routed validated messages into one model.
- Added a shared GS controller for pending start/abort and Cube-confirmed
  completion. Changed Cube abort so `ABORTED` follows fresh idle feedback;
  missing stop feedback becomes a stop fault.
- Corrected the Cube link-loss path to keep polling idle feedback after issuing
  stops, and made repeated disconnect notifications leave the stop timer intact.
- Fault stops now send all-stop, wait for fresh idle feedback when possible,
  retain the original fault reason, and separately report an unconfirmed stop.
  A reviewed coast-down timeout is distinct from active feedback freshness;
  it defaults to zero in the physical profile and therefore keeps output off.
- Extracted the ESP motor-check command/task adapter to
  `src/features/motor_check/motor_check_runtime.cpp` and its matching header;
  `esp_runtime.cpp` now only composes it with the existing locks, CAN sender,
  snapshot feedback callback and link-loss latch. No second CAN reader was added.
- Detailed diagnostics now expose separate speed/current receive ages and an
  explicit unavailable CAN-health column. Axis/node/bus remain unavailable
  because no physical mapping has been verified. SIMULATED speed is labeled.
- The Overview tab now scrolls vertically at its 1240x800 minimum size, so the
  body-rate, wheel and command cards remain accessible below the new motor card.
- Updated the canonical ICD, synchronized annex, example frame, feature
  inventories, design report and Ground Station file map. The MCP scratch
  diagnostic now saves the original word, tests a pattern, restores it, and
  verifies restoration; failure stages and both readbacks are sent in
  `SENSOR_STATUS`.
- Preserved the existing hardware output gates.

Checks performed:
- `.venv` imports serial/Pillow successfully.
- Native CMake build with current changes passed. The extracted ESP adapter
  also compiles in the host test harness using FreeRTOS type stubs; the harness
  checks start, link loss, stop confirmation, feedback timeout and lock release.
- Existing 8 sensor telemetry Python tests passed.
- Full Python suite: 439 tests passed, 83 skipped. Focused controller/model
  tests pass; native TMTC, motor-check, runtime and Python interop checks pass.
- Full native CTest after the extraction and stop changes: 80/80 passed.
  Full Python suite after the model changes: 439 passed, 83 skipped. The skips
  are existing optional/environment-dependent checks, not physical acceptance.
- After subsequent Ground Station controller/input validation edits, focused
  motor Python tests pass: 14/14. Native sequencer and extracted adapter tests
  pass: 2/2; the full suites above predate only these narrow UI refinements.
- `git diff --check` passed; the protocol annex was regenerated from the ICD.
- The ESP runtime change was built with ESP-IDF 6.1.1. The only
  discovered checkout at the start of this work was an incomplete external
  v5.3.5 installation. A clean project-local ESP-IDF 6.1.1 checkout was then
  installed under ignored `chat_outputs/toolchains/esp-idf-v6.1`; the external
  installation was left untouched. Its complete ESP32-S3 build finished at
  `chat_outputs/usb-motor-idf/cube_adcs.bin` (2026-12-03). SHA-256:
  `4ffaf44ff7435609f9d3ba9de5ea633b6daaf38c8a0b63afc0a638256e3f6332`.
  Build used ESP-IDF v6.1.1, target `esp32s3`,
  `ADCS_ENABLE_RUNTIME=ON`, default profile header, FreeRTOS 1000 Hz, and a
  generated sdkconfig under chat_outputs. The normal profile leaves motor
  `read_motors` false and motor mapping/stop-confirmation verification
  false/zero, so this build does not publish live motor feedback and cannot
  enable output. It proves target compilation only; a reviewed local profile is
  required before live motor telemetry can be exercised. Binary size 0x1197f0;
  app partition 0x280000.
- Disconnected GUI inspections at 1440x940 and 1240x800 show the Overview card
  directly below attitude, readable older cards via scrolling, and the detailed
  diagnostics table with horizontal scrolling. No live values were shown.
- Windows `usbipd list` showed BUSID 1-1 Shared; the operator attached it with
  `usbipd attach --wsl --busid 1-1`. With device access, WSL now sees
  `303a:1001` at `/dev/ttyACM0`. No serial open or live telemetry check has yet
  been performed in this phase.
- Final host checks after the MCP read/write/restore change: CTest 80/80;
  full Python suite 439 passed, 83 skipped; focused sensor telemetry 8/8; and
  the full host build succeeded. The ESP-IDF 6.1.1 probe-profile build also
  succeeded; exact configuration and hashes follow below.

Software work is complete. Remaining acceptance needs a read-only MCP hardware
probe, live MOTOR_SPEEDS/MOTOR_DIAGNOSTICS from a configured real CAN map, and
bounded physical motor checks.

Hardware gates remain open: MCP register values and RAM scratch readback have
not yet been verified on the live Cube; node/axis mapping and controller
configuration are unknown; the 12 V motor-output envelope is unresolved. A
fresh full-flash rollback image is now available. No physical motor check is
authorized by software changes alone.

Next action: resolve the actual controller node/bus and physical wheel mapping,
controller configuration, and enforceable 12 V motor-output limit before
preparing a motor-enabled image or issuing any motor command.

## Live USB Ground Station check (2026-12-03)

- Operator approved opening the Ground Station over USB for read-only
  inspection. After the backup, the GUI was reopened and is running as PID 312218 with
  `.venv/bin/python -m Ground_Station.ground_station --transport serial
  --serial-port /dev/ttyACM0 --auto-connect`.
- Elevated WSL inspection confirmed the ESP32 USB JTAG/serial device is present
  (`303a:1001`, Bus 001 Device 004), `/dev/ttyACM0` exists, and the Ground
  Station process has `/dev/ttyACM0` open (process FD 7). This confirms serial
  transport attachment/open only; it does not prove that telemetry packets or
  motor-speed measurements are arriving.
- Screen capture could not be collected from this WSL Wayland session: `xwd`
  failed with `BadMatch` on the compositor surface. The isolated shell could
  not access the display or USB device. Therefore no visual claim about live
  IMU, camera, battery, debug, or motor readings is recorded here.
- No flash or motor command was issued during this inspection. The Cube may
  reset when the Ground Station opens USB serial.
- Source audit confirms `MOTOR_SPEEDS` is serialized before the early return
  for invalid attitude, but its wheel samples come from the runtime snapshot.
  The ESP profile installs the hardware motor poller only when `read_motors`
  is true, the CAN buses initialize, and the motor feedback map is configured.
  The default profile and the existing sensor-capture profile both leave
  `read_motors` false. Enabling it requires real CAN timing/oscillator settings
  and verified `(bus, node)` addresses; it cannot safely be inferred from the
  number of wheels or the one-MCP board drawing.
- Repeated the requested host checks after reviewing the current tree:
  motor Python tests 14/14 passed; sensor telemetry 8/8 passed; control command
  tests 41 passed with 2 optional network checks skipped; full Python suite 439
  passed with 83 existing optional/environment-dependent skips; CTest 80/80
  passed; and `cmake --build chat_outputs/usb-motor-host --parallel` succeeded.
  `python3 tools/sync_report_icd_annex.py` completed successfully. These checks
  verify host behavior only and do not satisfy physical motor acceptance.
- `git diff --check` passes after the progress update. Work remains local on the
  feature branch; no GitHub operation, tag change, firmware flash, or motor
  command has occurred.

## Read-only flash backup and image identification (2026-12-03)

- The read-only Ground Station was gracefully closed to give esptool exclusive
  access to `/dev/ttyACM0`, then reopened after the backup. No firmware write
  or motor command was made.
- `esptool v5.7.0 flash-id` identified an ESP32-S3 rev 0.2 with 8 MB flash.
  `read-flash 0 0x800000` produced the full 8,388,608-byte backup at
  `chat_outputs/usb-motor-backup/cube-flash-2026-12-03.bin` (ignored local
  output). SHA-256:
  `c54bfed2bdb2cd139e76eb5682dc0e1de7230001417b04f9564521c5a9e3aae8`.
- The partition-table parser verified the captured table: factory at `0x20000`,
  `ota_0` at `0x2a0000`, and `ota_1` at `0x520000`, each 2560 KiB. OTA data
  begins with sequence 2 in the first record and the second record is erased,
  selecting `ota_0`. Its app image validates and identifies as project `cubo`,
  version `9a1c297-dirty`, built Nov 16 2026 11:15:51 with ESP-IDF v6.1.
- The active `ota_0` application does not byte-match this task's
  `cube_adcs.bin` (built hash `4ffaf44ff7435609f9d3ba9de5ea633b6daaf38c8a0b63afc0a638256e3f6332`).
  Therefore the Cube is not running the just-built source. The build remains
  default-profile, with motor polling and output disabled.
- The inactive factory image identifies as `cube_adcs` 0.3.0-control built
  Dec 1 2026 01:17:35; inactive `ota_1` identifies as the same project/version
  built Dec 2 2026 17:43:54. Offline string inspection finds `MOTOR_CHECK_START`,
  `MOTOR_DIAGNOSTICS`, and `SENSOR_STATUS` in those images, but no
  `MOTOR_SPEEDS` message identifier. They predate this independent-speed
  telemetry change and are not substitutes for the new image's acceptance.
- The captured partition table's MD5 verifies. Full flash restoration has not
  been tested. Preserve the backup file and hash before any future flash.
- The ESP-IDF checkout's Python environment under `~/.espressif` is currently
  missing, so its `export.sh` could not activate esptool. To avoid modifying
  the retained project `.venv`, esptool was installed in the ignored
  `chat_outputs/usb-motor-esptool-venv` for the backup operation.

Next action: obtain a user-visible confirmation or an approved screenshot of
the Ground Station's telemetry state while this session is open. Do not query
the serial device from a second process while the Ground Station owns it. The
software and host tests are complete, and a verified-size local flash backup is
now available, but live motor feedback remains unverified. To enable read-only
motor feedback, repair/verify the MCP SPI read path, establish CAN timing and
perform read-only controller discovery, then record the three physical
wheel-to-node relationships. Before flashing, present the target image/profile,
all offsets and the backup/restore procedure for operator readiness. Physical
actuation additionally remains gated by the 12 V motor-output envelope and
verified stop/controller settings listed above.

## Per-controller partial telemetry update (2026-12-03)

See `USB_SINGLE_MOTOR_PULSE_PROGRESS.md`, “Independent controller telemetry
iteration”. The current software publishes each controller’s real speed,
diagnostic fields, timestamp and validity independently after a timeout/retry;
the aggregate control feedback remains all-three-and-fresh. The updated
output-disabled ESP-IDF 6.1.1 image is
`chat_outputs/usb-motor-idf/cube_adcs.bin`, SHA-256
`352d17666bca9a7194a9ed0268f1b1cbfd18b36338b1f236965eec1f74a8f2a4`.
Native CTest passed 82/82; project-venv Python unittest passed 449 tests with
84 skipped. No flash or motor command was sent. The Cube is not currently
available in WSL, and all physical controller, mapping, and output-envelope
gates remain open.

The current goal handoff further records five 15-second sessions on the
read-only retry image with 4, 9, 1, 5, and 0 complete three-controller samples
out of roughly 129–133 polls each. The new build using the same profile adds
per-controller telemetry, so a later repeat can reveal which slots answer.
Image/hash, profile, historical backup verification, and the requirement for
a fresh backup before any flash are recorded in
`USB_SINGLE_MOTOR_PULSE_PROGRESS.md`. This new image is unflashed and
output-disabled.

## Prepared read-only MCP diagnostic image (2026-12-03)

Profile: `chat_outputs/usb-motor-probe/board_profile.hpp` (ignored local file).
It enables raw IMU/MAG and camera telemetry, disables battery monitoring and
the buzzer, leaves `read_motors=false`, and enables the MCP register/RAM
diagnostic only. SPI is the diagram's SCK/MISO/MOSI GPIO 7/8/9, CS GPIO3,
100 kHz, mode 3. This runs the repaired save-pattern-read-restore-read probe;
CAN is not initialized and no CAN frame or motor command is sent.

Build command, using the checked-in ignored ESP-IDF 6.1.1 toolchain and its
local Python environment:

```bash
export IDF_TOOLS_PATH="$PWD/chat_outputs/toolchains/esp-idf-v6.1/chat_outputs/toolchains/espressif-tools"
source chat_outputs/toolchains/esp-idf-v6.1/export.sh
idf.py -C Cube_Firmware -B chat_outputs/usb-motor-probe-build \
  -DIDF_TARGET=esp32s3 \
  -DSDKCONFIG="$PWD/chat_outputs/usb-motor-idf/sdkconfig" \
  -DADCS_ENABLE_RUNTIME=ON \
  -DADCS_RUNTIME_PROFILE_HEADER="$PWD/chat_outputs/usb-motor-probe/board_profile.hpp" \
  build
```

Build result: app image `chat_outputs/usb-motor-probe-build/cube_adcs.bin`,
1,153,904 bytes (`0x119b70`), SHA-256
`ea9519f9155d75d07057540653a9aa3e896e59b62d9b92bae7a53709d3deeb50`.
It fits the existing 0x280000-byte factory partition. The generated partition
table is byte-identical to the verified table read from the Cube. The flash
plan deliberately writes only OTA metadata and the factory app; it preserves
the bootloader, partition table, NVS, and both OTA app slots:

```bash
chat_outputs/usb-motor-esptool-venv/bin/python -m esptool \
  --chip esp32s3 --port /dev/ttyACM0 --baud 460800 write-flash \
  --flash-mode dio --flash-size 8MB --flash-freq 80m \
  0xf000 chat_outputs/usb-motor-probe-build/ota_data_initial.bin \
  0x20000 chat_outputs/usb-motor-probe-build/cube_adcs.bin
```

Rollback command restores the captured OTA selector and factory app, which
selects the original `ota_0` (`cubo`) app; bootloader, partition table, NVS and
OTA slots remain untouched by the probe flash:

```bash
chat_outputs/usb-motor-esptool-venv/bin/python -m esptool \
  --chip esp32s3 --port /dev/ttyACM0 --baud 460800 write-flash \
  --flash-mode dio --flash-size 8MB --flash-freq 80m \
  0xf000 chat_outputs/usb-motor-backup/otadata.bin \
  0x20000 chat_outputs/usb-motor-backup/factory.bin
```

The probe and rollback commands were prepared before the probe flash. The full
8 MB backup remains at `chat_outputs/usb-motor-backup/cube-flash-2026-12-03.bin`
(SHA-256 `c54bfed2bdb2cd139e76eb5682dc0e1de7230001417b04f9564521c5a9e3aae8`).
The captured factory image hash is
`b4e4b688e94b865850bdffda910096c9c1c5fbad4c790aa2000ac3ea708d1324`; captured
OTA metadata hash is
`71678d8929e5fbe9562f7f7f0aa7c97496f53528af2d50adb5ce7378c5ff903b`.

The operator authorized Cube actions within reason. The diagnostic image is
not the final motor-test image and does not resolve node mapping, controller
limits, or the 12 V motor-output constraint.

## Ground Station reopened (2026-12-03)

After the flash backup review, the prior Ground Station process had exited.
The previously approved read-only USB session was reopened at 02:06 UTC; PID
399689 has `/dev/ttyACM0` open as FD 7. No flash or motor command was made.
Wayland capture remains unavailable, so live values still require operator
visual confirmation or an uploaded screenshot.

## Probe flash and receive-only hardware check (2026-12-03)

- The first flash attempt failed before writing because the prior GS process
  still held `/dev/ttyACM0` (PID 399689, FD 7). After closing that process,
  esptool v5.7.0 connected to ESP32-S3 rev 0.2 and wrote OTA metadata at
  `0xf000` plus the diagnostic app at `0x20000`. Both write verifications
  passed. The probe app SHA-256 is
  `ea9519f9155d75d07057540653a9aa3e896e59b62d9b92bae7a53709d3deeb50`.
- The flashed profile has `read_motors=false`, `probe_mcp_spi=true`,
  `read_battery=false` (buzzer inactive), and all motor-output review flags
  false. Its source comment and runtime gates state that the MCP register/RAM
  probe does not initialize CAN or transmit CAN frames.
- A receive-only 8-second serial capture used the same 115200 baud and DTR/RTS
  low behavior as the GS transport; it sent no commands. It received 63 each
  of `IMU_DATA`, `MAG_DATA`, and `MOTOR_SPEEDS`, 7 `SENSOR_STATUS`, 7
  `LINK_STATUS`, and 39 `CAMERA_FRAME_CHUNK` records. Example IMU and MAG
  records contained finite readings; camera chunks had frame IDs, dimensions,
  and JPEG payloads.
- The sampled `SENSOR_STATUS` reports IMU and magnetometer initialized, zero
  bus errors, and nonzero sample counters. Both MPU probes were reported; the
  responding `0x69` probe returned WHO_AM_I `112` (`0x70`), while `0x68`
  returned `255` (not responding). MCP SPI reported status `1` and RAM
  test/restore status `1`; both readbacks matched at `2774154435` (`0xa54c6fc3`).
  This is evidence for the configured SPI access and scratch restore on this
  image, not independent validation of MCP register semantics or CAN output.
- `MOTOR_SPEEDS` was present at the expected 10 Hz with source `HARDWARE`,
  wheel indices `[1,2,3]`, and all three samples explicitly invalid/null.
  That is the expected safe behavior with motor polling disabled; it is not
  measured motor speed.
- The read-only capture establishes actual Cube-to-host TMTC data after the
  flash. Afterward the Ground Station was reopened in explicit query-only mode
  (`--read-only`); current PID 555589 has `/dev/ttyACM0` open as FD 7. That mode
  allows only capability/status/preset/source queries and blocks calibration
  uploads, telemetry-setting writes, motor-start commands and arbitrary manual
  sends. The live window is open, but compositor capture remains unavailable,
  so a visual claim about the displayed values is not recorded. No motor-start
  command has been issued and no motor has been spun.
- The USB device is currently expected at `/dev/ttyACM0`; privileged inspection
  confirmed it before the probe. Recheck device presence and only one open
  serial owner before the next GS/esptool operation.
- Passed a captured live `MOTOR_SPEEDS` payload through the GS validator and
  shared model: all three rows remained `NO DATA` with `rpm=None`, rather than
  being displayed as zero RPM. Current host CMake rebuild succeeded and CTest
  passed 80/80 after the implementation and documentation updates.
- Decoded the observed `OSC=0x460` against Microchip's register definition:
  `OSCRDY` (bit 10) is set, `CLKODIV=11` (divide-by-10), `SCLKDIV=0` (divide
  by 1), and PLL is not enabled. This confirms the MCP reports a stable clock
  after reset; it does **not** identify the external crystal/clock frequency
  required to set the CAN timing calculation. The oscillator part/marking or
  a board schematic is still needed. The MCP data sheet documents these fields:
  [OSC register](https://ww1.microchip.com/downloads/aemDocuments/documents/OTH/ProductDocuments/DataSheets/External-CAN-FD-Controller-with-SPI-Interface-DS20006027B.pdf#page=16).
- The project and old-binary evidence use 1 Mbps arbitration / 5 Mbps data;
  moteus documents this as its default CAN-FD rate, while noting that poor
  electrical performance may require 1 Mbps for both phases. Keep CAN disabled
  until the fitted transceiver/termination and intended profile are known.
  [moteus CAN-FD rate note](https://blog.mjbots.com/2024/05/16/optimizing-moteus-command-rate/).
- Audited all local branches and references for another installed board profile
  or controller configuration. Only the intentionally unconfigured example
  profile and historical recovered-firmware map are present; no per-wheel
  current settings, motor-controller exports, MCP input-frequency marking,
  or verified current bus/node-to-wheel map is recorded locally.
- Remaining physical acceptance gates: identify CAN bus and controller node
  IDs, verify wheel-to-axis mapping and controller firmware/settings, and
  enforce the user-supplied 12 V motor phase-voltage ceiling and 5 A continuous
  current basis. Source already caps check current at 2.5 A; however the
  current-mode command and observed battery input do not prove a 12 V phase
  clamp. Read and verify each controller's `servo.max_voltage`, current,
  velocity and thermal configuration or establish another independently
  validated enforcement mechanism. Only then build a motor-enabled profile
  and conduct the bounded Cube-side check through the GS.
- Added `--read-only` to the GS for safe hardware inspection. Query commands
  remain available; all other TMTC writes are blocked centrally, including
  automatic calibration/telemetry changes and manually entered messages.
  The window title marks the mode. The full Tk UI test module passes 46/46,
  including a test that verifies read-only query allowance and blocks control,
  calibration and motor-start sends. An exact-wire assertion was also updated
  to match the integer percentage value actually sent by the slider.
- Re-ran the full Python suite after these edits: 440 passed, 38 optional
  network tests skipped. Focused results were MOTOR_SPEEDS/model 5/5, sensor
  telemetry 8/8, control command suite 41 passed/2 optional network checks
  skipped, and full Ground Station Tk tests 46/46. A direct `unittest` module
  invocation for control commands first failed due to a test import path; the
  repository-supported discovery command passed.

## Goal resume revalidation (2026-12-03)

- Re-read the complete USB motor-check specification and this progress record
  before continuing. The worktree remains on
  `feature/usb-three-axis-motor-check`; no GitHub operation, tag change, flash,
  or motor command was made.
- Current device access is unavailable in this WSL session: `lsusb -d
  303a:1001` reports libusb initialization error `-99`, `/dev/ttyACM*` does
  not exist, and no Ground Station or esptool process is running. Therefore no
  new live Cube observation could be collected.
- Re-ran focused motor tests:
  `.venv/bin/python -m unittest discover -s Tests -p 'test_motor*.py'` —
  14/14 passed.
- Re-ran the complete repository Python suite:
  `.venv/bin/python -m unittest discover -s Tests -p 'test_*.py'` —
  440 passed, 84 skipped (optional/environment-dependent tests).
- Rebuilt the native host targets and ran CTest:
  `cmake --build chat_outputs/usb-motor-host --parallel` and
  `ctest --test-dir chat_outputs/usb-motor-host --output-on-failure` —
  80/80 passed.
- Rebuilt the ESP32-S3 runtime using the project-local ESP-IDF v6.1.1 toolchain,
  the generated `chat_outputs/usb-motor-idf/sdkconfig`, target `esp32s3`,
  `ADCS_ENABLE_RUNTIME=ON`, and the default profile. Build passed. Current
  app image SHA-256 is
  `5a145e5c0ccabea8d3019554d6794aa011f04d76a5159a904867881525533c19`.
  This default build keeps physical motor polling/output disabled; it is not a
  motor-enabled test image. The read-only probe image remains SHA-256
  `ea9519f9155d75d07057540653a9aa3e896e59b62d9b92bae7a53709d3deeb50`.
- Re-ran `python3 tools/sync_report_icd_annex.py` and `git diff --check`; both
  completed successfully. The preserved full-flash backup still matches SHA-256
  `c54bfed2bdb2cd139e76eb5682dc0e1de7230001417b04f9564521c5a9e3aae8`.

Next action: restore the USB attachment in Windows (`usbipd list`, then attach
the currently enumerated Cube BUSID), and provide the friend's working motor
firmware/source and controller configuration if available. The details needed
are the fitted MCP2518FD clock source/frequency and CAN timing, physical CAN
topology, three moteus IDs/settings, wheel mapping, and an enforceable 12 V
phase-output limit. The current absence of `/dev/ttyACM*` also prevents a fresh
read-only diagnostic session. Do not enable the output profile or claim motor
acceptance until these facts are verified.

## USB availability recheck (2026-12-03, resumed session)

- Rechecked `/dev/ttyACM*` and `/dev/bus/usb/001/*`; neither is present in this
  WSL session. No Ground Station or esptool process owns the Cube serial port.
- Attempting to query Windows with the mounted `powershell.exe` failed before
  PowerShell started (`WSL ... UtilBindVsockAnyPort ... socket failed 1`). This
  is a WSL interop failure, not evidence about Windows `usbipd` state. Need the
  operator's current `usbipd list` output or a repaired WSL interop session.
- Re-audited the checked-in example board profile: it deliberately has no CAN
  frequency/timing, node map or enabled motor flags. The default firmware image
  therefore remains output-disabled as designed; do not infer missing hardware
  values from the historic Wi-Fi firmware.
- Ran the handoff's focused telemetry/command/UI checks again:
  `test_sensor_telemetry.py` passed 8/8; `test_control_commands.py` passed 41
  with 2 optional network tests skipped; `test_ground_station_app.py` reported
  46 skipped because this WSL session has no Tk display. This is not a GUI
  rendering pass; the earlier recorded GUI inspection remains the only visual
  layout evidence. `git diff --check` passed.
- Checked for `xvfb-run` and `Xvfb`; neither is installed, so a virtual-display
  UI test run is not available in this environment without changing the system.

## Live USB diagnostics after operator reattachment (2026-12-03)

- The operator reported `usbipd` BUSID `1-1` as `Attached`. WSL kernel logs
  enumerated the Espressif USB Serial/JTAG interface as `ttyACM0`; a read-only
  elevated inspection confirmed USB ID `303a:1001`, `/dev/ttyACM0`, and the
  `nunot` account's `dialout` membership. There was no pre-existing serial
  owner.
- Opened the Ground Station with
  `.venv/bin/python -m Ground_Station.ground_station --transport serial
  --serial-port /dev/ttyACM0 --auto-connect --read-only`. It owned FD 7 for
  `/dev/ttyACM0`. WSLg screen capture still fails with X11 `BadMatch`; no
  visual claim about the window is made.
- Closed the read-only GS before using the single-owner serial port. A first
  direct invocation of `tools/usb_tmtc_probe.py` exposed an import-path bug
  (`ModuleNotFoundError: Ground_Station`). Added project-root bootstrapping to
  that utility, then reran it directly, without `PYTHONPATH`; it completed.
  The probe only sent `GET_CAPABILITIES` and `GET_STATUS` requests and read the
  stream. Its output is preserved at the ignored local path
  `chat_outputs/usb-motor-probe/live-usb-probe-2026-12-03.txt`.
- The probe received 132 IMU, 132 MAG, 132 `MOTOR_SPEEDS`, 110 camera chunks,
  14 `SENSOR_STATUS`, 14 `LINK_STATUS`, 5 system status, and 5 capability
  messages. IMU and MAG samples were finite; camera chunks reported 160x120
  JPEG frames. The
  `MOTOR_SPEEDS` sample used source `HARDWARE`, wheel indices `[1,2,3]`, and
  `valid=[false,false,false]` with null speeds and sample times. These are
  explicitly unavailable measurements, not zero RPM and not live motor
  feedback.
- The running image announces no motor-check commands and an empty capability
  limits object. `MOTOR_DIAGNOSTICS` was not received. `SENSOR_STATUS` reported
  MCP SPI status 1 and successful RAM pattern/restore readbacks; `DEVID=0`,
  `OSC=1120` (`0x460`), mode 3. The Cube is still running the read-only
  factory sensor/probe image, not the current development build. No CAN motor
  query, motor command, flash, or actuator request was sent.
- Reopened the Ground Station in read-only USB mode after the probe; confirm its
  current `/dev/ttyACM0` ownership before any later serial operation. At final
  check PID 3610 owns `/dev/ttyACM0` (FD/port ownership confirmed with `fuser`).
- Fed the captured live `MOTOR_SPEEDS` sample through the production GS
  validator and shared model. It produced `(W1,None,NO DATA)`,
  `(W2,None,NO DATA)`, `(W3,None,NO DATA)`, confirming invalid Cube samples are
  not rendered as measured zero RPM.

Next action: use the newly available USB path only for read-only observation
until a board-specific motor profile exists. Supply the friend's working
firmware/source or identify the MCP2518FD clock, CAN wiring/timing, three
moteus node IDs/configuration, physical wheel mapping and validated 12 V
phase-output enforcement. Only then enable motor polling, build a reviewed
profile, and prepare the separate physical check. Do not treat successful
MCP-SPI scratch access as CAN/controller discovery or motor acceptance.

## Independent per-bus CAN configuration support (2026-12-03 continuation)

- Added an opt-in complete MCP2518FD configuration override for each of the
  three controller slots while preserving the previous shared `profile.can`
  fallback. All override flags remain false by default; no physical values or
  mappings were invented.
- Native regression coverage checks fallback, per-slot selection, and invalid
  index handling. The full host CMake build passed and focused CTest passed
  `control.runtime` (1/1).
- ESP-IDF 6.1.1 target build passed into the separate, output-disabled
  diagnostic directory
  `chat_outputs/usb-single-pulse-candidate/can-config-override-build-2026-12-03/`.
  The image SHA-256 is
  `a770fb77f9bcbb46be0e5f31563a7b1eede8acef5400aba374b303fb11780667`.
  It was not flashed. This proves target compilation only.
- Cube visibility was unavailable in this shell (`/dev/ttyACM*` absent and
  `lsusb` permission-limited). No read, flash, or motor command occurred.
  Current hardware acceptance remains incomplete. Next action is obtain
  verified per-module wiring and clock-jumper evidence, then repeat read-only
  controller diagnostics using the corresponding configuration. Do not
  enable output while feedback is intermittent.

## Physical motor request and demo package preservation (2026-12-03)

- User clarified that the desired acceptance is a real motor visibly spinning
  on the physical Cube, not simulator output. Current user request authorizes
  pursuing that goal; it does not supply the missing CAN/controller profile or
  validated 12 V output limit.
- Preserved all files from the provided `65b2a8f` demo package in ignored local
  `chat_outputs/reference-firmware-65b2a8f/`. Its four binaries pass the
  supplied `SHA256SUMS.txt`; `cubo.bin` SHA-256 is
  `61eddbbbcb751899e5f3d31f82fc6a4bcee8f7da91522062b38c24404db8307d`.
  The original package was left untouched. This is a compiled Wi-Fi/CAN demo,
  not source and not the current USB-TMTC image.
- Confirmed `ttyACM0` remains open only by Ground Station PID 3610 in explicit
  read-only mode. The last direct USB probe showed no motor-check commands and
  all three `MOTOR_SPEEDS` invalid/null. No motor command or firmware write was
  issued in this review.
- No physical spin test is accepted yet. The candidate demo does not disclose
  exact node IDs, CAN timing, command setpoint/limits or phase-voltage
  enforcement in its supplied binary/README. Do not treat its older Wi-Fi
  bridge as proof that the current USB path is configured.

## Later colleague reference-image state (2026-12-03 continuation)

The preceding entries are historical and are superseded for the live Cube
image by the later flash record in
`USB_SINGLE_MOTOR_PULSE_PROGRESS.md`, “Current Cube state after colleague
reference flash”. That record documents a fresh full-flash backup, verified
targeted flash of the colleague `65b2a8f` image, byte-matching readback, and
post-flash backup. Current external checks now confirm Windows can see the
Cube AP `EVOLEO@Cygnus` and `usbipd` reports BUSID 1-1 Attached. Windows is
still connected to `Vodafone-54A5E8`, with no saved Cube Wi-Fi profile, so no
HTTP status or controller query has yet been obtained. The bounded UART log
reports three CAN interfaces initialized and the AP address, but contains no
controller reply or motor command. The voltage, feedback, and physical
wheel-mapping gates remain unresolved; no motor pulse has been sent with the
colleague image. See the linked progress record for exact image hashes, backup
hashes, NVS comparison, capture path, and current next action.

## Read-only recheck (2026-12-04)

Latest connection state, sanitized UART capture, boot-time battery sample,
focused test results, and remaining Wi-Fi/controller/motor gates are recorded
in `USB_SINGLE_MOTOR_PULSE_PROGRESS.md`, “Connection and read-only review”.
Windows can see but is not connected to the Cube AP; WSL USB serial is
available. The Ground Station owns no serial port, and no CAN query, flash, or
motor command was sent in this check.

## Dual-network confirmation (2026-12-04)

The newer “Ethernet + Cube Wi-Fi and live HTTP diagnostics” entry in
`USB_SINGLE_MOTOR_PULSE_PROGRESS.md` supersedes that earlier connection state:
Ethernet now carries internet while Wi-Fi reaches the Cube AP, and five
sanitized `/info` + `/log` samples succeeded. After the operator confirmed
idle, one fixed read-only diagnostic query was sent on bridge port 5560. The
bridge returned only `OK\n` (3 bytes), not a controller frame or telemetry.
No other port was queried and no motor command or firmware write was made. See
`USB_SINGLE_MOTOR_PULSE_PROGRESS.md`, “Single fixed controller query”, for
the exact request and evidence file hash.

## Live demonstrator read-only telemetry and command review (2026-12-04)

The latest live evidence and safety gates are in
`USB_SINGLE_MOTOR_PULSE_PROGRESS.md`, “Read-only demonstrator WebSocket
telemetry and control review”. A page metadata/JavaScript review found that
the colleague demonstrator's manual controls send wheel mode, manual mode and
normalized three-wheel `SET_PWM` commands, with a 200 ms keepalive. The first
increment is 600 rpm in Velocity mode or 0.05 Nm in Torque mode. The 1.5 s
watchdog is a deadman, not a one-second pulse. No wheel control was operated.

A read-only PING returned 80 telemetry snapshots. All three firmware-reported
slots were mode 0 / fault 0 with near-zero speed and q-current; CAN counters
advanced and showed zero reported drops. This is live idle telemetry and does
not establish physical motion or per-slot validity. Battery was approximately
22.688 V; one controller-reported bus sample was 22.165 V, below the reported
22.2 V alarm threshold. Charge and recheck before motion.

The demo has `SET_BUZZER` command 11 and buzzer controls, but the parameter
encoding is not yet verified. UART reports GPIO44, which conflicts with the
supplied board design assigning GPIO2 to buzzer and leaving GPIO44 unassigned.
No pin may be driven until the live image's board revision and circuit are
reconciled. Prior GPIO2 pulses produced no audible sound.

No motor or buzzer output command has been sent. Historical consent to a 1.2 A
q-current pulse does not cover the demo's normalized PWM/Torque command. Before
any demo test, obtain explicit acceptance of the exact 0.05 Nm Torque-mode,
one-second request, with the 12 V phase-voltage limit still unverified; verify
battery headroom; confirm the operator is beside the Cube and the selected
wheel is clear; show a countdown; capture telemetry; send STOP and mode 0; and
check stopping/fault feedback. This proposal is not authorization to actuate.

## Supervised colleague-demo output tests (2026-12-04; supersedes the pending gate above)

The operator then explicitly requested and supervised the demo-native Wheel X
test and buzzer check. The user asked that the unrelated historical q-current /
phase-voltage assumption not be applied to this demo interface. The demo's own
Torque mode and normalized setpoint were used.

- Buzzer: served UI maps its Pulse button to `SET_BUZZER` command 11 with
  arguments `[1, 0.5]`. Sent three separate pulse commands. All three ACKs
  returned status 0, and the user confirmed hearing all three 0.5-second beeps.
  The UART says buzzer GPIO44; this audible test confirms that command/output
  path on the current Cube. The supplied board drawing labels GPIO44
  unassigned, so retain that as a documentation/revision mismatch. No direct
  GPIO writes were made.
- Wheel: user confirmed the Cube battery was charged, connected and on, and was
  present to observe movement. The demo WebSocket preflight after a reboot
  showed about 24.74 V, near-zero idle RPM, all faults 0, and advancing CAN
  counters with zero drops. UART showed a 24.77 V pack and earlier CAN0 queue
  no-ack warnings; subsequent WebSocket telemetry was live with CAN drops 0.
- Exact one-second logical Wheel X / slot 0 test: command 17 `SET_WHEEL_MODES`
  `[1,0,0]`; command 2 `SET_MODE [2]` (manual); command 5 `SET_PWM [0.1,0,0]`
  refreshed at 200 ms intervals; command 8 `STOP`; command 2 `SET_MODE [0]`.
  Since demo Torque mode max is 0.5 Nm, normalized 0.1 corresponds to 0.05 Nm.
  Measured interval from initial SET_PWM to STOP was 0.980 s. All command ACKs
  returned status 0. Other wheel setpoints were zero. The user confirmed one
  physical X motor moved, matching logical Wheel X / slot 0. The user considers
  Y/Z labels correct, but did not separately spin those motors in this session.
- During the pulse, reported Wheel X speed rose to 5,570 rpm and current peaked
  at 2.46 A; faults remained 0. During the first 0.79 s after STOP, telemetry
  still ranged 3,374–5,570 rpm although mode returned to 0. The user reported
  that the wheel was visibly stopped. A later 48-sample read-only window showed
  Wheel X -1.12 to +0.82 rpm, mode 0, fault 0, pack 24.73 V and CAN drops 0.
  Immediate coast-down timing is not resolved; keep this discrepancy visible.
- Current test image is still the colleague Wi-Fi image. No local USB firmware
  motor code was flashed or exercised; this is reference behavior for
  implementing the equivalent USB-TMTC control.
- Evidence details and hashes are in
  `USB_SINGLE_MOTOR_PULSE_PROGRESS.md`, “Supervised demo wheel and buzzer tests”.
  X mapping is now user-confirmed. Do not repeat a motor pulse until the
  immediate post-STOP telemetry behavior has been reviewed. No further motor
  command has been sent.

## Readiness review for reproducing demo RPM control (2026-12-04)

The operator confirmed the physically moving motor was X, matching logical
Wheel X / slot 0. The operator considers the logical Y/Z names correct; only X
was physically spun during the captured session.

Confidence is high that we can implement the same host-visible control
semantics, and medium that the local USB motor path is ready for physical RPM
control:

- The reference demo's web source and live ACK/telemetry identify its
  `CBC1`/`CBA1`/`CBTM` interface, wheel mode selection, manual mode, normalized
  RPM/Torque setpoints, 200 ms refresh, STOP and 1.5 s watchdog. The X motor
  physically moved under the tested 0.05 Nm Torque request.
- Our firmware already has shared CAN feedback polling, independent measured
  `MOTOR_SPEEDS` and diagnostics publication; the Ground Station already
  validates these and displays RPM/current in its shared motor model and two
  panels. This establishes the feedback-to-display architecture.
- Our existing `motor_transport` encoder implements read-only queries,
  diagnostics, STOP, q-current and bounded torque. It has **no velocity
  command encoder** yet. The local USB command contract also has no generic
  per-wheel RPM setpoint command or target-RPM display; current commands are
  fixed motor-check/one-shot features. Those are the concrete implementation
  gaps.
- The local C8 USB board profile is still not the verified live colleague
  three-CAN profile, and its physical output configuration remains fail-closed.
  The colleague demo's Wi-Fi command was not sent through USB. Therefore the
  successful demo movement does not itself verify our USB write path.
- The demo's initial speed feedback approached 5,570 rpm during the short
  0.05 Nm test. For the first 0.79 s after STOP, telemetry still showed high
  speed although the user said it looked stopped; a later read-only window
  showed near-zero RPM. Any new command must display target and measured RPM
  separately and retain live stop/coast-down feedback until it settles.

Next software steps: define a typed USB TMTC per-wheel RPM setpoint and stop
command; add an explicit moteus velocity-mode encoder with units and selected
wheel mapping; reuse the single CAN writer and `MotorPoller` rather than adding
a second CAN reader; publish measured feedback using the existing validity and
freshness contract; add target-versus-measured RPM to both Ground Station
panels; then validate the exact encoder and UI offline before preparing a
physical USB test. The demo's 6000 RPM slider ceiling is a UI value, not proof
that commanding that target is the correct first physical velocity test.

## Threshold correction and critical battery response — 2026-12-04

The operator clarified the required battery behavior: **3.8 V/cell-equivalent is
warning only; 3.5 V/cell-equivalent is critical shutdown.** These now have
separate code states, telemetry fields, and Ground Station dialogs. The known
pack is 6S and the Cube reads pack voltage only, so 22.8 V and 21.0 V represent
average-cell equivalents, not per-cell measurements.

Implemented locally:

- Warning: 22.8 V pack (3.8 V average/cell), asserts after 1 s continuously
  below threshold and clears after 3 s at/above 23.4 V. Warning transition
  requests a Cube-local Morse SOS (`... --- ...`) from the independent buzzer
  task. The buzzer still uses the configured GPIO (default board profile GPIO2);
  acoustic operation of this local image has not been reverified.
- Critical: first accepted battery sample at or below 21.0 V pack (3.5 V
  average/cell) latches a separate critical state. It asks stabilization,
  motor-pulse, and motor-check runtimes to stop configured outputs and inhibits
  new starts on those paths. The firmware leaves a 2 s telemetry grace period,
  then enters ESP deep sleep.
- ESP deep sleep is not an electrical battery disconnect. The supplied board
  evidence contains no verified controllable load switch or power latch. The
  current software response is the strongest supported shutdown; it cannot
  truthfully be called full electrical power-off.
- `BATTERY_DATA` now reports `critical_shutdown` and
  `critical_shutdown_threshold_V`, and the Ground Station presents a distinct
  critical dialog. ICD and battery docs updated.

Validation performed:

- `cmake --build chat_outputs/usb-motor-host --parallel` — passed.
- `ctest --test-dir chat_outputs/usb-motor-host -R 'sensing.battery_monitor|control.tmtc_session' --output-on-failure` — 2/2 passed.
- `python3 -m unittest Tests.test_battery_warning -v` — 4/4 passed.
- Added a runtime unit check that critical shutdown sends three all-wheel STOP
  frames and rejects later motor-check starts; this new check still needs its
  focused CTest rerun.
- ESP-IDF build not run: this WSL environment has `$HOME/esp/esp-idf`
  and only `$HOME/.espressif/python_env/idf5.3_py3.14_env`; that Python
  environment is incomplete (`python` executable unavailable) and no IDF 6.1
  installation was found. The project's `.venv` was not changed.
- No flash, live Cube test, buzzer sound check, or motor command was made.
  Existing USB attachment was absent at the start of this work, so physical
  validation remains pending.

Next: rerun the motor-check runtime test and the full host suite; complete RPM
command integration and the three Control graphs; inspect/build with ESP-IDF
6.1; then, once WSL USB is attached, take a fresh backup and perform supervised
hardware tests. Keep physical movement under the 3,000 RPM measured-speed limit.

Follow-up validation after the entry above:

- Rebuilt all host targets and ran `ctest --test-dir chat_outputs/usb-motor-host --output-on-failure` — 82/82 passed, including `control.motor_check_runtime` with the new critical STOP/interlock assertions.
- `python3 -m unittest Tests.test_battery_warning -v` — 4/4 passed, including a distinct critical-payload test.
- `git diff --check` — passed.
- These host results do not compile ESP-specific `esp_runtime.cpp` or `low_battery_buzzer.cpp`; the IDF 6.1 environment is unavailable, so firmware build and hardware acceptance remain outstanding.

Startup interlock follow-up: the Cube now keeps configured motor-check, pulse,
and stabilization commands inhibited until a valid pack sample above 21.0 V is
available. Once critical is latched, later samples cannot re-enable actuation
in that boot. Focused CTest for the motor-check, stabilization, pulse runtime,
TMTC session and battery monitor passed 5/5 after this change; the focused
Python telemetry suites passed 13/13. The full CTest suite was rerun after the
startup gate addition and passed 82/82.

## RPM controls and battery requirement reaffirmed — 2026-12-04

The operator reaffirmed that 3.8 V/cell-equivalent is warning only and 3.5
V/cell-equivalent must shut down the Cube. The firmware already keeps those
thresholds distinct: 22.8 V pack asserts the recoverable warning; 21.0 V pack
latches critical, requests configured actuator stop/inhibit, allows 2 seconds
for telemetry, and enters ESP deep sleep. **This is not yet a full electrical
power-off.** No controllable load switch or power latch appears in the supplied
board evidence. A genuine electrical shutdown remains blocked on identifying
and controlling such hardware; deep sleep must not be described as fully
removing Cube power.

Local RPM UI work now in source:

- Added shared `SET_WHEEL_RPM` (wheel index 1..3, signed target -3000..3000 RPM)
  and `STOP_WHEELS` vocabulary; strict Python validation retains integer wheel
  indices. Updated the ICD to v0.6 with a rule that devices advertise commands
  only when their physical controller/feedback/watchdog profile is verified.
- Added a bounded, 20-second, independent target/measured plot model. Target
  history changes only after an accepted command ACK; measured RPM comes only
  from validated `MOTOR_SPEEDS` samples. Repeated samples do not refresh plot
  freshness, unavailable wheels stay blank, and connection reset clears history.
- Added three Wheel X/Y/Z graphs and target entries to the Control tab, plus a
  global STOP ALL button. The GS's existing capability gate prevents sending
  these commands until the Cube advertises support. Because Cube TMTC parsing,
  runtime ownership, and hardware profile integration are not complete yet,
  these controls cannot currently operate the motors end-to-end.
- Focused `test_motor_speeds` passed 9/9. `test_control_commands` passed 43
  tests with 2 existing optional network tests skipped. Python compilation and
  `git diff --check` passed.

Not performed: Cube firmware build, flash, GS hardware session, and motor
movement. USB is not attached in the current WSL state and ESP-IDF 6.1 remains
unavailable as recorded above. Next software step is to implement the strict
Cube command parser/handler and a fail-closed per-wheel runtime using the single
CAN writer and `MotorPoller` feedback, then graph/heartbeat testing. Even after
that work, output must remain disabled until a verified physical mapping and
speed envelope exist.

## Cube TMTC RPM command parser — 2026-12-04

- The Cube's SAX TMTC parser now has strict command kinds and payload handling
  for `SET_WHEEL_RPM` and `STOP_WHEELS`. It requires an integer wheel index,
  finite signed RPM within ±3000, exact keys, and an empty STOP payload. A
  float wheel index, extra field, invalid index, or out-of-range target is
  rejected before an actuator callback.
- The session calls these commands only through an optional `WheelRpmHandler`.
  Without both callbacks and a nonzero device maximum no greater than 3000 RPM,
  it rejects them as unsupported and omits them from `CAPABILITIES`. When the
  handler is present, the advertised ICD becomes 0.6 and carries the narrowed
  `wheel_rpm` range. The optional handler is now plumbed through TCP/USB
  transport constructors and receives link-loss notification.
- Added native session tests for strict schema, accepted signed targets, stop,
  capability-gated advertisement, and unsupported behavior. Host CMake build
  passed; `ctest --test-dir chat_outputs/usb-motor-host -R
  'control.tmtc_session|interop' --output-on-failure` passed 2/2.
- The physical `WheelRpmHandler` runtime is still absent, so current Cube
  firmware does not advertise or execute the new commands. Next implement a
  profile-gated owner that serializes with the existing motor-check,
  single-pulse, and stabilization locks, uses the single CAN writer and
  `MotorPoller` feedback, refreshes the moteus watchdog locally, and stops on
  stale feedback, fault, overspeed, link loss, battery critical, or lease expiry.
  Keep the handler empty until conversion, acceleration, torque and feedback
  bounds have verified values.

## ESP-IDF build and current host validation — 2026-12-04 follow-up

The earlier note that ESP-IDF 6.1 was unavailable was based on checking the
usual global installation location. A complete project-local toolchain is
present under ignored `chat_outputs/toolchains/`. I reran a clean build using
ESP-IDF 6.1.1, the project-local Python 3.14 environment, and Xtensa GCC
15.2.0. It completed successfully with `ADCS_ENABLE_RUNTIME=ON` and the default
profile:

- Image: `chat_outputs/usb-motor-idf-current/cube_adcs.bin`
- Size: 1,175,152 bytes (`0x11ee70`), within the `0x280000` app partition
- SHA-256: `b073fe3cce3519f3348c174a78895d37b101d63bf8c486533ca5609dc6da5d18`
- The build does not enable physical motor output; the default profile remains
  unconfigured/fail-closed. It has not been flashed.

After the Cube TMTC parser change, full host CTest passed 82/82. The focused
Python motor/battery/sensor suites passed 22/22; the command-control suite
passed 43 with 2 optional network tests skipped. Python compilation and
`git diff --check` passed. The earlier “IDF unavailable” and “RPM parser not
implemented” lines above are superseded by these later entries; the physical
wheel runtime and electrical full-power-off path remain incomplete. WSL still
has no `/dev/ttyACM*` device and `lsusb` cannot initialize libusb, so no serial
connection, backup, flash, or motor command was made.

## Runtime RPM owner, lease refresh, and threshold clarification — 2026-12-04

The operator reaffirmed the battery policy: **3.8 V/cell-equivalent is warning
only; 3.5 V/cell-equivalent initiates the Cube critical shutdown response.**
Those conditions remain separate in the battery monitor, telemetry, and Ground
Station dialogs. The ADC still measures only total pack voltage: for this 6S
pack these mean 22.8 V and 21.0 V totals / average-cell estimates. At 3.5 V
average, configured outputs are stopped and inhibited, then the Cube enters ESP
deep sleep after its telemetry grace period. No electrical load switch or
power latch is verified, so full battery disconnection remains an unimplemented
hardware requirement.

The direct RPM implementation has advanced locally:

- Added a profile-gated `WheelRpmHandler` owner to `MotorCheckRuntime`. The
  runtime serializes set/stop against the sequencer, single pulse and
  stabilization paths; only one nonzero wheel is active at a time in this
  commissioning implementation. The motor-check handler has its own enable
  gate, so enabling RPM cannot inadvertently advertise the fixed motor check.
- The Cube requires an accepted safe battery sample, verified output and
  velocity profile, and fresh idle feedback before the first target. The
  controller command has a 100 ms moteus watchdog, refreshed by the Cube every
  50 ms; a 300 ms host lease stops the target if the Ground Station heartbeat
  ends. Link loss, feedback fault/staleness, measured overspeed, lease expiry,
  and critical shutdown send all-wheel STOP. STOP ACK means transport accepted
  the stop; fresh mode-0, near-zero measured feedback is still required for
  stop confirmation, and timeout inhibits further RPM output.
- Added `BoardProfile.enable_wheel_rpm_control` (default false) and plumbed the
  optional handler to both USB TMTC and TCP transports. CAPABILITIES remains
  silent unless the complete profile is enabled and validated. Default/example
  profile remains output-disabled.
- Added an independent monotonic timestamp read for shared `MotorPoller`
  feedback so local control detects stale feedback from sample time, not from
  the time the last target command was refreshed.
- The Control panel now renews each acknowledged nonzero setpoint every 100 ms,
  suppresses refresh during a pending user set/STOP, and does not add heartbeat
  ACKs to target history. Disconnect clears heartbeat state.
- The 3.8 V warning flag no longer rejects the older single-motor pulse
  preflight by itself. That pulse still honors its separately configured
  battery voltage range and freshness checks; the warning threshold now only
  causes warning telemetry/popup and Cube-local SOS.
- Updated ICD 0.6 with wheel arbitration, command ramp/profile responsibility,
  300 ms lease, 50 ms Cube refresh, 100 ms controller watchdog, ACK-versus-stop
  completion, status sources and stop-on-fault behavior.

Validation for this update:

- Host CMake build passed; full CTest passed **82/82**. The motor runtime tests
  now exercise RPM capability gating, battery interlock, setpoint acceptance,
  Cube-local watchdog refresh, STOP confirmation, and stale-feedback stop.
- `PYTHONPATH=Tests .venv/bin/python -m unittest Tests.test_motor_speeds
  Tests.test_control_commands -v` passed **52 tests**, with 2 optional network
  tests skipped. Added focused panel tests for target heartbeat and pending
  command suppression. Python compilation passed.
- ESP-IDF **6.1.1** / Python 3.14 / Xtensa GCC 15.2 build passed after runtime
  and transport integration using the read-only example profile. Image:
  `chat_outputs/usb-motor-rpm-runtime-build/cube_adcs.bin`, 1,181,520 bytes
  (`0x120750`) within the 0x280000 app partition; SHA-256
  `0474e540cac3e2c7dca67bcda6703e4ba0b2b2e7f109df316074651479620cbe`. This
  artifact has **not** been flashed and the selected profile has motor and
  battery output disabled.
- `git diff --check` passed. No tests emitted any motor commands to hardware.
- WSL currently reports no `/dev/ttyACM*`; `lsusb -d 303a:1001` returns
  `unable to initialize libusb: -99`. No backup, flash, Ground Station hardware
  session, or motor movement occurred.

Still outstanding: verify the physical profile and controller limits against
live read-only feedback; finish testing the UI heartbeat and render behavior;
review the 3,000 RPM measured-speed trip margin and coast-down acceptance;
complete reusable per-wheel PID scaffolding and the +Ox plan; run the supervised
X/Y/Z hardware checks and local buzzer test; and identify a real load-switch
path if electrical power-off is required. Do not flash or move a motor until
USB is restored, a fresh full backup is verified, and profile evidence supports
the commanded envelope.

## Explicit warning-only semantics verified — 2026-12-04

The operator clarified that 3.8 V/cell is strictly a warning and 3.5 V/cell is
the critical shutdown threshold. I removed the warning flag as a standalone
rejection condition from the legacy single-pulse battery preflight. Its
independent configured minimum voltage and fresh-measurement checks remain in
force. The common `battery_motion_safe()` gate checks valid battery data and
the 21.0 V critical threshold, not the 22.8 V warning flag.

Added a runtime test using the real battery monitor path and its median filter:
pack voltage at 22.79 V asserts the warning/SOS request after the configured
debounce while remaining motion-safe and not requesting critical shutdown; a
subsequent accepted critical sample below 21.0 V latches critical, makes the
motion-safe gate false and raises the critical shutdown request. This preserves
the intended separation instead of mapping a warning into a shutdown.

Final checks for this step:

- Full host CTest: **82/82 passed**. The four focused TMTC/runtime/motor tests
  also passed after the warning-only test was added.
- Python command/motor suites: **52 passed, 2 optional network tests skipped**;
  the new RPM panel heartbeat tests passed **3/3**. Python compilation and
  `git diff --check` passed.
- ESP-IDF 6.1.1 runtime build passed with the read-only example profile. Image
  remains 1,181,520 bytes (`0x120750`), SHA-256
  `0474e540cac3e2c7dca67bcda6703e4ba0b2b2e7f109df316074651479620cbe`.
  The selected profile does not enable battery or motor output; this is a build
  artifact only, not a test of the required actuator image.
- No Cube is attached in WSL (`lsusb -d 303a:1001`: libusb initialization error;
  no `/dev/ttyACM*`). No image was flashed and no motor command was sent.

## Optional speed-loop D scaffold and +Ox test plan — 2026-12-04

- Source review found the reusable wheel-speed PI controller was already in
  `adcs_core` and covered by host tests; it is separate from the direct RPM
  control owner and is not active in the physical command path. Added optional
  per-wheel `kd` state and derivative-on-measured-speed support. `kd` defaults
  to zero, so existing profiles retain PI behavior. The first derivative
  sample is zero and reset clears derivative history. No gains were tuned or
  approved, and this does not connect the controller to physical motor output.
- Preserved the existing aggregate initialization order in `WheelSpeedGains`
  by appending `kd` after prior fields. An initial build/test run exposed
  failures when `kd` was inserted in the middle; after correcting field order,
  the full host CTest suite passed **82/82**. The D-action test checks first
  sample behavior, derivative sign, saturation, and rejection of negative KD.
- Added `USB_OX_STABILIZATION_TEST_PLAN.md` with current evidence, precise
  `+X` body-face to `+OX` world-axis semantics, required gates, offline tests,
  staged supervised procedure, evidence record and explicit parameters that
  must be agreed from measurements before physical tests. It is preparation,
  not authorization or proof that physical stabilization is ready.
- Rebuilt with ESP-IDF **6.1.1**, target ESP32-S3, using the existing
  read-only MCP diagnostic profile. Image:
  `chat_outputs/usb-motor-rpm-runtime-build/cube_adcs.bin`, 1,181,584 bytes
  (`0x120790`), SHA-256
  `fb7ecc691b74cafa925cbb282f982837b76d67fd7e41a6c0980cbe966f827f99`.
  The profile leaves motor and battery outputs disabled and therefore cannot
  test the buzzer. The image is unflashed.
- At 2026-12-04 21:50 UTC the current tool session could not see USB
  (`/dev/ttyACM*` absent; `lsusb` reports libusb initialization `-99`). GUI
  launch was attempted with the project's `.venv` and `--read-only`; it exited
  because this execution session cannot connect to display `:0`. No firmware
  flash, USB session, buzzer sound test, or motor command occurred.

Next: restore USB passthrough to this WSL session and provide a usable desktop
session for the Ground Station. Before a buzzer write, build and inspect a
test-only profile/image that triggers one local SOS without falsifying ADC
scaling or enabling motor output; take a fresh verified 8 MB backup first.
GPIO44 was audible through the colleague firmware on this Cube, while the
local profile's GPIO2 test was silent and the supplied drawing conflicts with
the GPIO44 report. Keep this mismatch explicit and test only a source-backed,
reviewed profile; GPIO pad readback is not proof of sound.

## Audible local SOS test and WSL USB recovery — 2026-12-04

- The user asked to launch the Ground Station and audibly test the buzzer with
  our firmware, confirmed they were beside the Cube and ready to listen, and
  heard the complete `... --- ...` SOS pattern.
- The user first launched the old Cube image, `cubo 65b2a8f` built Nov 23, from
  the factory partition. Its USB serial did not provide the current TMTC
  stream, so the read-only GS timed out and showed no data.
- A fresh full-flash backup was read before writing:
  `chat_outputs/buzzer-audio-test/cube-flash-before-test-2026-12-04.bin`,
  8,388,608 bytes, SHA-256
  `348ff7629d98201a4fdceb89eafc79d1a235d65cc8dd9b1a2d6e05e8260cf886`.
  `esptool flash-id` identified ESP32-S3 rev 0.2 with 8 MB flash. OTA metadata
  was all `0xff`, selecting the factory image. The factory partition backup
  validated as `cubo 65b2a8f`; partition offsets matched the built table.
- Built a temporary ESP-IDF 6.1.1 test image with a real battery ADC, motor
  polling/output disabled, GPIO44, and `test_buzzer_sos_on_boot=true`:
  `chat_outputs/buzzer-audio-test-build/cube_adcs.bin`, 1,180,864 bytes,
  SHA-256 `70da42afa87913b5e80bf8d310c99531e4dbb0ddfba70a6c416430ca9dbf1582`.
  It uses this project's `LowBatteryBuzzer` class, dedicated FreeRTOS task and
  active-high GPIO output. The boot-time request bypasses only the battery
  warning trigger; it does not falsify ADC data or bypass the buzzer code.
- Wrote only that app to the factory app partition at `0x20000`. Esptool wrote
  1,180,864 bytes and verified the image hash. Bootloader, partition table,
  NVS, OTA metadata and both OTA app slots were preserved. On reset the user
  heard SOS. This verifies audible GPIO44 output on this assembled Cube.
- The normal `BoardProfile` default now selects GPIO44 for this assembled
  Cube. The provided board drawing still marks GPIO2 and leaves GPIO44
  unassigned; do not generalize this profile setting to another revision. The
  actual low-voltage transition to SOS remains software-tested but has not
  been physically triggered.
- Read-only GS was reopened after flash. Its window showed `DISCONNECTED`, zero
  received frames, and `/dev/ttyS7 | n/a`. WSL kernel logs confirmed USBIP
  connection closure and `USB disconnect` on reset; `/dev/ttyACM0` vanished.
  Thus the blank panel reflects the lost/wrong serial port, not a failed sound
  test. Reattach with `usbipd attach --wsl --busid 1-1`, then reopen GS using
  `/dev/ttyACM0` and inspect `BATTERY_DATA.warning_debug.buzzer` before deciding
  whether to restore the prior factory app or build a non-test local profile.
- No motor feature was enabled or commanded. The two-second critical shutdown
  enters ESP deep sleep, which the operator explicitly accepts; no power switch
  is required by the goal.
- After the first GS reconnect attempt, Windows' `usbipd list` no longer showed
  VID:PID `303a:1001`; the previous BUSID `1-1` was absent and later belonged
  to the SteelSeries mouse. WSL logged the USBIP disconnect at the Cube reset.
  The operator was advised to power-cycle the Cube, then use the BUSID that
  actually corresponds to `303a:1001`; no reattach or live GS check has yet
  succeeded after that reset.
- After changing the normal `BoardProfile` default buzzer pin to GPIO44, the
  same test profile was rebuilt successfully. The new, **unflashed** image is
  1,180,864 bytes with SHA-256
  `239e212d9a7536cd1ea494d0ef8bd5d210b9a6f9c03ff21727b381d57d6ebcd4`.
  The Cube still contains the earlier, verified test image hash
  `70da42afa87913b5e80bf8d310c99531e4dbb0ddfba70a6c416430ca9dbf1582`; both
  select GPIO44 in their test profile. The existing pre-test full flash backup
  remains available for rollback.

## Battery-calibration omission and safe recovery image — 2026-12-04

- The operator observed that the Cube played SOS and then disconnected. Review
  of the flashed test profile shows a likely cause: it enabled the real battery
  ADC but omitted the board's already recorded gain `1.8459822`, leaving the
  `BatteryConfig` default gain `1.0`. The last known full-charge ADC sample was
  1570.5 mV; with the divider this default computes about 13.651 V, below the
  21.0 V critical threshold. The code then latches critical and enters deep
  sleep after two seconds. This fits the SOS-then-disconnect timing and the
  later absence of the Cube from Windows `usbipd list`. No critical telemetry
  was captured before USB disappeared, so this is a source-backed diagnosis,
  not direct telemetry confirmation. This profile omission was my mistake.
- Do not normal-boot/reflash the same test image. It requests SOS at boot and
  could immediately return to false-critical deep sleep. The preserved
  pre-test 8 MB backup remains intact. The correct known-point gain is
  `1.8459822`, derived from the operator-confirmed 25.20 V pack and measured
  1570.5 mV ADC sample.
- Prepared a recovery/telemetry profile with real ADC, the verified gain,
  GPIO44, no boot SOS, and all motor functions disabled:
  `chat_outputs/buzzer-audio-safe/board_profile.hpp`. ESP-IDF 6.1.1 build
  passed at `chat_outputs/buzzer-audio-safe-build/cube_adcs.bin` (1,180,880
  bytes), SHA-256
  `f3487a3ab59a5d08d1504ae7152120dd896db88fead7b2902d42923d738ead97`.
  It is not flashed. With the known 1570.5 mV sample, this profile estimates
  25.20 V, not 13.65 V, and does not request low warning/critical shutdown.
- Recovery procedure: use the XIAO ESP32-S3 manual download-mode sequence
  (hold BOOT, tap RESET once, release RESET, then release BOOT), reattach the
  newly enumerated Cube to WSL using its actual BUSID, take and verify a fresh
  8 MB backup, then flash the safe image only to factory offset `0x20000`.
  Never attach the previous `1-1` blindly; Windows last listed it as the mouse.
  No recovery flash has occurred yet. After boot, verify real battery
  telemetry, then reopen the GS read-only on the enumerated `/dev/ttyACM*`.

## Critical battery behavior changed to awake motor lock — 2026-12-04

- The operator clarified current product behavior: 3.5 V/cell-equivalent
  critical battery must stop/inhibit motor capability and show a Ground Station
  critical-low-battery popup. The Cube should remain awake and continue
  telemetry. ESP deep sleep is explicitly prohibited. The separate 3.8 V warning
  and local SOS behavior are unchanged.
- Removed the critical sleep timer and `esp_deep_sleep_start()` path from the
  runtime. Critical still latches each configured actuator runtime and asks
  those outputs to stop. The Cube now logs the critical state and continues
  servicing transports/telemetry.
- Hardened critical stopping against a brief software lock: actuator runtimes
  keep the critical request pending until each configured stop write is
  accepted, retry failed lock/transport attempts, and skip normal motor command
  refreshes after the critical latch. The observer acknowledges the request
  only after every configured output runtime reports its STOP write accepted.
  This acknowledgment is not physical zero-speed confirmation; RPM telemetry
  remains the evidence for coast-down.
- Added a Ground Station critical motion lock: critical `BATTERY_DATA` latches
  it; only a valid later pack sample above 21.0 V with critical false releases
  it (consistent with the Cube critical latch surviving the current boot).
  Motor setpoints, starts, stabilization starts, and attitude motion commands
  are blocked centrally and their controls disabled. Explicit stop/abort paths
  and read-only telemetry/query commands remain available. The popup says
  critical low battery, outputs inhibited, Cube remains awake and reports.
- Updated current-state and battery docs. Historical progress entries that
  describe the earlier deep-sleep implementation remain as dated evidence;
  this entry supersedes them for current behavior. Deep sleep is explicitly
  prohibited for low-battery handling.
- Host coverage for the GS critical lock latch/release and command filtering:
  `python3 -m unittest Tests.test_battery_warning Tests.test_sensor_telemetry -v`
  passed 15/15. `PYTHONPATH=Tests:. python3 -m unittest test_control_commands -v`
  passed 43 tests, with 2 optional network tests skipped. Ground Station UI
  tests were discovered but skipped because this WSL process has no Tk display.
- Native build and CTest after critical-stop retry changes passed 82/82:
  `cmake --build chat_outputs/usb-motor-host -j2` and
  `ctest --test-dir chat_outputs/usb-motor-host --output-on-failure`. This
  includes the busy-lock retry test and observer request acknowledgment test.
- Rebuilt the calibrated, motor-disabled recovery image using ESP-IDF 6.1.1:
  `chat_outputs/buzzer-audio-safe-build/cube_adcs.bin`, 1,171,552 bytes,
  SHA-256 `7e62db9007d9e614f8427372149bf0ad0b7cc45abe3e02cf7d0afb2c879e8e1f`.
  It fits the factory partition. Build confirms current firmware compiles
  without the deep-sleep path; its profile keeps `read_motors=false`, all motor
  output features disabled, ADC gain `1.8459822`, GPIO44, and no startup SOS.
- The operator explicitly rejected sleep mode: **never use ESP deep sleep for
  low-battery handling.** This supersedes older dated agreement. The current critical response is
  an awake actuator inhibit plus a Ground Station command lock/popup. A physical
  power cut is a separate hardware feature and is not implemented.
- Documented three separate levels in `Docs/firmware/S5_BATTERY.md`: warning,
  critical motor inhibit, and electrical power off. They are not interchangeable
  labels or actions.
- No firmware was flashed, no motors were commanded, and the Cube has not yet
  been recovered from ROM download mode. The build used the nested ESP-IDF 6.1
  tools directory under the project-local IDF checkout. The artifact above is
  the current one.

## UI capture, PID preset review, and battery boundary correction — 2026-12-04

- Captured the Ground Station Control tab at 1600×1000 in read-only,
  disconnected mode: `chat_outputs/ui-review/control-tab.png` (SHA-256
  `d65a2debaa99c235230724bf413969879b173c4dcd357b921e88aab37d58a966`). The
  screenshot shows the PID controls and all three vertically stacked RPM plots
  together. It shows no current RPM samples because this session has no Cube
  connection. The user separately confirmed that measured RPM appeared briefly
  during the earlier Ground Station launch; this is an operator observation,
  not a retained telemetry capture or proof of continuous feedback.
- Reflowed Cube-stored PID preset actions into equal-width grid cells: select a
  stored profile, refresh, activate, delete, or save current sliders. Added a
  UI regression for this two-column layout. The screenshot's status reads
  `Waiting for Cube PID preset capability`; no physical Cube catalog was read.
- Source review: Cube presets are stored in ESP-IDF NVS namespace `adcs_pid`,
  with up to five named records (`pid_preset_0` … `pid_preset_4`) and a separate
  `pid_active` record. Each record carries the six controller/gain/limit values
  plus schema and generation metadata. Saves and activation commit the NVS blob
  and read it back for verification; the active preset cannot be deleted.
  Ground Station local presets are a separate feature saved in
  `~/.cube_adcs_presets.json`. Simulator presets are explicitly not hardware
  tuning. The current Cube firmware reports that storing/activating a preset
  does not connect it to a live attitude controller, so do not equate preset
  activation with live motor control.
- Battery boundary audit found the warning state used `voltage < 22.8 V`,
  although the requirement is warning at 3.8 V/cell-equivalent, including the
  exact 22.8 V pack threshold. Changed the assertion test to `voltage <= 22.8 V`
  and added exact-threshold/debounce/re-arm regression coverage. Critical remains
  a separate latched `voltage <= 21.0 V` condition. No ADC scaling was changed.
- Validation: full native host build completed; focused
  `sensing.battery_monitor` CTest passed. Ground Station suite passed
  **48/48** with WSLg display access, including the new preset-action layout
  regression. `git diff --check` passed.
- Current hardware check in the ordinary WSL session: `lsusb` cannot initialize
  libusb (`-99`) and `/dev/ttyACM*` is absent. No live Cube catalog, new motor
  feedback session, flash, or motor command was possible. The user's brief RPM
  display observation is useful but does not establish continuously fresh
  feedback for a capped physical test.

## USB shell access restored and manual wheel-speed telemetry — 2026-12-04

- The Windows `usbipd list` output showed the Cube at `303a:1001`, state
  `Attached`. The ordinary restricted coding shell could not open USB
  (`lsusb` libusb `-99`, no `/dev/ttyACM*`), which initially looked like a WSL
  attachment problem. A read-only check in the broader WSL process context
  found `Bus 001 Device 005: ID 303a:1001`, `/dev/ttyACM0`, and the `nunot`
  account in `dialout`. The failure was the sandbox's USB isolation; no
  detach/reattach or cable change was needed.
- Opened Ground Station directly on `/dev/ttyACM0` with `--read-only`. The UI
  reported `CONNECTED`, received 8,887 frames over the monitored interval,
  showed the three RPM plots, and queried the actual Cube preset catalog:
  `Cube stores 0/5 presets`. Saved UI capture:
  `chat_outputs/ui-review/control-tab-connected-latest.png` (SHA-256
  `49e5255270d73c44bea4aed1d5d40d049c303538f91c1d830690c7c03afc2c0a`). The
  continuous one-second snapshot log is
  `chat_outputs/ui-review/manual-wheel-monitor.jsonl` (150 records spanning
  149.6 s). This evidence is from the live Cube; the UI test screenshot above
  remains disconnected.
- The operator manually turned logical X, Y, and Z wheels and reported the GS
  reached about 50 RPM. The read-only snapshot series recorded near-synchronous
  responses in order: X reached +42.48 RPM at a fresh sample (age 0.190 s), Y
  reached +36.69 RPM (age 0.052 s), and Z reached -45.30 RPM (age 0.302 s).
  Across the whole monitored interval, sampled ranges were X -27.13..+42.48,
  Y -9.16..+36.69, and Z -45.30..+42.75 RPM. One-second logging can miss the
  exact displayed peak, so the operator's roughly 50 RPM display is compatible
  with these lower sampled extrema. The X/Y samples were fresh in all 150
  snapshots; Z was fresh in 138/150 and had a maximum observed sample age of
  1.951 s. The brief Z gaps remain a feedback-quality concern.
- This verifies that read-only telemetry changes when each wheel is turned by
  hand and supports the logical axis labels for this observation. It is not a
  powered motor test and does not verify RPM command output, controller limits,
  stop/coast-down, or motor-enabled USB control. The Cube profile still has
  `enable_three_axis_motor_check=false` and
  `enable_wheel_rpm_control=false`; targets were absent and no motor commands
  were sent.
- After the exact-threshold warning fix, rebuilt the same output-disabled
  profile with ESP-IDF **6.1.1**. Image:
  `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin`, 1,172,912 bytes,
  SHA-256 `3135616b4f63b5cbad93057576952a81d6d4aa7e128d19db2b225da3c0677680`.
  The build completed and fits the factory partition. It remains unflashed; the
  Cube continues running the previously verified image. No full backup or
  flash was performed during this read-only session.

## USB communication rechecked — 2026-12-04 23:55 UTC

- Windows again reports BUSID `1-1`, VID:PID `303a:1001`, state `Attached`.
- In the USB-enabled WSL context, `lsusb -d 303a:1001` found the Espressif
  device at Bus 001 Device 006. `/dev/ttyACM0` exists with `root:dialout`
  permissions, and `nunot` is in `dialout`; opening the serial port succeeds.
- A read-only Ground Station monitor already owned `/dev/ttyACM0` (PID 73796,
  `python -`, process start predates this check). Its existing log reported
  `connected=true`, `read_only=true`, and `rx_count=27,603` at the latest
  captured line; counts had advanced between the preceding one-second records.
  The latest records showed no wheel samples/targets, consistent with no
  commanded motor motion at that instant. The process was left undisturbed.
- A second standalone GET_CAPABILITIES/GET_STATUS probe timed out while trying
  to write to the serial port while that existing process owned it. Do not
  interpret that duplicate-probe timeout as a Cube disconnect. No motor command
  or firmware write was issued. Communication is confirmed by the live
  read-only Ground Station receive log; motor-output readiness is not implied.

## Controller speed-limit review — 2026-12-04

- Reviewed the actual local velocity encoder and the official moteus
  configuration reference. Our per-command `COMMAND_VELOCITY_LIMIT` is a
  trajectory limit. The current source comment correctly says it is not a
  measured-speed clamp. The moteus controller also exposes `servo.max_velocity`
  (output power is limited above this speed) and
  `servo.max_velocity_derate` (allowed output power reaches zero at
  `max_velocity + derate`). These controller-side values are the route to a
  hardware-enforced ceiling; the current local profile does not read or prove
  either setting. See the [moteus configuration reference](https://mjbots.github.io/moteus/reference/configuration/)
  and [CAN-FD protocol](https://mjbots.github.io/moteus/protocol/can/).
- The saved colleague handoff provides historical command/movement evidence,
  but the locally preserved demo folder currently contains only its README and
  `gravar.bat`; it has no controller configuration dump. The Cube’s current
  `MOTOR_DIAGNOSTICS` query reads runtime mode, speed, current, bus voltage,
  temperatures and fault, not persistent configuration.
- Therefore the user-confirmed X/Y/Z manual-turn mapping advances the physical
  wheel-map evidence, but it does not by itself authorize setting
  `velocity_profile_verified` or `output_limit_verified`. Next gate: obtain a
  read-only configuration dump from each controller, including at minimum
  `servo.max_velocity`, `servo.max_velocity_derate`, `servo.max_current_A`,
  position timeout behavior, and the output scaling/ratio. If that cannot be
  read through an existing interface, implement a diagnostic-stream audit path
  using the shared CAN receive owner before enabling RPM output.
- No settings were changed, no output-enabled image was built or flashed, and
  no motor command was sent in this review.

## 6,000 RPM demo range clarification and software verification — 2026-12-05

- The recovered Wi-Fi demo record already gives **6,000 RPM** as the UI's
  maximum velocity entry and **0.5 Nm** as its maximum torque entry. That is a
  demonstrated application/UI limit; no controller configuration dump in the
  saved project proves that 6,000 RPM is a factory `servo.max_velocity` value.
- The recorded physical X-wheel test was in **Torque** mode, with
  `SET_PWM [0.1,0,0]`. The demo normalized `0.1` against `0.5 Nm`, so the
  requested torque was `0.05 Nm`; telemetry reached 5,570 RPM. That result
  confirms a normalized torque setpoint does not itself impose an RPM ceiling.
  In the demo's **Velocity** mode, normalized `1.0` corresponds to the UI's
  6,000 RPM maximum. In our USB implementation, `SET_WHEEL_RPM` is an explicit
  RPM target and the Cube rejects targets above 3,000 RPM. The separate concern
  remains transient/measured overspeed and the controller-side cap, not whether
  the requested setpoint can be restricted to 3,000 RPM.
- Full native host build succeeded; CTest passed **82/82**. The first full
  Python run found three heartbeat-test fixture errors because its fake Station
  omitted `battery_motion_locked`; added that default to the test fixture, then
  reran the full suite successfully: **467 passed, 86 skipped**. Skips are
  optional network/live-hardware/display tests guarded by environment flags or
  unavailable display access. No test issued a motor command.
- `git diff --check -- Docs/integration/USB_MOTOR_CHECK_PROGRESS.md Tests/test_wheel_rpm_heartbeat.py`
  passed. The source change is test-only; Cube image, hardware configuration,
  and motor-output gates remain unchanged.

## Velocity-command readiness audit — 2026-12-05 01:54 UTC

- The operator asked to proceed with direct USB velocity commands and asked that
  the Ground Station be relaunched for test sessions. The existing read-only GS
  session was left untouched while reviewing the command path; for a physical
  test, start/reopen the connected GS before presenting the movement countdown.
- Re-read the active goal handoff and source gates. `SET_WHEEL_RPM` is mapped to
  moteus mode-10 position/velocity control: NaN position, target output-shaft
  rev/s, torque cap, watchdog, per-command trajectory velocity limit and
  acceleration. The Cube refreshes at 50 ms, the controller watchdog is 100 ms,
  and the host lease is 300 ms. The command handler rejects requests above the
  configured `maximum_wheel_rpm` (which itself must be at most 3,000 RPM).
- The 3,000 RPM test is not a hardware clamp. Measured overspeed is detected
  only when fresh CAN feedback is received; then the runtime sends stop. The
  actual moteus `servo.max_velocity` / derate remains unknown. The output code
  explicitly documents that a per-command trajectory limit is not a physical
  speed guarantee.
- The configured `MoteusMotorCheckProfile` has no accepted values in the
  checked-in/example profiles: every verification flag defaults false and the
  conversion, acceleration, torque, input range, current and stop/coast-down
  values default to zero. `board_profile.example.hpp` says to keep the route
  disabled pending review. The captured read-only profile in
  `chat_outputs/usb-motor-check-readonly/board_profile.hpp` does map nodes 1 on
  three buses and has 100 ms polling, 50 ms reply timeout and 500 ms freshness,
  but it configures no output profile and uses candidate three-CS wiring that
  conflicts with `PHYSICAL_HARDWARE_BASELINE.md`'s supplied single-MCP design.
  The actual controller configuration dump is still absent.
- The firmware stop path sends stop to all wheels, then considers a wheel
  stopped when fresh feedback reports mode 0, no fault, near-zero speed and
  current. However, the candidate profile has no reviewed/observed
  `stop_confirmation_timeout_us` or accepted coast-down dwell, and prior demo
  telemetry briefly conflicted with the operator's visual stop observation.
- Result: I did not enable the RPM handler, create an output-enabled image,
  flash, or issue a velocity command. Doing so would require inventing the
  controller output/torque/acceleration limits and accepting an unverified
  speed envelope. This does not meet the goal's explicit rule to withhold
  movement if the 3,000 RPM limit cannot be robustly enforced. No motor moved.
- Safe next step: add/enable a read-only moteus configuration query through the
  existing `MotorPoller` receive owner (the diagnostic frame codec exists but
  is not integrated into runtime), or retrieve per-controller configuration
  dumps through the colleague's known-good tool. At minimum capture node/bus,
  `servo.max_velocity`, `servo.max_velocity_derate`,
  `servo.default_velocity_limit`, `servo.max_current_A`, input voltage
  behavior, output ratio, and watchdog/timeout behavior. Then derive an
  approved low-speed profile and test its stop/coast-down behavior. Keep the
  Ground Station read-only and reopen it for the supervised test session.
- Follow-up research verified that moteus' diagnostic console supports the
  read-only commands `conf get <item>` and `conf enumerate`; avoid `conf set`,
  `conf load`, `conf write` and `conf default` during discovery. The official
  diagnostic protocol also notes that the console is intended to be used via
  `tview`, `moteus_tool --console`, or `multiplex_tool --console`. Reference:
  https://mjbots.github.io/moteus/protocol/diagnostic/ . The local project has
  only the diagnostic frame codec; no Cube TMTC command or user-facing GS flow
  currently integrates the config console. The running read-only GS session
  (command session 8703) was polled and remains live; it was not interrupted.

## Live read-only feedback recheck — 2026-12-05 02:00 UTC

- The existing Ground Station RX log is actively advancing (file modified at
  02:00:23 UTC); the running session 8703 remained open during this check. No
  second USB/CAN reader was started and no Cube command was sent.
- The latest 60-second slice contained 599 `MOTOR_SPEEDS` packets. X/Y/Z were
  marked valid in 597/599 each, with 595/599 packets having all three valid.
  The latest 10-second slice was 100/100 all-wheel valid; the latest packet was
  valid for all three. This is substantially better than the earlier part of
  the same long-running log, which had intermittent multi-second invalid
  intervals. It supports the operator's recent “consistent” observation for
  the current window but does not erase the earlier dropouts.
- Latest `MOTOR_DIAGNOSTICS` showed three controllers valid, all mode 0, all
  fault 0, and controller input-bus readings near 23.3–23.7 V. These controller
  bus values are not a fresh Cube battery-ADC measurement. Latest wheel speeds
  were effectively zero. The 60-second improvement is observational; no cause
  is proven and no firmware change was made during this interval.
- The feedback-only run is now suitable to continue read-only commissioning.
  Before motion, the missing controller configuration and output/stop profile
  must still be resolved; current fresh feedback alone does not establish a
  safe output profile or 3,000 RPM hard limit.

## Stop confirmation dwell guard — 2026-12-05 02:10 UTC

- Source review found both the direct RPM stop path and fixed sequential check
  could report stop confirmed from one near-zero sample. Added a configurable
  `stop_confirmation_dwell_us`: a stop remains pending until distinct, fresh
  post-stop feedback samples continue to satisfy mode-0, fault-free, near-zero
  speed/current checks across the full dwell. Re-reading one cached timestamp
  cannot advance it; a missing, stale, or out-of-band sample resets the dwell.
  The stop timeout remains separate and must cover coast-down plus the dwell.
- Dwell defaults to zero and the output adapter fails closed unless the dwell
  and feedback-timestamp source are supplied. No production profile or dwell
  was enabled or inferred. This means the current Cube remains read-only.
- Added/updated host regressions for distinct samples, repeated cached samples,
  timeout behavior and the disabled-by-default guard. Focused CTest passed 4/4
  (`control.motor_check`, `control.single_motor_pulse`,
  `control.single_motor_pulse_runtime`, `control.motor_check_runtime`).
- The first full CTest run exposed an existing expectation that relied on the
  previous default freshness window. The fixture now sets its intended 40 us
  freshness window explicitly. The focused runtime/motor group then passed
  6/6; a second full 82-test CTest run is in progress.
- ESP-IDF 6.1.1 read-only firmware build succeeded with this source. Image:
  `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin`, 1,173,232 bytes,
  SHA-256 `1ae3274e281db925a25a263067deccb88d4d5223ed95c60692f4851a1a0f6fe9`.
  Profile hash remains `e019d33f8f38e4a63ff04de5bec95b284ec4c7da94f93ae78ada0291230d5b6e`;
  it explicitly disables both motor command handlers and has an empty output
  profile. The image was not flashed. No motor command was sent.
- `git diff --check` passed. The existing read-only Ground Station monitor was
  left open; a separate serial reader was not started.
- The second full native run completed successfully after the test-fixture fix:
  CTest passed **82/82** in 68.19 seconds. `git diff --check` also passed.

## Live feedback degraded again — 2026-12-05 02:12 UTC

- Re-polled the running Ground Station session 8703; it remains live and the RX
  log advanced to 02:12:09 UTC. In its latest 10-second slice, 101 speed
  packets contained X/Y/Z valid in 77/77/72 packets, with all three valid in
  only 69/101. In the latest 60 seconds, all three were valid in 469/597.
  The newest packet had X/Y valid and Z invalid.
- This confirms the 02:00 high-validity window did not persist. Keep the Cube
  output disabled; do not treat the stream as ready for a physical velocity
  test. No second serial owner or motor command was introduced.

## Read-only image rebuild and live-log recheck — 2026-12-05 02:18 UTC

- Re-polled the existing Ground Station session 8703 and read its active log
  `chat_outputs/ground_station_motor_watch_freshness_fix_2026-12-05.jsonl`.
  The file advanced to 02:18:51 UTC; no additional serial reader was opened.
  In the latest 10 seconds, 57/101 speed packets had all three axes valid
  (X/Y/Z individually valid in 64/64/62). In 30 seconds, all axes were valid
  in 195/298. In 60 seconds, all axes were valid in 398/597, with X/Y/Z valid
  in 438/438/424 packets. The newest sample had all three axes valid. This is
  better than the immediately preceding capture but still shows substantial
  intermittent loss; it is not evidence of stable feedback for motion.
- Rebuilt the output-disabled ESP-IDF 6.1.1 image using the existing build
  tree. Build succeeded and the app remains within its partition. Image:
  `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin`, 1,173,232 bytes,
  SHA-256 `1ae3274e281db925a25a263067deccb88d4d5223ed95c60692f4851a1a0f6fe9`.
  It still disables all motor command/output handlers. No flash or motor
  command was made.
- Reran the relevant native motor/runtime checks:
  `ctest --test-dir chat_outputs/usb-motor-host -R 'motor_check|single_motor_pulse|runtime' --output-on-failure`;
  **6/6 passed**. `git diff --check` passed.
- The current WSL process has no `/dev/ttyACM*`; `lsusb` reports a libusb
  initialization permission error. The already-running Ground Station session
  can continue logging through its existing serial owner, but this process
  cannot take the required fresh full-flash backup or flash/restart the Cube.
  Therefore this is a software/read-only telemetry test only. Physical motor
  testing remains withheld until USB access is restored and the separate
  command-output/controller-limit gates are resolved.

## Poll retry isolation and receive counters — 2026-12-05 02:29 UTC

- The receive path previously restarted all three wheel queries on any CAN
  receive error, including wheels that had already replied. It now retries
  only outstanding wheel queries; send failures still retry the full request
  set because the failed request may not have reached its controller. MCP
  receive-FIFO overflow has its own `BusResult::Overflow` classification. The
  overflow event is acknowledged without flushing the FIFO; queued frames are
  handled by the existing drain logic.
- Added lifetime poll counters to `MOTOR_DIAGNOSTICS`: per-wheel query sends,
  accepted replies, timeouts and decode errors; per-bus receive errors, RX FIFO
  overflow events, drained frames and unmatched frames. The Ground Station
  validates the optional strict schema and displays query/reply/timeout and
  bus error/overflow totals in Cube Diagnostics. Existing firmware payloads
  without `poll_stats` remain accepted.
- Regression test covers X replying before a receive failure and confirms the
  retry sends only Y/Z; overflow is counted separately. Firmware TMTC tests
  assert counter serialization, and Python tests validate good and malformed
  counter objects.
- Validation: full native CTest passed **82/82**; after a small counter-storage
  refactor, the affected runtime/TMTC subset passed **3/3**. Full project Python
  suite using the preserved `.venv` passed **470 tests, 86 skipped**. (The first
  system-Python run could not import Pillow; no packages were installed.)
  ESP-IDF 6.1.1 read-only firmware build succeeded and fits the factory app
  partition. Image `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin`,
  size 1,176,000 bytes, SHA-256
  `4ad93362e1db328809d24300eed27e82dd27abee585d31858824b77dd65ac866`.
  `git diff --check` passed.
- This WSL process still has no `/dev/ttyACM*`; no backup, flash, or motor
  command was made. The image remains read-only. Thus the counter instrumentation
  is build- and host-test-verified, not yet live-Cube-verified. Existing live log
  evidence is unchanged and remains intermittent; a new post-flash capture is
  needed to determine whether retry isolation improves the data rate.

## Board report and controller speed-limit verification — 2026-12-05

- Reconciled the supplied single-module diagram with the operator's separate
  confirmation that the assembled Cube has three MCP2518FD Click modules.
  The operator reported JP4 Right = 40 MHz and Left = 20 MHz. Exact jumper
  position per module and each module's CS/interrupt-to-bus map were not
  recorded. The current read-only profile uses all 40 MHz and GPIO2/3/4 CS, so
  it remains a candidate and must not be used to enable motor output. Updated
  `PHYSICAL_HARDWARE_BASELINE.md` to preserve this assembled-Cube evidence and
  the remaining unknowns.
- Checked current upstream moteus documentation. `servo.max_velocity` limits
  output torque when measured speed is above its threshold, and
  `servo.max_velocity_derate` brings allowed output power to zero at
  `max_velocity + derate`. This is a useful controller-side overspeed guard,
  but it is not an instantaneous mechanical clamp: inertia can keep a wheel
  coasting above the threshold. The controller's speed-feedback and coast-down
  behavior must still be measured. References:
  [moteus configuration](https://mjbots.github.io/moteus/guides/configuration/),
  [configuration parameter reference](https://github.com/mjbots/moteus/blob/main/docs/reference/configuration.md),
  [velocity-limit behavior](https://mjbots.github.io/moteus/troubleshooting/limited-torque/).
- The colleague demo's recorded 6,000 RPM UI maximum is not evidence that each
  controller's saved `servo.max_velocity` is 6,000 RPM. A separate upstream
  moteus note describes 10 rev/s (600 RPM) as a development-kit default; the
  actual controllers may have been reconfigured. Preserve the user's request
  to use existing/factory controller settings: do not change them as a shortcut.
  Add a read-only per-controller config capture for `servo.max_velocity`,
  `servo.max_velocity_derate`, `servo.default_velocity_limit`, current limit,
  watchdog mode, and output scaling, or obtain the colleague's saved config
  dump. No configuration values were written.
- `git diff --check` remains clean after the documentation update. The new
  read-only image and poll counters remain unflashed because this WSL process
  still cannot access `/dev/ttyACM*`. No motor command was sent.

## Use the confirmed X/Y/Z feedback labels in shared GS views — 2026-12-05 02:35 UTC

- The saved 2026-12-04 manual-turn capture and operator report associate the
  three passive telemetry slots with logical X/Y/Z. Updated the reusable
  `MotorTelemetryModel` to expose those axis labels in Overview and Cube
  Diagnostics. The attitude wheel-speed readout/chart and Cube Diagnostics
  controller readback text now use X/Y/Z instead of generic W1/W2/W3. Controller
  node/bus and powered output/sign mapping remain explicitly unknown/unverified.
- Updated `MOTOR_CONTROL_OBJECTIVES.md` to mark passive X/Y/Z feedback labeling
  supported by hand-turn evidence, while keeping powered output mapping as a
  future hardware verification gate. Updated Ground Station README accordingly.
- Validation: motor-speed tests passed **11/11**. The combined Ground Station
  UI test module discovered 48 tests but skipped them because no Tk display is
  available in this process; there were no failures. `git diff --check` passed.
  No firmware build was needed for this UI-only change. The Ground Station was
  not relaunched because this session has no desktop display/USB device.

## Recheck for the supervised three-duration physical test — 2026-12-05 02:41 UTC

- Re-read the active physical-test goal and checked the current WSL runtime
  state. This process has no `/dev/ttyACM*`; `lsusb -d 303a:1001` fails with
  `unable to initialize libusb: -99`. `fuser` confirms there is no local
  `/dev/ttyACM0` to inspect. The environment has WSLg display variables, but
  no Ground Station GUI process is visible from this shell.
- The pre-existing read-only monitoring session 8703 remains alive and its
  log advanced to 02:38 UTC. In the newest 10 seconds, 82/88
  `MOTOR_SPEEDS` packets had all axes valid; over 30 seconds, 229/289 did; over
  60 seconds, 433/585 did. The latest packet had X/Y invalid and Z valid.
  This monitor is not evidence that the interactive Ground Station is visibly
  open, and the recent all-axis freshness is not adequate to authorize motion.
  No serial reader was started and no actuator command was sent.
- Confirmed the currently preserved app image is still the read-only build:
  `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin`, 1,176,000 bytes,
  SHA-256 `4ad93362e1db328809d24300eed27e82dd27abee585d31858824b77dd65ac866`.
  Build metadata confirms it compiles the ignored commissioning profile
  `chat_outputs/usb-motor-check-readonly/board_profile.hpp`, SHA-256
  `e019d33f8f38e4a63ff04de5bec95b284ec4c7da94f93ae78ada0291230d5b6e`. That
  profile enables read-only motor telemetry, but sets both motor command
  enables false and clears all actuator-output profiles. Its 3-bus, CS2/3/4,
  CAN-40-MHz and node-1-per-bus configuration is explicitly marked a
  commissioning candidate, not confirmed wiring. The checked-in generic
  `BoardProfile` defaults are also fail-closed, and the example profile leaves
  verification flags false. Therefore the currently flashed image cannot
  execute the requested physical velocity test as-is. The exact module-to-
  bus/node map and controller limits/velocity configuration still have not
  been verified for an output-enabled profile.
- Re-ran full native CTest: **82/82 passed**. Re-ran the preserved project
  Python suite: **470 passed, 86 skipped** (network/live-hardware tests require
  explicit environment gates). These are software results only; neither suite
  moves physical motors. No ESP-IDF rebuild was needed: the read-only image is
  newer than the motor/runtime source files it contains, and the later changes
  in this worktree are Ground Station/UI-only.
- The three-duration physical test did not start: USB is inaccessible to this
  process, recent feedback is intermittent, the active image disables output,
  and a verified output/controller profile is absent. Preserve the running
  read-only monitor and do not send motor commands. Next, restore USB access
  to this WSL environment, then resolve the controller route/configuration and
  stop/overspeed gates before preparing any command-enabled image.

## Independent moteus and MJ5208 source review — 2026-12-05 02:42 UTC

- Rechecked the official moteus control-mode, register, and configuration
  documentation. The command used by our current USB velocity writer is mode
  10 (moteus position mode): position register `0x020` is NaN, velocity
  register `0x021` is in output revolutions/second, torque ceiling `0x025` is
  supplied, and the watchdog is carried in `0x027`. Our Cube converts requested
  RPM to output turns/second. Register `0x002` is measured output speed in
  rev/s, converted to RPM by multiplying by 60. The official guide explicitly
  treats this as the integrated position/velocity control mode; “velocity mode”
  is useful shorthand but not the protocol mode name.
- Official configuration guidance says `servo.max_current_A` constrains phase
  current, `servo.max_velocity` is a controller-side speed limit, and
  `servo.default_velocity_limit` / acceleration / jerk settings affect how
  commanded trajectories are reached. It also says development-kit defaults
  are chosen for human-visible motion. Thus a valid CAN reply, zero fault, or
  high requested RPM alone does not establish that the wheel reached its target
  or that this Cube has the required 3,000 RPM ceiling. We still need a
  read-only configuration capture or independently verified saved settings.
- Reviewed public project `harrison-powe/hello-motion`, which identifies the
  exact bare actuator family (moteus r4.11 + mj5208) and documents a scripted
  commanded-versus-measured velocity sweep. Its README reports that 12 rev/s
  requests flattened at exactly 8 rev/s, matching
  `servo.default_velocity_limit=8`, with no controller fault; after changing
  its own bench controller configuration, its test tracked through 32 rev/s.
  This supports logging actual speed, target, ratio, torque and configuration
  together. It is that project's bench setup (including its 24 V supply), not
  evidence of our Cube's limits or safe settings, and none of its configuration
  changes should be copied blindly.
- Sources reviewed:
  [official control modes](https://mjbots.github.io/moteus/guides/control-modes/),
  [official register reference](https://mjbots.github.io/moteus/protocol/registers/),
  [official configuration guide](https://mjbots.github.io/moteus/guides/configuration/),
  [public MJ5208/moteus bench project](https://github.com/harrison-powe/hello-motion).
  This research changes no firmware, controller settings, or hardware state.

## Read-only monitor freshness update — 2026-12-05 02:42 UTC

- The pre-existing monitor log continued advancing during the software suites;
  its file modification time is 02:42:48 UTC. In the newest 10 seconds, all
  three axes were valid in 63/101 packets; in 30 seconds, 194/299; in 60
  seconds, 364/598. The latest packet happened to have all axes valid, but
  current-window continuity remains poor. This confirms that the stream is not
  reliable enough for movement even when the most recent sample looks good.
- No fresh Cube serial device or interactive Ground Station process became
  available in this WSL command environment. The monitor remains read-only;
  no actuator command was sent.

## Read-only poll-counter firmware flashed and monitored — 2026-12-05 02:55 UTC

- The ordinary sandbox still did not expose `/dev/ttyACM0`, but an elevated
  read-only check found the attached ESP32-S3 (revision v0.2) at that path.
  The only port owner was the existing read-only Ground Station monitor. It was
  closed before the backup; after flash, the visible Ground Station monitor
  was reopened and is now the sole serial owner.
- Fresh full flash backup made before writing:
  `chat_outputs/recovery-2026-12-05/cube-flash-before-poll-counters-0245.bin`,
  exactly 8,388,608 bytes, SHA-256
  `cc192614dd8fc8829c45e13803023c8289111df8b341e43398bb1eb372889759`.
- Flashed only the factory app partition at `0x20000` using ESP-IDF 6.1
  esptool 5.7.0:
  `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin` (1,176,000
  bytes, SHA-256
  `4ad93362e1db328809d24300eed27e82dd27abee585d31858824b77dd65ac866`).
  esptool reported `Hash of data verified`; an independent app-range readback
  of exactly 1,176,000 bytes at `0x20000` matched the same SHA-256. The
  bootloader, partition table, NVS, OTA metadata and other app ranges were not
  written. No motor command was sent.
- The image's ignored board-profile header has SHA-256
  `e019d33f8f38e4a63ff04de5bec95b284ec4c7da94f93ae78ada0291230d5b6e`. It
  uses the three-bus candidate map and enables motor **readback only**; both
  command flags remain false and the motor-output configuration is empty.
  The candidate CS/bus and common 40 MHz clock settings are still unverified
  against the fitted modules and their JP4 positions. Do not treat this image
  as command capable.
- Reopened the visible Ground Station with the existing monitor wrapper in
  read-only serial mode. Its log is
  `chat_outputs/ground_station_motor_watch_after_poll_counters_2026-12-05.jsonl`.
  At 02:53:50 UTC it contained 1,691 speed records and 1,187 diagnostics
  records. In the newest 10 seconds, 97/100 packets had all axes valid; in 30
  seconds, 296/299; in 60 seconds, 576/597. X/Y/Z were individually valid in
  582/597, 581/597 and 584/597 samples in that last minute. Latest diagnostics
  reported all three controllers valid, mode 0 and fault 0. This supports a
  much better recent read-only stream, while still showing a few validity
  gaps; no wheel was driven and no movement result is claimed.
- The new lifetime counters localize the residual behavior: queries/replies
  accepted were X `997/997`, Y `997/997`, Z `1448/996`; timeouts were
  `0/0/451`, drained late frames `0/0/378`, unmatched frames `0/0/2`, with no
  bus receive errors and no RX FIFO overflows. This is evidence that delayed
  replies are concentrated on candidate bus 2/Z; it does not prove whether
  timing, clock selection, wiring, or another controller-side condition causes
  them. It also shows no evidence that normal FIFO clearing is causing the
  observed gaps; the code counts late-frame draining separately from overflow.
- The project-wide host checks just completed successfully on the current
  worktree: CTest **82/82 passed**; Python **470 passed, 86 skipped**;
  `git diff --check` passed. These remain software-only checks.
- Physical three-axis RPM tests still cannot begin. The flashed image is
  read-only; the current Ground Station monitor is explicitly read-only; the
  exact board/controller configuration and a verified controller-side
  3,000 RPM envelope are not known; stop/coast-down has not been measured on
  this USB firmware. Keep the Ground Station open and output disabled while
  resolving those gates.

## Age-aware read-only Ground Station check — 2026-12-05 03:03 UTC

- Rechecked the Cube in the hardware-enabled environment: `lsusb -d 303a:1001`
  identifies the Espressif USB JTAG/serial device and `/dev/ttyACM0` exists. The
  only owner is the existing Ground Station process (PID 106537), launched via
  `tools/ground_station_motor_watch.py` with `--read-only`; the Tk window title
  is `CUBE ADCS | GROUND STATION | READ ONLY`. No second serial reader was
  started.
- Captured the visible Ground Station window at 03:00:07 UTC to
  `chat_outputs/ground_station_readonly_2026-12-05_0259.png` (1440×940,
  SHA-256 `ee8476652910cab7898b411a57898ce03efe95b71acc58cbe3f61d77492421fd`).
  It shows the USB link connected, live IMU/camera panels and motor readings
  marked `STALE` (roughly 1.3–1.7 seconds). At that same time, the raw serial
  capture contained valid motor packets, but the newest per-axis source samples
  were approximately 0.96–1.00 seconds old. Therefore the Ground Station's
  stale indication was appropriate: a wire packet's `valid=true` flag alone
  does not guarantee a fresh underlying CAN measurement. Earlier packet-valid
  percentages must not be used as freshness percentages.
- Preserved the most recent minute of raw motor speed/diagnostics records at
  `chat_outputs/ground_station_motor_readonly_capture_2026-12-05_0303.jsonl`,
  597 `MOTOR_SPEEDS` records plus diagnostics, 612,591 bytes, SHA-256
  `d78b0a95dd340ef38a7d2fd562621fd6a79ebbba423e650dea7d808ba779e584`.
  Freshness was recomputed from each moteus sample timestamp, packet receive
  time and the 0.5-second Ground Station threshold. In its latest 10 seconds,
  X and Y were fresh in 99/100 packets and Z in 98/100; in the full minute, each
  axis was fresh in 569/597 packets. Largest source-sample timestamp gaps in
  that minute were X 1.154 s, Y 1.162 s and Z 1.180 s. The latest read-only
  diagnostics show controller mode 0 and fault 0 for all axes. These are idle
  observations, not proof of output routing or a physical stop after a command.
- This resolves the apparent conflict between the earlier raw monitor and the
  screenshot: monitoring had counted valid payload flags without measuring the
  age of the source samples; the UI correctly marked the old measurements stale.
  Recent feedback is substantially improved, but still has sub-second gaps, and
  the UI screenshot proves it is not continuously fresh across the whole
  session. The firmware currently flashed is read-only and cannot move motors.
- Remaining physical-test gates are unchanged: no verified output-enabled
  board profile, unresolved module CS/INT/clock-to-bus map, no read-only capture
  of this Cube's moteus velocity/current/watchdog configuration, no verified
  controller-side 3,000 RPM cap, and no physical USB stop/coast-down result.
  Controller-reported bus voltage is around 23 V in the logs, but this is not a
  separately verified battery-pack/cell measurement. No movement command or
  flash was performed during this check.

## Read-only controller-limit retrieval path — 2026-12-05 03:08 UTC

- Primary-source research found a deterministic, non-writing way to inspect the
  fitted moteus limits: the official diagnostic protocol supports `conf get
  <item>` for a single parameter and `conf enumerate` for all configurable
  values. Official `moteus_tool --dump-config` also prints a full configuration
  dump. The `conf write` operation is separate and must not be used. The
  official guide identifies `servo.max_velocity` as a controller-side speed
  ceiling (above which no torque is produced); `servo.max_current_A` bounds
  phase current, while default velocity/acceleration/jerk limits shape the
  trajectory. Sources: [diagnostic protocol, `conf get` and `conf enumerate`](https://mjbots.github.io/moteus/protocol/diagnostic/),
  [`moteus_tool --dump-config`](https://blog.mjbots.com/2023/11/01/moteus_tool-restore-config/),
  [controller configuration and velocity/current limits](https://mjbots.github.io/moteus/guides/configuration/).
- The current repository already has a bounded, read-only moteus diagnostic
  frame codec (`motor_transport/moteus_diagnostic.*`), but no Cube runtime/TMTC
  request that returns controller configuration. `MotorPoller` is the single
  CAN receive owner; a new query must be routed through that owner rather than
  adding another consumer to the shared CAN FIFO. This gives a concrete USB
  path to obtain each controller's saved limit without writing configuration
  or using the colleague's Wi-Fi bridge. The active output-disabled image has
  not been modified for this query.
- Next software task: add a narrowly scoped read-only query for the required
  speed/current/trajectory parameters, implement it inside the existing poller
  receive ownership, return the controller identity and exact textual result
  over USB TMTC, and test framing, response timeout, partial replies, and the
  invariant that no `conf set`, `conf write`, or motor-mode command can be sent.
  Only after those readings and the existing feedback freshness/stop gates are
  established can a command-enabled image be considered. Any flash still
  requires a fresh verified 8 MiB backup and readback/hash record.

## Clarification: operational read/query route is proven, output limits are not — 2026-12-05 03:09 UTC

- The read-only image's repeated `query_diagnostics` requests and accepted
  replies provide stronger evidence than the earlier static pin review: the
  configured three-bus SPI/CAN route reaches moteus node 1 on each of logical
  X/Y/Z, and carries CAN-FD requests and replies. The operator's prior manual
  X/Y/Z hand-turn test independently associated the feedback slots with the
  three logical axes. The configured three-CS/40 MHz candidate is therefore
  **functionally validated for read/query telemetry on this assembled Cube**;
  the earlier notes calling all three read buses unverified are stale. This
  does not physically identify each Click module or its JP4 label, prove an
  actuator command has been sent on those routes, or establish safe output
  limits. Keep those claims separate.
- Since the controller query path is already present and functioning, add the
  configuration readback through the existing `MotorPoller` owner as described
  above. Do not start a parallel CAN receive consumer. Once `servo.max_velocity`
  and current/trajectory settings are read from all three controllers, review
  a low comparison target and whether the feedback/stop gates can support a
  timed movement test. Do not infer the command route's physical behavior from
  passive hand-turning alone.

## Per-bus polling isolation fix and hardware access recheck — 2026-12-05 03:30 UTC

- Re-evaluated freshness using source sample timestamps rather than packet
  `valid[]` flags. A newer read-only capture showed the Z controller query path
  timing out repeatedly (5,675 timeouts versus 6,390 accepted replies), while X
  and Y each had 6,390 accepted replies and no timeouts. The global poller
  state let Z's receive/drain/retry cycle delay the next polling round for X/Y.
  A packet can therefore arrive over USB while its underlying RPM samples are
  already stale; this is a firmware scheduling issue, not just a plot scale
  issue.
- Changed `MotorPoller` to maintain independent receive, timeout, drain and
  retry schedules per physical CAN bus while retaining one receive owner per
  bus. A missing bus now retries its own pending wheel slots without blocking
  healthy buses. Added lifetime query/reply/timeout/error/drain counters to
  the returned diagnostic structure. Read-only polling remains query-only;
  this change adds no motor command path or output enablement.
- Added a regression case with X/Y/Z on separate buses and no Z response. It
  checks that X and Y receive fresh follow-up samples while Z is still waiting
  for drain/retry. The focused native runtime test passed, and the complete
  CTest suite passed **82/82** with zero failures. `git diff --check` passed.
- Preserved the prior ignored read-only firmware image before rebuilding it:
  `chat_outputs/cube_adcs-readonly-before-per-bus-poll-fix-20261205.bin`,
  1,176,000 bytes, SHA-256
  `4ad93362e1db328809d24300eed27e82dd27abee585d31858824b77dd65ac866`.
  ESP-IDF 6.1 / Python 3.14.4 successfully rebuilt the read-only app from the
  current source. New image:
  `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin`, 1,176,272 bytes,
  SHA-256 `0ee1da298e66a6024804328f685f8e5d0a2bae29273752659a7169b5066425b7`.
  It was built with the existing outputs-disabled profile; it has not been
  flashed. This hash is an app image hash, not evidence that the Cube runs it.
- Rechecked hardware from the current command shell after the build: `lsusb`
  failed with `unable to initialize libusb: -99`, and no `/dev/ttyACM*` device
  was visible. The previously documented 03:17 WSL hardware-environment
  observation and this shell's current lack of device access differ. No serial
  port was opened, no backup was taken, no flash was attempted, and no movement
  command was sent in this step.
- Physical testing remains gated. The new image must first be flashed only
  after a fresh 8 MiB full-flash backup is made and hash-verified in a shell
  that can access the USB device. Then reopen the read-only Ground Station and
  confirm sustained source-sample freshness on all axes. Still required before
  any wheel movement: current operator readiness, verified controller-side
  velocity/current configuration and safe target, command-enabled USB image,
  firmware speed enforcement, and measured stop/coast-down confirmation. Do
  not interpret this read-only build or previous colleague Wi-Fi motor motion
  as an output test of our USB firmware.

## Per-bus polling image flashed; one-minute read-only verification — 2026-12-05 03:38 UTC

- Used the hardware-enabled shell after the ordinary sandbox could not open
  libusb. Confirmed ESP32-S3 `303a:1001` at `/dev/ttyACM0`; before interacting,
  PID 106537 was verified as the only serial owner and was the existing
  read-only Ground Station monitor. Its latest log showed the old firmware's
  repeated Z-bus timeouts and invalidated all three displayed RPMs. Closed this
  process cleanly before the backup; no second serial reader was used.
- Fresh full flash read before writing:
  `chat_outputs/recovery-2026-12-05/cube-full-before-per-bus-poll-fix-0330.bin`,
  8,388,608 bytes, SHA-256
  `199b09aa48e05c0d6ac69cdaed019428c14b8833132dd1d702964637dd11c70a`.
- Independently checked the image before flash: `enable_three_axis_motor_check`
  and `enable_wheel_rpm_control` are both false, and motor-output profiles are
  empty. The ignored profile hash is
  `e019d33f8f38e4a63ff04de5bec95b284ec4c7da94f93ae78ada0291230d5b6e`.
  The app image is 1,176,272 bytes, SHA-256
  `0ee1da298e66a6024804328f685f8e5d0a2bae29273752659a7169b5066425b7`.
- With ESP-IDF esptool 5.7.0, wrote only the app image at verified factory
  application offset `0x20000`. The tool reported `Hash of data verified`.
  Read back exactly 1,176,272 bytes from `0x20000`; the readback SHA-256 is
  identical to the built image. No blanket erase, motor command, controller
  setting write, or low-battery deep-sleep action occurred.
- Reopened the existing `.venv` Ground Station wrapper, now as the sole USB
  owner in read-only mode. Its title was `CUBE ADCS | GROUND STATION | READ
  ONLY`; USB TMTC, camera and IMU were live. Captured the screen at 03:37:28
  UTC in `chat_outputs/ground_station_per_bus_retry_2026-12-05_0336.png`
  (1440×940, SHA-256
  `94c177bb9933131fc7d8d5df1d5bb644c7ca052e81f685582191c9f974a5f752`). At
  that instant all three axes displayed LIVE, near-zero measured RPM, mode 0,
  fault 0. This is a point-in-time screenshot, not proof of continuous Z
  feedback.
- Analyzed the subsequent 59.84-second source-timestamp-aware capture in
  `chat_outputs/ground_station_motor_watch_per_bus_retry_2026-12-05.jsonl`.
  X was fresh in 596/596 speed packets (maximum source-sample gap 0.211 s);
  Y was fresh in 596/596 (maximum gap 0.202 s). Z was fresh in only 255/596
  (267/596 payload-valid; maximum source-sample gap 3.917 s). At the final
  record all controllers reported valid, mode 0, fault 0. The poller counters
  then showed X queries/replies 1598/1595, Y 1599/1599, Z 1043/305; Z timeouts
  728, reply errors 10, drained frames 207, unmatched frames 202. Thus the
  per-bus change removed Z's ability to stall X/Y, and X/Y are now continuously
  fresh in this window; it did not repair Z's unreliable replies. A single
  screenshot where Z is fresh must not conceal the minute-long gaps.
- Controller input-voltage telemetry in the diagnostic stream was about 23.1–
  23.5 V during this read-only window. This is controller-reported bus voltage,
  not the separate battery ADC/pack measurement, so it is not claimed as a
  verified pack/cell state. The live controller mode/fault and near-zero
  readings show idle at those samples only.
- No physical movement was attempted. The flashed image remains output
  disabled; the operator had not yet reconfirmed current presence/readiness;
  the Z measurement path fails the continuous-freshness gate; no per-controller
  `servo.max_velocity`/current/trajectory configuration has been read from this
  Cube; and no USB command/stop/coast-down behavior has been physically
  measured. Do not start the nine movement checks until those gates are met.

## Primary-source protocol cross-check — 2026-12-05 03:42 UTC

- Rechecked the current official moteus references while interpreting the USB
  command path. Protocol mode 10 is **position mode**; velocity control is
  implemented by sending a NaN position plus a velocity target in output-shaft
  revolutions/second. Register `0x028` is the per-command trajectory velocity
  limit, `0x029` acceleration limit, `0x025` output torque limit, and `0x027`
  watchdog. The firmware's RPM-to-rev/s conversion and separate measured
  speed telemetry match this representation. We must call it “velocity control
  using position mode 10,” not claim mode 10 itself is a distinct velocity
  mode. Sources: [control modes](https://mjbots.github.io/moteus/guides/control-modes/)
  and [register reference](https://mjbots.github.io/moteus/protocol/registers/).
- Mode 0 is the stopped state and disables the motor driver; it is not a
  mechanical brake. Therefore every test must continue to rely on measured RPM
  through coast-down and cannot equate STOP ACK with zero speed. The official
  diagnostic reference provides `conf get <item>` and `conf enumerate` for
  reading controller configuration, while `conf set`/`conf write` are separate
  modification operations. No configuration write is authorized for this
  test. Sources: [register reference](https://mjbots.github.io/moteus/protocol/registers/)
  and [diagnostic protocol](https://mjbots.github.io/moteus/protocol/diagnostic/).
- Official configuration docs describe `servo.max_velocity` as the
  controller-side speed limit, `servo.max_current_A` as the phase-current
  limit, and the default velocity/acceleration/jerk values as trajectory
  settings. A request cap in our firmware and the per-command trajectory limit
  do not prove the fitted controller's persistent configuration. These values
  still need a read-only capture from all three moteus nodes before movement.
  Source: [moteus configuration guide](https://mjbots.github.io/moteus/guides/configuration/).

## Read-only telemetry comparison and test gate — 2026-12-05 04:09 UTC

- Reopened the local Ground Station in read-only mode. The visible Tk window is
  titled `CUBE ADCS | GROUND STATION | READ ONLY` (1440×940). Process PID
  112619 is the sole owner of `/dev/ttyACM0`; no second serial reader was
  started. The enhanced capture records `MOTOR_SPEEDS`, `MOTOR_DIAGNOSTICS`,
  `BATTERY_DATA`, acknowledgements and outgoing command attempts separately.
- Preserved a point-in-time copy of the active capture at
  `chat_outputs/ground_station_motor_complete_capture_2026-12-05_0408-snapshot.jsonl`,
  2,999,154 bytes, SHA-256
  `29660923e34bd8e9e58613c89987fe2bac12e91507544e63b92e0a20bd7a64b2`.
  The file is ignored under `/chat_outputs/`; it remains local evidence.
- Over the most recent 59.93 seconds of the capture, the Ground Station
  received 598 speed packets. Wheel X had 598/598 valid samples (maximum
  sample-time gap 0.201 s); Wheel Y had 598/598 (0.204 s); Wheel Z had only
  572/598 valid (maximum gap 1.039 s). The latest reported relative speeds
  were near zero (approximately -0.05, -0.03 and -0.04 rad/s respectively),
  but Z freshness still fails the preflight requirement for a controlled
  movement test. Do not treat intermittent Z data as continuously measured.
- Battery telemetry during this read-only window reported about 24.76 V pack
  and 4.128 V/cell-equivalent average; warning and critical flags were false.
  This is the Cube's live ADC-derived estimate and was not independently
  calibrated here. All three controller diagnostics at the latest samples
  showed mode 0, fault 0, and valid controllers. These observations establish
  an idle read-only state only.
- The enhanced capture contains zero outgoing command records in this recent
  window. No wheel RPM/torque command, stop test, or physical movement was
  attempted. The current flashed image remains the outputs-disabled profile
  (readback app hash
  `7bfed7447e11a529cb3941902a2e747222d8f71a30ffa1b026c2a7f373a81449`).
- The 75 ms profile improves on the tested 100 ms timeout window, while the
  20 MHz Z override produced no accepted Z replies. The restored profile is
  40 MHz for all buses with a 75 ms reply window. Despite that improvement,
  Z still has intermittent stale/missing samples; the 50 ms, 75 ms, 100 ms and
  20 MHz experiments do not establish a reliable command-time feedback gate.
- Current blockers before any movement: Z sample freshness must be reliable;
  the output-enabled image and firmware-enforced speed bound have not been
  verified on hardware; controller persistent velocity/current limits are not
  yet read from all three nodes; and current operator readiness has not been
  reconfirmed for this goal. Continue read-only diagnosis and preserve the
  Ground Station session. Do not issue movement commands until each gate is
  explicitly satisfied and logged.

## Follow-up live capture — 2026-12-05 04:14 UTC

- Continued observing the already-open Ground Station without reconnecting or
  opening another serial reader. PID 112619 remained the sole owner of
  `/dev/ttyACM0`; the active capture contained zero outgoing TX command
  records in the measured window.
- In the latest 59.98 seconds, the Ground Station received 597 speed packets.
  X and Y were valid in 597/597 packets (maximum source-sample gaps 0.207 s
  and 0.112 s). Z was valid in 596/597, but its maximum source-sample gap was
  0.650 s. Current per-bus cumulative counters showed 3,625 Z queries, 2,949
  accepted replies and 661 timeouts. This window is better than the prior
  04:09 window, but still includes a Z interval exceeding the 500 ms feedback
  freshness bound; a good average must not hide that stale interval.
- Latest diagnostic sample showed all three controllers valid, mode 0, fault
  0. No RPM/torque command was sent and no physical motor was moved. This does
  not verify output-side configuration or stop/coast-down behavior.
- Preserved the active read-only capture at
  `chat_outputs/ground_station_motor_complete_capture_2026-12-05_0414-snapshot.jsonl`,
  9,318,602 bytes, SHA-256
  `d1408e2e2edbfda194948342f2a81f649a444eb3f3bd75d6aac222a5a75709d7`.
  The artifact remains local and ignored by Git.
- Current operator presence/readiness has not been reconfirmed in this goal.
  The outputs-disabled firmware and unread controller limits remain movement
  gates even if a future feedback window has no Z gaps.

## Ten-minute freshness audit — 2026-12-05 04:17 UTC

- Recomputed source-sample gaps from the still-running read-only Ground
  Station capture. In the latest 60 seconds X/Y had 599/599 valid samples
  and maximum gaps of 0.211/0.199 s; Z had 596/599 valid samples and four
  gaps above 500 ms, maximum 0.794 s. In the latest 300 seconds, Z had 2,956
  valid samples of 2,983, with 17 gaps above 500 ms and a 0.920 s maximum. In
  the latest 600 seconds, it had 5,022/5,211 valid, with 83 gaps above 500 ms,
  nine above 1 s, and a 2.249 s maximum. X/Y had no gaps above 500 ms in these
  windows. This repeated evidence confirms the Z feedback path is not yet
  sufficiently fresh for the requested nine physical runs.
- The Ground Station process remained PID 112619 and the sole owner of
  `/dev/ttyACM0`; no outgoing motor commands were recorded. The image remains
  outputs disabled; latest controller mode/fault observations remain 0/0.
- Preserved the current local evidence copy at
  `chat_outputs/ground_station_motor_complete_capture_2026-12-05_0417-snapshot.jsonl`,
  12,298,622 bytes, SHA-256
  `88214594a9f4bdb0a5165029bf69f5d6c885ba9c5f23a8137f6a92433cc6fcdc`.
- The active worktree includes a read-only moteus diagnostic frame codec, but
  no complete USB TMTC command path to request and display controller
  configuration. The documented next implementation remains to add a
  whitelisted `conf get` request through the existing CAN receive owner (not
  a second consumer), then return exact values for each controller over USB.
  No configuration write may be sent. This configuration-readback task is
  still unimplemented and is required before reviewing the physical speed
  target and output profile.

## Read-only controller-config query implementation — 2026-12-05 04:36 UTC

- Implemented the missing `GET_MOTEUS_CONFIG` USB/TMTC request and
  `MOTEUS_CONFIG_DATA` response. The request accepts one wheel index and one
  parameter from a strict read-only whitelist covering velocity, acceleration,
  current and timeout limits. It does not expose `conf set` or `conf write`.
  The Ground Station command console receives the shared command schema; the
  response type is reserved as a downlink. The protocol is documented in
  `Shared/protocol/TMTC_ICD.md`.
- The Cube runtime refuses this query whenever either wheel-RPM control or the
  three-axis motor-check output profile is enabled. The query goes through the
  existing `MotorPoller` bus callbacks, takes the CAN owner lock, and advances
  the feedback epoch before and after the diagnostic transaction so ordinary
  telemetry resumes only after a quiet drain. It does not add a competing CAN
  receive owner. These are source/test guarantees; controller behavior on the
  physical Cube has not yet been queried.
- Validation on the current worktree: ESP-IDF 6.1 incremental firmware build
  completed in `chat_outputs/usb-motor-check-readonly-build`; the resulting
  `cube_adcs.bin` SHA-256 is
  `b4ffd3cb6ec4be5a83d33983cad9784e93b5c37869e56fd7d9000665f72d1f02`.
  It is built with the local three-wheel read-only profile at
  `chat_outputs/usb-motor-check-readonly/board_profile.hpp`: motor feedback is
  enabled, but both actuator enable flags are false and all motor-output
  profiles are empty. This artifact has not been flashed, and it is not the
  currently verified image on the Cube.
- Rebuilt the native host targets successfully. Direct runtime, motor-check
  runtime, TMTC session, and motor-transport executables all returned success.
  The two focused Python command-schema tests passed. `git diff --check` was
  clean. The Python venv printed a path-normalization warning because it is
  reached through `Tests/../.venv`; both tests nevertheless ran successfully.
- The current shell does not expose `/dev/ttyACM0`, so I could not take the
  required fresh full-flash backup, flash this diagnostic image, or query the
  controller parameters. The prior 04:17 capture remains evidence of the
  earlier read-only session only. Current operator presence/readiness also
  has not been confirmed. No USB motor command was sent and no physical motor
  moved.
- Next safe action: restore WSL USB access and the visible read-only Ground
  Station; stop its serial owner in a controlled way; take and verify a fresh
  8 MiB full-flash backup before any flash; then install this outputs-disabled
  image and verify firmware identity/telemetry. Query the whitelisted config
  parameters from each reachable node and save the exact raw responses. If
  Z freshness remains outside the test gate, continue diagnosing that path;
  do not start a movement check. Reconfirm operator readiness before the
  first movement and before each named countdown.

## Fresh backup, outputs-disabled config image, and live query — 2026-12-05 04:47 UTC

- The earlier default shell did not expose `/dev/ttyACM0`, but the
  hardware-enabled shell did. It identified the ESP32-S3 at VID:PID
  `303a:1001`; the existing read-only Ground Station was the sole serial
  owner. I stopped that instance before accessing the flash.
- Took a new full-flash backup before changing firmware:
  `chat_outputs/cube-full-flash-pre-config-query-20261205.bin`, exactly
  8,388,608 bytes, SHA-256
  `6ba9e8b7cb00ffdc8c05dcfd71c56c4a64bde7356fc297ad86c1b89e07a84fa0`.
  The local file is preserved. Rollback is a full 8 MiB write from offset 0
  using this file; no blanket erase was run.
- Flashed only the app partition at `0x20000` from
  `chat_outputs/usb-motor-check-readonly-build/cube_adcs.bin` (1,182,064
  bytes; SHA-256
  `b4ffd3cb6ec4be5a83d33983cad9784e93b5c37869e56fd7d9000665f72d1f02`).
  esptool verified the write; a separate readback from `0x20000` matched the
  image byte-for-byte and has the same SHA-256. The profile keeps both motor
  output enable flags false and leaves all output profiles empty.
- Reopened the read-only Ground Station as the sole USB owner. Live telemetry
  reported all three controller slots valid, mode 0 and fault 0 at idle; the
  pack ADC estimate was about 24.7 V / 4.12 V average per cell. These are
  present readings, not an independent battery calibration. The visible
  process is now `tools/ground_station_motor_watch.py` with
  `--read-config`; its local capture is
  `chat_outputs/ground_station_motor_config_capture_2026-12-05.jsonl`.
- Added `GET_MOTEUS_CONFIG` to the Ground Station’s read-only command allowlist
  and added a regression assertion that the config query is allowed while
  motion commands remain blocked. The focused Tk test passed with the desktop
  display enabled; the same test is skipped in a non-display shell. Python
  syntax compilation passed for the UI, test, and capture helper.
- The helper sent the 24 whitelisted parameter queries (eight parameters for
  each of wheels 1–3). It received 14 `MOTEUS_CONFIG_DATA` records, of which
  one was whitespace-only (`Wheel 3 / servo.max_velocity_derate`); ten
  requests returned `COMMAND_REJECTED` with `NOT_ALLOWED_NOW`. Therefore this
  is only partial configuration evidence. The exact raw responses and
  request/rejection sequence are preserved in the JSONL capture; do not infer
  missing values or accept the blank result.
- Read values included `servo.max_velocity=500`,
  `servo.max_velocity_derate=2`, `servo.default_accel_limit=50`,
  `servo.max_current_A=100`, `servo.default_timeout_s=0.1`, and
  `servo.timeout_max_torque_Nm=5` on Wheels 1 and 2. Wheel 2 also returned
  `servo.timeout_mode=12`. `servo.default_velocity_limit` was not obtained
  for any wheel; Wheel 1 `servo.timeout_mode` was also rejected. Wheel 3 did
  not return a usable value for any queried parameter. These are raw values;
  their parameter units/semantics must be confirmed against the controller
  documentation before use. They do not prove an active physical clamp.
- Preserved a telemetry/config snapshot at
  `chat_outputs/ground_station_motor_config_capture_2026-12-05_0444-snapshot.jsonl`,
  5,144,022 bytes, SHA-256
  `a252299c132e5e04f6a3d19984a07d15c9036d424caa3defd8b033e74966083c`.
  In a one-minute window after the query sequence, Wheels 1 and 2 had 596/596
  valid speed packets and maximum source-sample gaps of 0.216 s and 0.204 s.
  Wheel 3 was valid in only 317/596 packets and had a 3.258 s maximum
  source-sample gap. Thus Z remains a hard stop gate for physical movement.
- The first implementation pass exposed two issues: the UI read-only allowlist
  initially blocked the new read command (fixed and tested), and the current
  Cube callback returns a whitespace-only line as a successful response. The
  ten generic rejections also lack enough detail to distinguish busy CAN
  ownership from a controller timeout or an unsupported saved parameter.
  Before depending on this path, add a non-whitespace result check and
  improve diagnostic failure reporting; then rebuild, back up again before
  flashing, and retest only the missing read-only values. No motor command was
  sent and no physical motor moved.
- Current blockers remain: incomplete controller config for Wheel 3; Z
  feedback freshness has repeated multi-second gaps; the Cube still runs the
  outputs-disabled image; and the operator has not replied to the readiness
  confirmation requested at goal start. Do not begin any of the nine wheel
  runs until the firmware output/stop limits are reviewed, all three live
  speed paths meet the freshness requirement, and the operator confirms
  presence before countdowns.

## Config-query retry and second Wheel Z audit — 2026-12-05 04:54 UTC

- The first config scan showed repeated `NOT_ALLOWED_NOW` responses while the
  runtime attempted to acquire the shared CAN owner lock without waiting. The
  query now waits up to 5 ms for that lock, matching the existing bounded
  CAN-send lock policy. The poller also rejects a diagnostic line containing
  only spaces/CR/LF rather than returning it as a valid setting. A native
  regression now covers whitespace-only response rejection. The read-only
  Ground Station allowlist regression passed with the desktop display.
- Rebuilt all native targets and ran the runtime, motor-check runtime, TMTC
  session, and motor-transport executables successfully. ESP-IDF 6.1 rebuilt
  the outputs-disabled diagnostic image successfully; new image size is
  1,182,192 bytes and SHA-256 is
  `e6c621a79bedc1818d10ecc97ce35d8b51baaa2116ccca7cc1d303dc952c9e04`.
  The ordinary shell skipped the Tk test due no display; rerunning the focused
  test in the desktop-enabled shell passed. `git diff --check` is clean.
- Before the second image write, saved a new complete flash image at
  `chat_outputs/cube-full-flash-pre-config-retry-20261205.bin`, 8,388,608
  bytes, SHA-256
  `37222e176e21a404ca000ae060ad544ab8834394f47f1f57990f22bc42622493`.
  Flashed only the app partition at `0x20000`; esptool verified the write and
  readback matched the build byte-for-byte. The readback is
  `chat_outputs/cube-app-readback-config-retry-20261205.bin` with the same
  `e6c621a7…52c9e04` SHA-256. No blanket erase was used.
- Repeated all 24 controller queries with the updated image. There were 22
  usable `MOTEUS_CONFIG_DATA` records and two `NOT_ALLOWED_NOW` rejections.
  Wheels 1 and 2 returned all eight parameters. Wheel 3 returned six values;
  its `servo.max_velocity` and `servo.timeout_max_torque_Nm` remain
  unavailable even when retried alone. The values received consistently
  across all wheels were `servo.max_velocity_derate=2`,
  `servo.default_velocity_limit=nan`, `servo.default_accel_limit=50`,
  `servo.max_current_A=100`, `servo.default_timeout_s=0.1`,
  `servo.timeout_mode=12`, and `servo.timeout_max_torque_Nm=5` where returned.
  Wheels 1 and 2 also report `servo.max_velocity=500`; Wheel 3's missing value
  remains unknown. `default_velocity_limit=nan` means it is not a finite
  velocity trajectory limit; it does not remove our firmware's requested-RPM
  guard. Official moteus documentation describes `servo.max_current_A` as a
  phase-current ceiling and `servo.max_velocity` as a torque cut-off speed;
  these settings are not a substitute for our own per-command ceiling.
- A focused retry of the two missing Wheel Z parameters returned
  `NOT_ALLOWED_NOW` twice. The capture is
  `chat_outputs/ground_station_motor_config_missing_2026-12-05-snapshot.jsonl`,
  278,869 bytes, SHA-256
  `584e5d2be6ccf5db158fbf316bbe7f11c70c1839039579207929ab34df6df7af`.
- After the full query sequence, the next 60 s contained 597 speed packets:
  Wheels 1 and 2 were valid in all packets with maximum source gaps 0.205 s
  and 0.203 s. Wheel 3 was valid in 572/597 packets, with a 1.581 s maximum
  source-sample gap. Its current value is near zero when fresh, but this
  intermittent feed still fails the preflight continuity gate. Do not start
  a physical wheel check.
- Ground Station remains open in read-only mode as the single USB port owner;
  captures contain no motor command. The new firmware still has both motor
  output flags false. The operator has not replied to the readiness prompt.
  Next work is to investigate the Wheel Z feedback/diagnostic route and its
  stale gaps without motor movement, then reassess all remaining firmware and
  operator gates before preparing an output-enabled image.

## Preserve feedback epoch across read-only config queries — 2026-12-05 05:06 UTC

- The first flashed config-query implementation reset `MotorPoller` to a new
  epoch before/after each controller read. The live USB Ground Station kept
  its original telemetry epoch. RPM publication has a partial-data path and
  continued, but `MOTOR_DIAGNOSTICS` failed its epoch check and stopped after
  the initial packets. That made current/fault telemetry disappear after the
  config scan. Source review and capture evidence identified this as a local
  firmware defect, not proof of a Cube disconnect.
- Fixed the query to clear/restart polling and drain stale CAN frames without
  changing the motor feedback epoch. The new native regression asserts the
  epoch remains unchanged after both a successful value and a blank result.
  Native build and direct runtime, motor-check-runtime, TMTC, and motor
  transport tests passed. ESP-IDF 6.1 build passed. The outputs-disabled app
  is 1,182,112 bytes, SHA-256
  `ccc7f583cc6f86cfcb440f3a3c34704231ee6168e2be510597c52e3aeab52c25`.
- Before this flash, saved
  `chat_outputs/cube-full-flash-pre-diag-epoch-fix-20261205.bin`, exactly
  8,388,608 bytes, SHA-256
  `a960fa6c42d9dd504dc223f69f84df9e62c17abbb9b72fb7204aca808ce3a19d`.
  Flashed only the app at `0x20000`; esptool verified the write and the app
  readback matched the build byte-for-byte at
  `chat_outputs/cube-app-readback-diag-epoch-fix-20261205.bin` with the same
  SHA. No blanket erase was run.
- Reopened the read-only GS and confirmed `MOTOR_DIAGNOSTICS` now streams
  continuously alongside `MOTOR_SPEEDS`. During the most recent 50 seconds
  after a query sequence, both types had 498 packets. Wheels X/Y were valid
  in 498/498 speed packets; maximum source gaps were 0.129 s and 0.108 s.
  Wheel Z was valid in 485/498 packets, with a 0.689 s maximum source gap.
  Latest diagnostics showed all three mode 0, fault 0, near-zero Q-current and
  zero torque. The capture is
  `chat_outputs/ground_station_motor_config_missing_after_epoch_fix_2026-12-05_50s-snapshot.jsonl`,
  2,160,706 bytes, SHA-256
  `2915721fd3a6c80aa7b0994208859b11113795e7883cd991f5b2abbe853424d9`.
- Retried only Wheel Z `servo.max_velocity` and
  `servo.timeout_max_torque_Nm`; both still returned `NOT_ALLOWED_NOW`. The
  other six Wheel Z settings remain readable. Controller values read on the
  other slots remain consistent: max velocity 500 turns/s, max velocity
  derate 2, default velocity limit `nan`, default acceleration 50 turns/s²,
  phase-current maximum 100 A, default timeout 0.1 s, timeout mode 12, and
  timeout maximum torque 5 Nm. Treat these as raw controller configuration;
  official moteus documentation describes the maximum current as phase
  current and maximum velocity as a torque cutoff, not as our requested-RPM
  limit ([configuration guide](https://mjbots.github.io/moteus/guides/configuration/)).
- The latest poll counters expose the Z weakness: 668 Z queries, 559 accepted
  replies, 105 timeouts, 3 reply errors, and 80 drained frames; X/Y had 760
  queries each and 760 accepted replies each, with no timeouts. This points to
  the Wheel Z/CAN bus path requiring further diagnosis. No bus receive errors
  or FIFO overflows were reported. A read-only profile with 40 MHz for every
  MCP2518FD remains a hardware-clock hypothesis; the operator had earlier
  identified 40 MHz/20 MHz JP4 choices but did not map the fitted Wheel Z
  module to a jumper position. Do not silently assume its clock.
- Current motor-test gate remains closed: Wheel Z speed is stale intermittently;
  the output-enabled image, firmware-enforced target/torque profile and stop
  behavior have not been verified; two Wheel Z controller settings are
  unavailable; and no response to the readiness confirmation has arrived.
  Keep the Cube in the outputs-disabled profile. Do not send a motor command.

## Nine-run objective preflight and public-source review — 2026-12-05 05:09 UTC

- Re-read the complete goal gates and the latest progress record. The Cube is
  still running the outputs-disabled diagnostic image; no movement command has
  been sent during this preflight. Ground Station remains read-only. The latest
  saved 50-second capture has X/Y valid in every packet but Z valid in only
  485/498 packets, with a 0.689 s maximum source-sample gap. That exceeds the
  Ground Station's 0.5 s freshness bound, so the all-axis movement gate fails.
- Source inspection found a mismatch between the new nine-run objective and
  the existing sequencer API: `MotorCheck::start(power_percent, now_us)` has
  a fixed one-second slot and automatically proceeds X→Y→Z in one run. It
  cannot represent three independent durations per wheel. The direct
  `SET_WHEEL_RPM` path can refresh one selected wheel while the Ground Station
  is open, but duration and STOP are currently host-controlled; this must be
  implemented as a bounded one-wheel run path before nine reproducible trials
  can be commanded. No such change has been flashed or used to move hardware.
- The output adapter requires explicit verified profile flags, non-zero
  measured-feedback freshness and stop-dwell settings, per-wheel output-shaft
  scaling, acceleration and torque limits. It rejects requested RPM above its
  configured ceiling (at most 3000 RPM), and sends moteus mode-10 position
  commands with NaN position, velocity in output turns/s, a per-command
  trajectory limit, acceleration, torque cap and 100 ms controller watchdog.
  The firmware comments correctly say the trajectory limit is not a physical
  speed guarantee. STOP completion requires distinct fresh mode-0 feedback
  samples inside the configured speed/current stop band for the full dwell.
  The direct RPM path also has a host lease and controller watchdog; however,
  neither the output-enabled profile nor stop/coast-down timing is verified on
  this Cube, so these source properties alone do not open the movement gate.
- Public-source review (current upstream documentation): moteus mode 10 is
  **position mode**; velocity control is requested using NaN position and a
  velocity in output-shaft revolutions/s. Its telemetry velocity is also in
  output-shaft turns/s. `servo.max_velocity` is a speed-related controller
  limit, `servo.max_current_A` is phase current, while default velocity and
  acceleration limits shape command trajectories. This confirms our unit
  conversion and mode naming but does not establish a hardware setting. Links:
  [control modes](https://mjbots.github.io/moteus/guides/control-modes/),
  [register reference](https://mjbots.github.io/moteus/protocol/registers/),
  [configuration](https://mjbots.github.io/moteus/guides/configuration/),
  [limited torque and velocity behavior](https://mjbots.github.io/moteus/troubleshooting/limited-torque/).
- The official [MJ5208 product page](https://mjbots.com/products/mj5208)
  lists 330 Kv, 7500 RPM maximum and a 1.7 Nm peak torque. Those are product
  specifications, not an accepted Cube test envelope, and do not replace the
  3000 RPM physical check ceiling or prove the fitted motor's condition.
- Colleague-demo provenance remains separate: the recovered image is the
  older Wi-Fi/CAN bridge application, not this USB/TMTC firmware. Prior
  records document its direct moteus commands and a user-observed Wheel X
  movement; those observations do not verify our USB output profile. See
  [recovered Wi-Fi firmware notes](RECOVERED_WIFI_MOTOR_FIRMWARE.md) and the
  historical test evidence above.
- An async prompt requests the physical JP4 clock position of the Wheel Z
  module; no answer has arrived as of this entry. A separate readiness prompt
  for the current goal is also pending. Even a confirmed operator and jumper
  position would not clear the present Z freshness, incomplete controller
  config, output-enabled-image, or verified stop/coast-down gates.
- At 05:09 UTC the current command environment itself could not see
  `/dev/ttyACM*`; `lsusb -d 303a:1001` did not list the Cube, and no
  `ground_station_motor_watch.py` process was visible in this process view.
  This is a new environment observation, not evidence that Windows detached
  the device. Therefore no claim is made that the Ground Station is presently
  open or that live telemetry is presently available. The previously hashed
  capture remains the last inspectable live evidence.
- Gate result: **NO MOVEMENT**. Keep the current read-only image. Continue
  safe work by implementing a parameterized single-wheel duration mechanism
  and regression tests, then diagnose Z polling/config without energizing any
  motor. Before any future flash, take a new full 8 MiB backup and record its
  hash, verify the output-disabled behavior of the built candidate, and
  re-evaluate all hardware and operator gates.

## Ground Station timed single-wheel trial controls — 2026-12-05 05:17 UTC

- Added `TimedMotorRun`, a Ground Station-side sequencer for one selected
  wheel, a 0.5/1.0/2.0 s run, a visible three-count countdown and a STOP request
  at the requested elapsed time. The timed-test target is capped at 300 RPM
  (10% of the existing 3000 RPM physical ceiling); the RPM entry defaults to
  300, and the same target is locked for subsequent trials during that GS
  session. General direct RPM controls retain their existing limits; timed
  commissioning buttons have the lower cap.
- Each run button requires current live RPM and diagnostics for all three
  wheels, all controllers in mode 0/fault 0, all speeds within ±5 RPM across
  at least 0.5 s of distinct samples, and battery telemetry no older than 5 s
  with pack voltage above the critical threshold. During the run the GS checks
  feedback freshness, controller faults, unexpected modes and measured speed
  above 3000 RPM; any failure triggers STOP. After STOP it requires the same
  three-axis mode/fault/low-speed evidence before allowing another run. If
  link loss prevents STOP or coast-down confirmation, it marks STOP
  UNCONFIRMED and locks the run controller. The Cube watchdog/lease remains a
  separate fallback; UI timing is not a hardware safety clamp.
- Added isolated sequencer tests for each duration flow, countdown preflight
  failure, stale feedback abort, missing stop confirmation and link loss.
  `python3 -m unittest Tests.test_timed_motor_run Tests.test_wheel_rpm_heartbeat
  Tests.test_motor_speeds` passed 21/21. `py_compile` passed for the new
  controller, RPM panel and main window; `git diff --check` passed. The
  Ground Station Tk suite was attempted but all 48 cases were skipped because
  the current process has no usable display. The tool environment also still
  has no `/dev/ttyACM*`; no live UI integration was possible in this turn.
- No image was built or flashed for this UI-only change. The physical gates
  remain closed: Z telemetry freshness, its two unreadable controller
  settings, output-enabled Cube profile and stop timing are unverified, the
  current process cannot access the Cube, and operator readiness / Wheel Z
  clock-position replies remain pending. No motor command was sent.

## Writable test capture remains opt-in — 2026-12-05 05:20 UTC

- Updated `tools/ground_station_motor_watch.py` so the same visible Ground
  Station process can optionally be launched with `--writable` for the
  supervised timed checks. It is still read-only by default; config queries
  and writable mode are mutually exclusive. The logger now records an
  explicit session record and UTC wall-clock timestamps for TX/RX in addition
  to monotonic timestamps. This keeps the UI as sole serial-port owner while
  preserving command/ACK/independent-measurement evidence in one JSONL file.
- Added option tests for default read-only behavior, explicit writable opt-in,
  rejected config-query combination, and invalid mode/path combinations. The
  combined focused run passed 25/25 across the logger options, timed-run
  controller, RPM heartbeat and motor telemetry suites. `py_compile` passed
  for the changed tool/UI files; `git diff --check` passed.
- The writable path was not launched against hardware. It does not relax any
  of the existing firmware or physical gates and cannot make the current
  outputs-disabled Cube advertise motor commands. USB remains invisible in
  this command environment; no movement or flash occurred.

## Last image and device access recheck — 2026-12-05 05:22 UTC

- Recomputed the SHA-256 of both the saved app readback and the preserved
  read-only build artifact. They match exactly at
  `ccc7f583cc6f86cfcb440f3a3c34704231ee6168e2be510597c52e3aeab52c25`.
  The preserved board profile explicitly keeps
  `enable_three_axis_motor_check=false`,
  `enable_wheel_rpm_control=false`, and the motor output profiles empty. This
  verifies the known read-only artifact; the current Cube image could not be
  independently re-read in this command environment.
- Rechecked `/dev/ttyACM*`, `lsusb -d 303a:1001`, and the Ground Station
  process list: no serial device or Ground Station process is visible here.
  Thus USB attachment, live Cube identity, current battery and current GS
  connection cannot be verified from this session. Keep all physical testing
  stopped until the hardware is visible and all remaining gates pass.

## Colleague-demo raw command and coast-down evidence recheck — 2026-12-05

- Re-read the preserved 2026-12-04 JSONL rather than relying only on the
  narrative summary. The capture hash is
  `1efc3ab096b7327094b51da91b6b4b489eba19674e063d94fd1e98464318e87c`.
  The logged sequence was PING (command 1), select Wheel X (`SET_WHEEL_MODES`
  command 17 `[1,0,0]`), enter manual (`SET_MODE` command 2 `[2]`), then
  repeated normalized `SET_PWM` command 5 `[0.1,0,0]` at about 200 ms
  intervals. STOP command 8 and return to mode 0 (`SET_MODE [0]`) were sent
  at 19:39:20.112 UTC. First setpoint was sent at 19:39:19.132 UTC, so the
  recorded request-to-STOP interval was 0.980 s. All displayed ACK statuses
  were 0.
- The raw telemetry field is `velocity_rpm` (not `rpm`). Wheel X rose from
  idle near zero to 5,570.2 RPM; after STOP/mode 0 it was still 5,570.2 RPM
  at +0.112 s and 3,374.3 RPM at +0.792 s. Q-current reached 2.46 A; pack
  telemetry fell from about 24.75 V to 24.70 V; fault stayed 0. The later
  48-sample file independently shows near-zero X RPM. This is strong
  colleague-demo measured evidence of rapid acceleration and a long observed
  mode-0 coast-down, but is not evidence that our USB command/stop profile
  behaves the same way.
- The preserved 2026-11-27 current-mode table documents 1.2 A Q-current,
  0 A D-current, mode 9, a 100 ms controller watchdog refreshed about every
  50 ms, then mode-0 stops and status queries. It records repeated X/Y/Z
  movement under the recovered Wi-Fi bridge, while one sequence's current
  feedback and the exact binary identity were incomplete. The recovered
  extracted OTA0 app's hash (47a27a5e…) differs from the earlier reported
  `afc3a690…`; the 65b2a8f supplied app hash is 61eddbbb…. Keep the older
  physical table associated with its documented recovered-image session,
  not as proof for either currently available image.
- Official moteus documentation and the local USB encoder agree on the
  position-mode velocity-control representation: NaN position plus output
  velocity in turns/s; measured output velocity is separately reported.
  The official controller maximum-velocity setting is an output-limit path,
  whereas a per-command trajectory velocity cap shapes the setpoint. These
  are distinct safeguards. The Cube additionally detects measured overspeed
  from poll feedback and sends stop, but that is sampled feedback, not a
  between-sample hardware clamp. Sources:
  [velocity control](https://mjbots.github.io/moteus/guides/control-modes/),
  [register definitions](https://mjbots.github.io/moteus/protocol/registers/),
  [speed-limit behavior](https://mjbots.github.io/moteus/troubleshooting/limited-torque/).
- This evidence strengthens the need for low initial RPM, measured-speed
  tracking and explicit stop confirmation. It does not resolve Wheel Z
  freshness, controller settings, USB access or operator readiness. No
  hardware command was sent.
- The latest saved read-only USB snapshot was also decoded directly from
  `relative_rad_s` to RPM to check the UI's ±5 RPM stop band against this
  Cube's observed idle noise. It contains 1,079 valid X samples, 1,079 Y and
  1,062 Z; maximum absolute values were 1.700, 1.817 and 1.622 RPM. Thus the
  selected 5 RPM band is above observed idle jitter, while remaining low
  enough to distinguish a settled wheel from the historical multi-thousand
  RPM coast-down. This remains a measured-history criterion, not a physical
  brake or controller mode guarantee.

## Prevent timed-test target re-energization — 2026-12-05 05:22 UTC

- Code review found that a missed STOP ACK could leave the acknowledged RPM
  target in the plot model. If the timed runner then confirmed a low-speed
  state, the ordinary UI heartbeat could refresh that old target and restart
  the wheel. The heartbeat is now allowed only during an active timed run;
  it invokes the elapsed-duration STOP before sending any late refresh and
  stays inhibited during countdown, coast-down, fault, and after a timed
  session until a new explicit run begins.
- The general non-zero SET RPM button and command-console requests are now
  rejected during this supervised commissioning flow unless issued by the
  timed-run controller. Zero/STOP remains available. This ensures movement
  requests use the named countdown and one of the specified durations. The
  output-enabled firmware must keep the old automatic three-axis sequencer
  disabled during these separate one-wheel comparisons.
- Added regressions for deadline precedence over heartbeat, command-origin
  gating and safe zero/STOP access. The focused set passed 31/31; syntax and
  whitespace checks passed. This is host-side logic only and remains
  unverified in a live window. No image was built/flashed and no movement
  command was sent.

## Timed-run gate regression coverage — 2026-12-05 05:22 UTC

- Extracted the three-wheel stop-dwell and battery-validity predicates into
  pure functions used by the timed Ground Station controls. A stop now needs
  three distinct samples for every axis, each inside ±5 RPM, spanning at least
  0.5 s within the last 1.0 s. The battery check requires available, fresh
  pack-voltage data above critical shutdown; the separate low-battery warning
  threshold does not by itself disable a test.
- Added regressions for stale/high-speed/partial-axis settle evidence and
  unavailable, stale or critical battery samples. Focused total now passes
  28/28. Python syntax checks and whitespace checks remain clean. No GUI could
  be opened because Tk cannot connect to `DISPLAY=:0`; no hardware device or
  Ground Station process is present in this command environment.

## Cube visible again: live preflight still fails for Z/output capability — 2026-12-05 10:43 UTC

- The operator supplied Ubuntu output showing VID:PID `303a:1001` at
  `/dev/ttyACM0`, confirmed they are beside the Cube and ready, and confirmed
  the Wheel Z Click JP4 is **Right / 40 MHz**. With approved elevated
  read-only access, this execution session now sees that same USB device.
  The Wheel Z clock is therefore no longer an unknown: the active candidate
  read-only profile uses 40 MHz on all three buses.
- Found an already-running read-only Ground Station process (PID 121139,
  process age 5 h 38 min); did not open a second serial owner. Its advertised
  `CAPABILITIES` identify a CUBE but list only status/capability/config/PID
  preset/calibration commands. They do **not** include `SET_WHEEL_RPM`,
  `STOP_WHEELS`, `MOTOR_CHECK_START`, or another motor command. The matching
  last-known app readback remains the outputs-disabled image with SHA-256
  `ccc7f583cc6f86cfcb440f3a3c34704231ee6168e2be510597c52e3aeab52c25`;
  the running image was not freshly read back in this session.
- Captured and hashed a new 60-second read-only evidence slice at
  `chat_outputs/ground_station_readonly_preflight_2026-12-05_1042Z.jsonl`:
  1,794 RX records, 1,233,376 bytes, SHA-256
  `56a74326ee059e2ddc33a9476cfbb6a3e99f3f67a016af0ab7c981be0b6ef7bc`.
  It shows X=597/597 valid packets, maximum X source-sample gap 0.207 s;
  Y=597/597, max gap 0.203 s; Z=557/597, max gap **1.179 s**. All current
  diagnostic samples report mode 0/fault 0. Pack voltage was 24.54 V
  (about 4.09 V average-cell estimate), with no low warning or critical flag.
- The existing Ground Station log contains zero `SET_WHEEL_RPM`,
  `STOP_WHEELS`, `MOTOR_CHECK_START`, or `MOTOR_PULSE_START` transmissions in
  that last 60-second window. Only the two earlier read-only Wheel Z
  configuration queries were attempted at Ground Station startup.
- Current lifetime Z poll counters are 154,835 requests / 107,915 accepted
  replies / 46,041 timeouts / 877 reply errors; X/Y have about 201k requests
  and only four/zero timeouts. The Wheel Z `servo.max_velocity` and
  `servo.timeout_max_torque_Nm` read-only queries again returned
  `NOT_ALLOWED_NOW`. The user-confirmed 40 MHz jumper does not resolve these
  bus freshness/configuration failures.
- Gate result: **DO NOT START THE MOTOR CHECK.** The active Cube image does
  not advertise or enable the required motor commands, and Z feedback is
  older than the 0.5 s movement gate. No motor command was sent. The existing
  read-only Ground Station remains the sole serial owner. Next safe action is
  diagnose the Z CAN reply loss and config-query rejection while read-only;
  only after stable Z feedback can an output-enabled image be prepared, with
  a fresh verified full-flash backup before any flash and separate firmware
  output/stop validation before movement.

## Configurable RPM-feedback stale window — 2026-12-05 11:13 UTC

- Added a Ground Station control directly below the Wheel Z RPM plot. It reads
  the active Cube setting and can set a current-boot stale window from 100 to
  1,500 ms; the Cube profile default is 500 ms. The active value is shown only
  after Cube readback. The change is volatile and resets on reboot.
- Added ICD 0.7 `GET_MOTOR_FEEDBACK_TIMEOUT`, `SET_MOTOR_FEEDBACK_TIMEOUT`
  (`timeout_ms`), and `MOTOR_FEEDBACK_TIMEOUT_STATUS`. Cube advertises these
  only when the direct wheel-RPM/check output is configured. The setter is
  restricted to idle output and rejects unsafe/faulted conditions. Applied
  changes update both the motor poller's measured-feedback freshness window
  and the direct/sequential motor-check stale-feedback stop window. The
  independent host lease/controller watchdog is not replaced.
- This setting applies to direct wheel-RPM and sequential check behavior; it
  does not alter the separate one-shot motor-pulse profile. A longer window
  also permits older feedback before the stale stop, so the operator-selected
  value must remain conservative. The setting does not itself fix dropped CAN
  replies.
- Verification recorded: focused Python tests 13/13; full Python discovery
  491 passed, 86 skipped; Python compileall passed; native CMake build passed;
  CTest 82/82 passed; focused runtime/TMTC rerun 4/4 passed; `git diff --check`
  passed. The Tk layout was not visually inspected in a running window.
- No ESP-IDF target image was built or flashed, no serial session was opened,
  and no motor command was sent. The last recorded Cube preflight still has an
  outputs-disabled image with no motor-command capabilities, and Z feedback
  has a 1.179 s maximum gap. Thus this control is not available on the current
  Cube image and does not clear the physical movement gates.
- Next: inspect the accumulated implementation diff and resolve the motor
  output-profile/configuration and feedback gates. Before any image flash,
  make and verify a fresh full-flash backup. Then verify enabled-image identity,
  command capability, measured feedback freshness, stop/inhibit behavior, and
  Cube readback of the selected timeout before any supervised motor movement.

## Operator requested X-axis stepped-output test — 2026-12-05

- Operator requested one X-wheel run using nominal PWM values `[0.1, 0.2,
  0.3, 0.4, 0.5]`, each for 0.5 s, and asked that the configurable feedback
  stale-window work be scheduled after the motor check.
- No command was sent. At this check, this WSL session had no `/dev/ttyACM*`
  device and no running Ground Station process. The Cube firmware identity and
  command capabilities therefore could not be verified live.
- The current USB protocol/source provides direct `SET_WHEEL_RPM` and the
  sequential `MOTOR_CHECK_START` interface; it does not define a USB `SET_PWM`
  command. The five normalized values cannot be treated as RPM or translated
  to a safe USB setpoint without a reviewed mapping and verified command
  contract. Historical normalized PWM evidence is from the colleague's Wi-Fi
  demo and does not establish support in our USB firmware.
- The feedback stale-window control was already implemented locally in the
  Ground Station and Cube sources and verified by host tests (see the preceding
  entry). It is not available on the last recorded outputs-disabled Cube
  image. Record its activation/configuration as deferred until after the
  physical motor-check objective is completed; do not flash or change the
  running image to apply it before then.
- Next safe step: restore WSL USB visibility and the single-owner Ground
  Station, verify current firmware identity/capabilities and all hardware
  movement gates. Then agree a supported, bounded USB command for the requested
  X-axis step test. Do not send these PWM values through another transport or
  infer an RPM conversion.

## Corrected host-device access and live command capability check — 2026-12-05

- Correction to the preceding session note: the default Codex sandbox could not
  see USB, but a read-only host-device check with elevated access succeeded.
  The Cube is enumerated as `303a:1001` at `/dev/ttyACM0`.
- `/dev/ttyACM0` is owned by PID 121139, running
  `tools/ground_station_motor_watch.py ... --read-config-missing`. The wrapper
  launches the Ground Station in `--read-only` mode; it is the sole serial
  owner. No second serial client was opened.
- Its recorded Cube capabilities are ICD 0.5 and include only status,
  capabilities, moteus config, PID preset, and sensor calibration commands.
  They do not include `SET_WHEEL_RPM`, `STOP_WHEELS`, `MOTOR_CHECK_START`, or
  `SET_PWM`. The same capture includes `NOT_ALLOWED_NOW` rejections for
  `MOTOR_CHECK_START`. Thus the currently running image cannot execute the
  requested motor steps.
- Recent live telemetry reports about 24.53 V pack (4.089 V average-cell
  estimate), warning and critical flags false, and mode/fault 0 for X/Y/Z on
  the latest fully valid sample. The capture also shows substantial historical
  Z reply timeouts; the user accepts current Z readings for the test objective,
  but this does not add a motor command capability.
- No motor command was sent. The requested normalized values `[0.1, 0.2, 0.3,
  0.4, 0.5]` are not part of this USB protocol. Applying them as torque/PWM
  would not enforce the goal's 3,000 RPM ceiling; the current supported USB
  control path in source is direct velocity/RPM. Do not translate PWM values
  into RPM or transmit them through another transport.
- Next safe path requires a reviewed command-enabled USB image and a fresh,
  size- and hash-verified full-flash backup before flashing. Preserve the
  operator's requested sequence as blocked until the image advertises the
  intended interface and enforces the reviewed RPM limit, stale-feedback stop,
  and stop confirmation. The configurable stale-window code remains local and
  is to be applied/configured after completion of the motor-check objective.

## X-only test scope clarification — 2026-12-05

- Operator clarified that the immediate requested test is X only; Wheel Z
  freshness is not a gate for this single-wheel test. Evaluate X feedback and
  X stop/coast-down data specifically. Keep Z excluded from this test's
  acceptance decision unless another wheel is explicitly commanded.
- This scope change does not alter the live Cube capability blocker: the
  currently running image is read-only and advertises no motor command. The
  requested normalized PWM values are also not in the USB protocol. No output
  command has been sent.

## Requested X-only velocity firmware flash — preflight gate result — 2026-12-05

- Operator requested an X-only firmware update/flash and a 0.5 s-per-step test
  for normalized values 0.1 through 0.5, with a countdown before movement.
- Static source review confirms the shipped/default firmware profile is
  intentionally empty unless `ADCS_RUNTIME_PROFILE_HEADER` supplies a
  board-specific profile. `BoardProfile::enable_wheel_rpm_control` and all
  output profile verification flags default false. The example profile
  explicitly says CS/bus/node mapping and motor/controller output limits must
  not be inferred. No reviewed X-output profile is available in this build,
  so I did not create an enabled image, stop the read-only owner, take a flash
  backup, or flash the Cube.
- Live X telemetry is available and the last recorded battery sample is
  approximately 24.53 V pack with warning/critical false. This establishes
  measurement, not an enabled/verified X command path, controller speed clamp,
  or stop behavior. Z is excluded from the requested X-only acceptance scope.
- A normalized fraction can be expressed as a comparison setpoint against the
  stated 3,000 RPM test ceiling: 0.1..0.5 -> 300, 600, 900, 1,200, 1,500 RPM.
  These are not physically equivalent to the colleague demo's normalized PWM
  (which requests torque) and are not commands issued to the Cube.
- No countdown or movement command was issued because the firmware/output
  profile gate failed. Next: establish the X controller's live node/bus and
  output configuration, an independent controller-side velocity/current
  envelope, and verified stop response; prepare a profile that enables X-only
  direct velocity commands while holding Y/Z at zero. Then make and verify a
  fresh full-flash backup, build/hash the exact image, flash, verify its
  capabilities and telemetry, and only then run the supervised countdown and
  bounded 0.5 s steps.

## Correction: requested X velocity-step scale — 2026-12-05

- Operator corrected the comparison scale: the normalized 0.1..0.5 fractions
  are to be referenced to the **6,000 RPM factory maximum**, while the desired
  ceiling for this check is **3,000 RPM**. The requested direct-velocity steps
  are therefore 600, 1,200, 1,800, 2,400, and 3,000 RPM, each for 0.5 s,
  X-only. This supersedes the earlier provisional 300..1,500 RPM mapping.
- These are target-speed fractions as specified by the operator. They are not
  a physical conversion from the colleague demo's torque-mode normalized PWM
  into velocity. No command has been sent; firmware/output profile gates
  recorded above still block flashing and motion.

## X velocity-ramp investigation resumed — 2026-12-05 12:22 UTC

- The operator confirmed presence beside the Cube, a clear wheel, and readiness
  for the X-only test. Host-connected WSL enumerates `Bus 001 Device 006`, VID:PID
  `303a:1001`, as `/dev/ttyACM0`. The Ground Station remains the sole serial
  owner (PID 138057) in read-only mode; the running Cube image still does not
  advertise `SET_WHEEL_RPM` or `STOP_WHEELS`.
- Restarted the Ground Station once, without a second serial owner, to obtain
  fresh read-only moteus configuration data. Wheel X reads from bus 0/node 1;
  its fresh configuration was `servo.max_velocity=500`,
  `servo.max_velocity_derate=2`, `servo.default_velocity_limit=nan`,
  `servo.default_accel_limit=50`, `servo.max_current_A=100`,
  `servo.default_timeout_s=0.1`, `servo.timeout_mode=12`, and
  `servo.timeout_max_torque_Nm=5`. Wheel Y returned the same values. The eight
  Wheel Z config queries were rejected as `NOT_ALLOWED_NOW`; Z freshness/config
  is excluded from this X-only test decision.
- In moteus units, X's global velocity threshold is 500 output revolutions/s
  (30,000 RPM); its 2 rev/s derate reaches zero torque at 502 rev/s. The
  firmware's proposed per-command `velocity_limit` of 50 rev/s at 3,000 RPM
  limits the internally generated target trajectory, and firmware checks
  independently measured speed after each feedback sample. These do not
  provide a separately configured 3,000 RPM controller-side overspeed limit.
  No factory controller values were changed.
- The fresh capture's latest valid X sample was mode 0, fault 0, approximately
  0.69 RPM; its moteus input voltage was about 22.54 V. Fresh battery telemetry
  was about 24.54 V pack (4.09 V average-cell estimate), with warning and
  critical flags false. X/Y were reporting; Z had no fresh sample in the latest
  diagnostics row, which does not block the X-only acceptance check.
- Official references used: the [moteus register reference](https://mjbots.github.io/moteus/protocol/registers/)
  defines `0x028` as a limit for internally generated trajectories; the
  [moteus available-limits note](https://blog.mjbots.com/2021/04/23/new-available-limits-in-moteus-firmware/)
  describes `servo.max_velocity` as limiting applied torque above its threshold,
  with derating. This distinction confirms that the per-command trajectory
  value is not a measured-speed clamp.
- Fixed a test-fixture mismatch after making motor feedback validation use
  per-wheel timestamps and X-only command authorization: synthetic samples now
  populate their per-wheel validity/timestamps. Focused native CTest passed
  2/2 (`control.motor_check`, `control.motor_check_runtime`). Focused Ground
  Station unittest passed 33/33, including the five 0.5-second X target
  sequence and heartbeat regression; `git diff --check` passed.
- No command-enabled image has been built or flashed. No backup has been taken
  in this resumed session, and no motor command has been sent. The existing
  Ground Station continues read-only monitoring.
- Stop gate: keep factory moteus settings unchanged, but their independent
  speed protection is far above the requested 3,000 RPM. The Cube command
  trajectory limit and sampled feedback stop are implemented in source, but
  they do not establish an independent 3,000 RPM controller clamp. Do not mark
  the broader nine-run/three-axis plan as passed; this resumed goal is the
  single five-step X ramp. Resolve whether the operator accepts this exact remaining
  limitation or wants a controller-side setting change before creating an
  output-enabled image. Do not describe the trajectory limit as a hard
  measured-speed limit.

## X-only firmware flash and first ramp attempt — 2026-12-05 13:03 UTC

- Operator accepted the software safeguards for this supervised run and clarified
  that an independent controller-side 3,000 RPM clamp is future hardening, not a
  blocker for the current X check. Do not change factory moteus settings. Keep
  the 3,000 RPM Cube command ceiling and measured-speed tripwire; record a
  controller-enforced speed limit as a future debug/improvement item.
- Built and flashed the reviewed X-only USB/TMTC velocity image using the
  local profile `chat_outputs/usb-x-rpm-ramp/board_profile.hpp`. Image:
  `chat_outputs/usb-x-rpm-ramp-build/cube_adcs.bin`, app offset `0x20000`,
  size 1,185,712 bytes, SHA-256
  `497789a8c9e75b3f306b3b189761b61d5e451eb642d0303e4f5f745071d7f4eb`.
  The app-region readback hash matched. A fresh 8 MiB backup was preserved at
  `chat_outputs/usb-x-rpm-ramp/backups/cube-full-before-x-velocity-ramp-2026-12-05.bin`,
  SHA-256 `b3d255d64c086ea19bf7b6dc97c83fdd3f094df6c87c87b41caf1bb7dab50aa3`.
  Flash wrote only the application region; no blanket erase was used.
- Corrected a Ground Station preflight bug without relaxing any threshold:
  multiple distinct Cube measurements can be decoded from one USB read and
  share the host receive timestamp. The settle gate now checks every sample,
  then counts unique receive batches for the existing three-sample/0.5-second/
  ±5 RPM criteria. Focused `Tests.test_timed_motor_run` passed 15/15, including
  a regression that rejects an out-of-range sample even when it shares a batch
  timestamp. Python compile and `git diff --check` passed.
- Live preflight before movement showed USB Cube ICD 0.7 with
  `SET_WHEEL_RPM`/`STOP_WHEELS`, X feedback fresh and under 1 RPM, mode 0,
  fault 0, and battery about 24.51 V with warning/critical false. Z freshness
  was excluded from this X-only check. The Ground Station was visible with the
  three target-versus-measured RPM plots; it remained the sole serial owner.
- After the named countdown, the Ground Station sent one command only:
  `SET_WHEEL_RPM {wheel_index: 1, target_rpm: 600}` at
  `2026-12-05T13:02:51.356582Z` (seq 5). Cube ACK was rejected; the following
  `COMMAND_REJECTED` reported `NOT_ALLOWED_NOW` / “Motor check is not allowed
  in the current state”. The Ground Station sent `STOP_WHEELS` (seq 6), which
  was also rejected with `NOT_ALLOWED_NOW`. No 1,200/1,800/2,400/3,000 RPM
  commands were sent.
- The Cube's following telemetry remained mode 0, fault 0, with measured X
  speed around ±1 RPM and safe battery voltage. The 600 RPM request was not
  accepted and there is no telemetry evidence that a wheel accelerated.
  Operator visual confirmation of physical motion was not received. Treat the
  ramp as **not completed** and do not send another motor setpoint in this
  attempt.
- Exact firmware rejection subcondition is not yet observable. The inspected
  handler maps several cases to the same `NOT_ALLOWED_NOW`: runtime/busy or
  lock gates, strict Cube-side idle-feedback validation, and CAN send failure.
  Since STOP was rejected too, a shared output-lock/CAN transmit failure is a
  plausible explanation, but is not proven. The next safe step is read-only
  diagnosis that exposes the exact internal gate and `BusResult`; do not repeat
  the ramp until the rejection cause is identified and the command/stop path is
  verified. If a later run is authorized, recheck operator readiness first.
- Future improvement retained: establish and verify an independent controller-
  side speed cap near 3,000 RPM. It was explicitly not required for this
  supervised run and no factory parameters were changed.

## Firmware source review: `NOT_ALLOWED_NOW` and X-only gates — 2026-12-05

- Confirmed the flashed profile has `commandable_wheel_mask = 0x01`: only
  Wheel X (slot 0) is output-enabled. `wheel_rpm_set_cb` maps wire wheel 1 to
  slot 0. `validate_moteus_motor_check_feedback` iterates commandable slots in
  its idle preflight and active feedback checks, so it checks X only. The X
  request and its firmware feedback gates do **not** wait on Z telemetry.
  Y/Z motor outputs are rejected by `wheel_allowed`; Z's stale display samples
  are not the reason for the X command rejection.
- For an in-range X target, `set_wheel_rpm` can still return `NOT_ALLOWED_NOW`
  if battery critical/safety state or the runtime fault latch blocks output;
  the stabilization/state/output locks cannot be acquired; stabilization,
  sequencer, single-pulse, or prior direct-RPM stop state is busy; the strict
  Cube-side X idle-feedback check is not `Healthy`; or the velocity frame
  cannot be sent. The strict X idle check requires valid hardware speed and
  diagnostics on the same monotonic epoch, both within the configured 500 ms,
  mode 0, no fault, input voltage within profile bounds, Q-current within its
  idle bound, and speed within its stop tolerance. The Ground Station sees
  receive freshness and values, but cannot see every one of these internal
  flags or the exact Cube sample age at command dispatch.
- `STOP_WHEELS` follows `stop_wheel_rpm`: it can fail acquiring state/output
  locks or if `send_stop_all`/CAN transmit fails. Its wire response uses the
  same generic `NOT_ALLOWED_NOW` text. The X-only mask means `send_stop_all`
  attempts only the X mode-0 frame.
- The low-level send path can report `Busy`, `NotReady`, `Invalid`, or
  `IoError`, but the runtime currently collapses those booleans to
  `NOT_ALLOWED_NOW`; it does not expose the failing internal check or
  `BusResult` on USB. Therefore the exact rejection cause is **not yet known**.
  Since both the setpoint and STOP were rejected, lock or common CAN transmit
  failure is plausible, but source inspection cannot prove it.
- Next diagnostic work must preserve all existing gates and add a precise,
  read-only/debug rejection reason for the X path (including idle-feedback
  verdict, runtime busy/fault flags, and CAN `BusResult`). Do not attribute the
  failure to Z, and do not send another motor setpoint until the cause is
  observable and fixed.

## Bounded X-path rejection diagnostics — 2026-12-05 13:29 UTC

- Added specific `COMMAND_REJECTED.detail` labels for the Wheel RPM handler
  while retaining the existing `reason="NOT_ALLOWED_NOW"` wire value. Labels
  now distinguish battery critical/unsafe, direct-RPM fault latch, disabled
  wheel, lock timeout, stabilization/busy state, X feedback result, velocity
  frame/conversion failure, and individual CAN `BusResult` classes. STOP also
  distinguishes state/output lock failure, stop-frame construction failure,
  and CAN send failure. Details use fixed strings and remain bounded; no safety
  gate was relaxed.
- Cube feedback diagnostics now identify X sample missing/stale/future,
  diagnostics sample missing/stale/future, missing Q-current or bus-voltage
  field, non-finite value, out-of-profile bus voltage, controller fault,
  non-idle mode, unsettled speed/current, feedback not newer than the command,
  and active speed/current limit failures. Z remains skipped when the
  commandable mask is `0x01`.
- Updated the ICD wording so `STOP_WHEELS` means all wheels enabled in the
  active profile, and documented that Cube motor rejection detail refines the
  generic reason without changing acceptance semantics.
- Regression coverage checks the X-only validator with absent/stale Z and even
  faulted Z data; verifies a stale X sample detail; verifies a busy CAN send
  is reported on both X target and STOP; and verifies TMTC carries the bounded
  detail string. Focused native CTest: `control.tmtc_session`,
  `control.motor_check`, `control.motor_check_runtime` all passed (3/3).
  `git diff --check` passed.
- Build used `/tmp/cube-x-diagnostic-build` and native CMake targets. The
  active local `idf.py` is ESP-IDF v5.3.5-dirty, while this project requires
  ESP-IDF 6.1.x; no matching 6.1 installation was found. Therefore the exact
  Cube firmware image has not yet been built. This WSL execution sandbox also
  currently has no `/dev/ttyACM0` and no visible `303a:1001` USB device, so no
  flash or motor command was attempted.
- The diagnostic change is ready for an ESP-IDF 6.1 build and hardware-side
  validation. Do not retry the X motor until the new image reports the exact
  rejection detail, the cause has been fixed (if needed), and the operator is
  reconfirmed ready. Z telemetry remains explicitly non-gating for X.
- Updated Ground Station handling of Cube-side RPM rejections: the exact
  bounded `COMMAND_REJECTED.detail` is logged and shown below the RPM plots. A
  rejected setpoint now stops the timed X sequence immediately and requests
  STOP; a rejected STOP marks the sequence `STOP UNCONFIRMED` and inhibits the
  rest of the ramp. Added timed-run regressions proving the ramp cannot advance
  after either rejection. `python3 -m unittest Tests.test_timed_motor_run`
  passed 17/17. These UI changes do not replace the required fresh measured
  RPM and settled-stop checks.

## WSL USB recheck and build-environment discovery — 2026-12-05 13:36 UTC

- An elevated read-only USB check now sees the device the user had attached:
  `lsusb -d 303a:1001` reports Bus 001 Device 006 and `/dev/ttyACM0` exists.
  The earlier sandboxed check could not see USB; that was a sandbox visibility
  limitation, not evidence that the cable/Cube was disconnected.
- Started the Ground Station with the existing project `.venv` in explicit
  read-only mode on `/dev/ttyACM0`. `fuser` confirms the Ground Station PID
  149760 is the sole serial owner. Window inspection and a screen capture show
  it connected: Wheel X is +0.3 RPM, mode 0, fault 0, LIVE age 0.2 s; Wheel Y
  is -0.5 RPM, mode 0, fault 0, LIVE age 0.2 s; Wheel Z is +0.1 RPM but STALE
  at 1.0 s. This supports that X feedback is currently live despite Z staleness;
  it does not identify the old rejection cause or verify command acceptance.
- Found an ESP-IDF 6.1 source checkout at `/mnt/c/esp/v6.1/esp-idf` and Windows
  6.1 tools under `/mnt/c/Espressif`. The Linux `idf.py` currently resolves to
  `$HOME/esp/esp-idf` v5.3.5-dirty, and its ESP Python environment also
  targets 5.3.5. The 6.1 Xtensa compiler available on the mounted C: drive is
  a Windows `.exe`; no Linux 6.1 Xtensa compiler/environment is installed.
  The project requires ESP-IDF 6.1.x, so I will not build the Cube image with
  5.3.5 or the Windows compiler from WSL. Native host tests can continue.
- Current state: read-only Ground Station remains open and owns the Cube USB
  port. No firmware flash and no motor command has been made in this resumed
  session. Before flashing, the Ground Station must be closed cleanly, a fresh
  full-flash backup taken and hash-verified, and a valid ESP-IDF 6.1 Linux build
  produced. Before any movement, reconfirm operator readiness.

## X-only CAN arbitration retry and stationary STOP result — 2026-12-05 14:24 UTC

- Rebuilt the ESP-IDF 6.1 X-only diagnostic image after adding a pending-send
  priority flag around the shared CAN lock and extending the motor-check CAN
  lock wait from 5 ms to 50 ms. The active profile remains X-only
  (`commandable_wheel_mask = 0x01`); Y/Z output remains disabled.
- Before flashing, closed the sole Ground Station serial owner and made a fresh
  full-flash backup at
  `chat_outputs/usb-x-can-arbitration-fix/preflash-full-8MiB.bin` (8,388,608
  bytes, mode 0600, SHA-256
  `30d1e599bc0d8cd3bc13aedfdc6d99fb48f5d874c9c84b86d84451f4f305706f`).
- Built image: `chat_outputs/usb-x-can-arbitration-fix/cube_adcs.bin`,
  1,179,808 bytes, SHA-256
  `a6eead64eec7ce37b6e815305fff10f7d8ae27b2b0b00398de15a27a4e539856`.
  Flashed only the app at `0x20000`; esptool verified the write. Read back
  `chat_outputs/usb-x-can-arbitration-fix/readback-app.bin`; its SHA-256 exactly
  matches the image.
- Reopened the command-enabled Ground Station as the sole USB serial owner.
  Visual capture showed connected USB TMTC, X measured RPM about +0.0 to +0.4
  and LIVE, Y fresh, while Z was intermittently STALE. As configured, Z is not
  an X command gate.
- Sent only a stationary `STOP_WHEELS` probe (no RPM target). The Ground
  Station Event Log showed rejection at 14:24:05.206:
  `STOP_WHEELS rejected: NOT_ALLOWED_NOW — CAN_LOCK_TIMEOUT`. Thus the 50 ms
  wait/pending-send change did **not** resolve lock acquisition. No movement
  command has been sent and no wheel movement is evidenced.
- Source review shows the normal observation motor-read path takes `can_lock`
  around `MotorPoller::poll()` and releases it after polling. Other holders
  include the guarded motor-feedback freshness setter and (when enabled) the
  read-only controller-config query. The exact live lock holder/duration has
  not yet been identified; do not assume Z is responsible.
- Status: **not ready for the X ramp**. X-only scope and live feedback are
  confirmed, but a non-actuating STOP cannot be accepted, so the shared CAN
  command path is not yet demonstrated healthy. Next: instrument the bounded
  CAN lock holder/hold duration (or otherwise make CAN ownership single-owner)
  without relaxing feedback, battery, or output gates; build/backup/flash with
  the same app-only and hash-verification procedure; repeat only the stationary
  STOP probe. Do not send an RPM setpoint until STOP is accepted and fresh X
  feedback plus settled-stop conditions are verified.

## Fault-latch detail, fresh image, and aborted X ramp — 2026-12-05 15:11 UTC

- Added a stored, bounded Cube-side direct-RPM fault detail. A future rejected
  `SET_WHEEL_RPM` now returns the actual latch cause (for example
  `STOP_CONFIRMATION_TIMEOUT`, active-feedback fault/stale, or CAN send detail)
  instead of the uninformative `DIRECT_RPM_FAULT_LATCHED`. Added a native
  regression that drives missing feedback through the stop deadline and checks
  the exact rejection detail. Focused native CTest `control.motor_check_runtime`
  passed 1/1; `git diff --check` passed.
- ESP-IDF 6.1 build succeeded with the X-only profile
  `chat_outputs/usb-x-rpm-ramp/board_profile.hpp`. Image size 1,180,544 bytes;
  SHA-256 `3a348c3fb9f9a2c448139c97e74bb87fb4c982e4922ddcb615012ba0d8ebb7c5`.
- Before flashing, read and preserved the full 8 MiB Cube flash at
  `chat_outputs/usb-x-fault-diagnostics-2026-12-05/preflash-full-8MiB.bin`.
  It is exactly 8,388,608 bytes; SHA-256
  `044b2fc4185dc4cf79948c165f095a3d2ef2ae34462615bafe5fffae5a01e32d`.
  Flashing wrote only the app at `0x20000`; esptool verified the write. Readback
  size was 1,180,544 bytes and hash exactly matched the image. No blanket erase.
- Reopened the command-enabled GS as sole serial owner on `/dev/ttyACM0`.
  Live Cube Diagnostics showed battery 24.413 V, X −0.5 RPM, mode 0, fault 0,
  X RPM/diagnostics ages 0.19/0.24 s; Y/Z were near zero. The first top-bar
  `STOP` click was the spacecraft attitude STOP and was rejected; it is not the
  wheel stop. Then the dedicated `STOP ALL WHEELS` sent `STOP_WHEELS`, which
  was accepted. This distinguishes the two controls; the attitude STOP result
  is not evidence that the wheel CAN path failed.
- Started the visible named Ground Station sequence
  “X WHEEL VELOCITY RAMP — 600 → 3,000 RPM — FIVE 0.5 s STEPS”. Countdown 3,
  2, 1 was recorded. Only step 1 was sent: X `SET_WHEEL_RPM` +600 RPM at
  15:08:11.884, acknowledged accepted at 15:08:12.111. The GS then reported
  “measured feedback is contradictory controller mode” and sent
  `STOP_WHEELS` at 15:08:12.119; Cube accepted STOP at 15:08:12.243. The GS
  reported `STOP CONFIRMED from measured RPM after 0.13 s` at 15:08:12.247.
  No 1,200/1,800/2,400/3,000 RPM steps were sent. The run lasted about 0.24 s
  from target TX to STOP TX; no physical wheel movement is claimed without the
  operator’s observation.
- After the stop, Cube Diagnostics showed X −0.4 RPM, mode 0, fault 0, bus
  22.38 V, X sample ages 0.10/0.06 s, and battery 24.406 V. This is measured
  stop evidence; it does not identify the mode value that triggered the GS
  abort.
- Preserved screenshots in
  `chat_outputs/usb-x-fault-diagnostics-2026-12-05/`: `gs-countdown.png`
  (SHA-256 `92c12452aa80288b8a52671ddf3a95713229cc9eab059ae3287b672d81d00710`),
  `gs-event-log-ramp.png` (`88ef0e38113ae407cb89e7cf33914ee8c8ea04e77f43198e37a3e30778bd97b9`),
  `gs-after-ramp.png` (`d0f8e4d114279b6ed072cdf0d584f93bf3d82cecc2f8a9a2afa28880ca2a1435`),
  and `gs-live-x-diagnostics.png`
  (`f59d85dd669bce093c8b238f4a7038c92c7de13a2a0132daad16726fee416b81`).
- Current status: **not ready to continue the ramp**. USB, battery, X idle
  telemetry, command path, accepted STOP, and measured stop are verified; the
  first 600 RPM target was accepted, but the GS’s strict live-mode guard
  immediately aborted because observed mode was outside `{0, 10}`. The actual
  value was not included in the existing log. Keep the guard; add bounded GS
  diagnostics recording observed mode, RPM, fault, and sample ages on every
  feedback abort. Review that exact value and the operator’s physical
  observation before authorizing another movement. X-only mask remains
  `0x01`; Z is not a gate. No other movement has been commanded.

## Ground Station mode-abort detail and idle restart — 2026-12-05 15:15 UTC

- Updated `WheelRpmControlPanel._feedback_safe()` to include the observed
  controller mode, allowed modes, measured RPM, fault, availability, and RPM /
  diagnostics sample ages when it aborts for a contradictory mode. This only
  improves the bounded diagnostic string; the abort rule is unchanged.
- Added a regression for the detail formatter. `./.venv/bin/python -m unittest
  Tests.test_timed_motor_run` passed 18/18; `git diff --check` passed.
- Restarted the idle Ground Station to load the diagnostic change. The Cube is
  still attached as USB `303a:1001`; the new GS process is the sole owner of
  `/dev/ttyACM0`. No additional movement command has been sent.
- Await the operator’s observation of whether the briefly accepted 600 RPM
  step physically moved Wheel X. Before another movement, use the newly
  detailed feedback abort output to identify the exact mode value; do not
  widen `{0, 10}` or ignore a mode mismatch.
- Primary-source mode check: the official moteus Mode register documents
  `9 = current`, `10 = position`, and `11 = timeout` (the USB velocity request
  is position mode 10 with NaN position and a velocity target). Therefore a
  logged mode 9 would indicate the controller is in current mode, while mode
  11 would indicate its command timeout; neither is acceptable as a successful
  RPM-tracking state. The abort’s actual mode value is still unknown until the
  next supervised attempt. Source:
  https://mjbots.github.io/moteus/protocol/registers/.
- After the restart, a fresh read-only Cube Diagnostics screen showed battery
  24.434 V, X +0.6 RPM / mode 0 / fault 0 with speed and diagnostics ages
  0.20/0.12 s. Y was +0.3 RPM and fresh. Z diagnostics age was 2.55 s; it
  remains explicitly outside this X-only gate. Screenshot
  `chat_outputs/usb-x-fault-diagnostics-2026-12-05/gs-idle-after-restart.png`,
  SHA-256 `12464824b9b42725e417a87de1975e62b2790cfe3eb357d32b0911e9739fad16`.
  The updated GS process remains sole owner of `/dev/ttyACM0`; no new motion
  command has been sent.
- Left the Ground Station on Control with all three target/measured RPM plots
  visible. X currently reads +0.0 RPM LIVE with no target; Y −0.6 RPM LIVE and
  Z −0.1 RPM LIVE. Screenshot `gs-control-idle-plots.png`, SHA-256
  `a9ab4ddc5f56b56a646faba268bdbec8bf77c8379391c2bf6169ec0893baafac`.

## Source recheck for the X mode abort — 2026-12-05 16:30 UTC

- Re-read the active X-only progress, RPM Ground Station guard, TMTC contract,
  Cube velocity writer, and moteus feedback decoder. The USB RPM writer encodes
  moteus mode 10 (position mode with NaN position and a velocity target). The
  Ground Station accepts fresh mode 0 while stopped and modes 0 or 10 while an
  RPM run is active. The guard is consistent with the commanded mode and the
  official moteus mode definitions; no source evidence supports widening it.
- The saved ramp evidence still does not contain the actual mode value that
  triggered the abort. The newest abort-detail change would expose it on a new
  attempt, but no such attempt has occurred.
- This agent execution currently has no `/dev/ttyACM*` device and no running
  Ground Station process visible in its process namespace. This proves only
  that this execution cannot currently access the USB endpoint; it does not
  prove the Cube is physically disconnected on Windows or in the operator's
  WSL session. No serial owner was displaced and no command was sent.
- Next: restore access to the already-connected Cube/command-enabled Ground
  Station and capture the detailed mode/fault/RPM/age from the fresh X-only
  feedback path. Also obtain the operator's observation of whether the prior
  brief 600 RPM command physically moved X. Do not retry movement until both
  evidence and current operator readiness are confirmed.

## USB Ground Station restored; idle baseline — 2026-12-05 16:33 UTC

- An escalated read-only device check found USB `303a:1001` at
  `/dev/ttyACM0`. Started the writable Ground Station in idle mode; PID 185180
  is the sole process holding the serial endpoint. No other serial probe or
  Ground Station process was started.
- The live Cube Diagnostics view showed pack voltage 24.370 V (raw 24.357 V,
  estimated average 4.062 V/cell). X was +0.3 RPM, mode 0, fault 0, with speed
  and diagnostics ages 0.18/0.13 s. Y was +0.3 RPM and Z −0.1 RPM; both were
  also fresh in this capture. No motor command was sent.
- Screenshot: `chat_outputs/usb-x-live-check-2026-12-05/gs-diagnostics-idle.png`,
  SHA-256 `31702ae4c7995f40581a7eb3e6fd7f014a70883cfc5affdb1b8fb9d8b8ee497f`.
- X idle preflight is currently supported by fresh live evidence. The earlier
  mode-abort cause remains unknown until the newly added detail is captured
  during an authorized X-only attempt. Await operator confirmation of current
  presence/readiness and of whether X visibly moved in the prior brief attempt;
  do not send a movement command before that confirmation.

## Ramp sequencing fix and supervised X test readiness — 2026-12-05 16:42 UTC

- The operator confirmed they are beside the Cube, the X wheel is clear, and
  ready; they report X did **not** visibly move during the earlier brief 600
  RPM attempt.
- Source inspection found that the previous `begin_x_ramp` path moved directly
  from each 0.5 s target to the next target. It did not issue STOP or confirm
  measured coast-down between steps, contrary to the test procedure. Updated
  `TimedMotorRun` so every 0.5 s step issues `STOP_WHEELS`, waits for fresh
  settled feedback, then runs a new three-second named countdown before the
  next target. A failed next-step preflight faults/inhibits the ramp. No guard
  was relaxed.
- Added regressions that verify command order `SET_WHEEL_RPM`, `STOP_WHEELS`
  for all five steps, that the next target is withheld until measured settle,
  and that loss of preflight after a stop inhibits the next step.
  `./.venv/bin/python -m unittest Tests.test_timed_motor_run` passed 19/19;
  `git diff --check` passed (Git emitted only an existing CRLF normalization
  warning for `Cube_Firmware/dependencies.lock`).
- Restarted the idle Ground Station to load the tested sequence. USB
  `303a:1001` is present; PID 185978 is the sole `/dev/ttyACM0` owner. The
  command-enabled Control page shows the X ramp button; no movement command
  has been sent yet.
- Fresh pre-test Cube Diagnostics at 16:42:29 showed battery 24.387 V pack
  (raw 24.442 V; estimated average 4.064 V/cell); X −1.3 RPM, mode 0, fault 0,
  RPM/diagnostics ages 0.19/0.11 s, and zero displayed Q current. Y was +0.5
  RPM, mode 0/fault 0; Z was −0.1 RPM, mode 0/fault 0, all fresh. X is inside
  the settled threshold; Z is not an X-only gate.
- Pre-test screenshot: `chat_outputs/usb-x-live-check-2026-12-05/gs-diagnostics-pretest.png`,
  SHA-256 `d3fe0f4931edb3e4912d6ddfc2cca26f925df43179188f05f0073bf0684131d3`.
- Next action: run the Ground Station’s named X ramp. The corrected sequence
  must stop and confirm measured settle after each target before starting the
  next countdown. The first 600 RPM step is also the diagnostic opportunity to
  capture the exact mode/fault/RPM/age that caused the earlier abort. If it
  recurs, stop there and analyze that evidence; do not continue the ramp.

## X motion observed; Cube current-settle mismatch found — 2026-12-05 16:49 UTC

- The operator reported that X visibly spun during the newly started ramp. The
  Ground Station screenshot at 16:44:27 showed the Cube rejecting a
  `SET_WHEEL_RPM` with `NOT_ALLOWED_NOW — MOTOR_OPERATION_BUSY_OR_STOP_NOT_SETTLED`.
  The ramp did not continue after that rejection. Because the Ground Station
  process ended before its full event log was preserved, the exact target and
  all command/ack timestamps for that physical movement are unavailable; do
  not assign it to a specific ramp step beyond the operator's report.
- After reconnecting, the Overview at 16:45:37 showed Wheel X −0.5 RPM, Q
  current −0.57 A, mode 0, fault 0, both feedback ages about 0.1 s. The
  Diagnostics capture at 16:46:16 showed X 0.0 RPM, Q current −0.52 A, mode 0,
  fault 0, speed/diagnostics ages 0.09/0.07 s, and battery 24.401 V pack
  (estimated average 4.067 V/cell). Y was near zero and fresh; Z was stale at
  about 0.55 s. X speed is stopped, but measured current is still above the
  Cube's idle-current threshold.
- IMU after the reported movement remained LIVE: at 16:45:37 raw gyro was
  approximately (+0.0196, +0.0176, −0.0163) rad/s and accelerometer
  (−1.17, +9.55, +1.88) m/s². The available attitude estimate changed from
  yaw −24.21° at 16:40:23 to −15.03° at 16:45:37, but those captures are over
  five minutes apart and there is no sample synchronized to the brief spin.
  This cannot attribute that yaw change to the wheel. IMU measures Cube body
  motion; encoder RPM is the direct measurement of wheel spin.
- Root cause of the latest Cube rejection: the active flashed X profile
  (`chat_outputs/usb-x-rpm-ramp/board_profile.hpp`) sets
  `preflight_idle_current_limit_a = 0.1`. Cube mode-0 feedback validation also
  requires measured Q current within this bound before output is allowed again.
  The Ground Station's previous `STOP` settled check only checked mode, fault,
  and near-zero RPM, so it could start the next countdown while current was
  still −0.52 A; the Cube then correctly refused the next setpoint as busy/not
  settled. This explains the newer rejection but does not recover the actual
  controller mode from the earlier “contradictory mode” abort.
- Fixed the Ground Station preflight and stop-confirmation checks to require
  finite measured Q current within ±0.1 A, matching this X-only Cube profile.
  Missing or excessive current now blocks the next run. Added a regression
  proving −0.52 A blocks preflight/settle and ±0.1 A is accepted. Combined
  targeted suites `Tests.test_timed_motor_run` and
  `Tests.test_wheel_rpm_heartbeat` passed 24/24; `git diff --check` passed
  (same pre-existing CRLF warning for `Cube_Firmware/dependencies.lock`).
- Captures: `gs-ramp-rejection.png` SHA-256
  `c2de6a59bbd1202da4321e6e3bee3b3ac2102cdc36dc7ebefb45c99e75062446`;
  `gs-overview-after-reported-motion.png` SHA-256
  `f5571d2d459442bc2e3af1970fd4b2803deb4844651a15860d5ea58d3bb478c0`;
  `gs-diagnostics-after-reported-motion.png` SHA-256
  `805b6b08cd31b7cd8646e5a3aaa49bb45f3710888970634cd1616fee94ba144f`;
  all in `chat_outputs/usb-x-live-check-2026-12-05/`.
- After several additional minutes without another RPM target, Diagnostics at
  16:50:55 still showed X Q current −0.57 A, despite 0.4 RPM, mode 0, fault 0,
  and fresh 0.16/0.09 s feedback. Battery was 24.400 V. Y and Z RPM were near
  zero; Z feedback was fresh in this capture. This confirms the X idle-current
  criterion has not yet returned inside the configured ±0.1 A re-arm window.
  Screenshot `gs-diagnostics-current-at-1650.png`, SHA-256
  `491566cdfd0d3295d4978626224a8488ff4720a9d44882dc75e7cdccb6e481e6e`.
- No further RPM target has been sent. Reload the Ground Station with the
  current Q-current gate, confirm it continues to show X as mode 0/fault 0,
  then monitor until Q current is within ±0.1 A and a fresh settled preflight
  passes. Do not relax the Cube or UI current threshold if the reading remains
  above it; investigate the persistent current first.
- Restarted the Ground Station after the Q-current gate change. At 16:52:13 the
  live Overview again showed X near zero (−0.4 RPM), Q current −0.49 A, mode 0,
  fault 0; Y +0.1 RPM and Z −0.2 RPM were also fresh. IMU showed yaw −15.22°,
  roll +98.72°, pitch −8.83°, gyro about (+0.0195, +0.0179, −0.0183) rad/s,
  and acceleration about (−1.146, +9.536, +1.890) m/s². These post-event values
  are steady-body snapshots, not a time-synchronized record of the spin.
  Screenshot `gs-overview-current-after-gate.png`, SHA-256
  `38576e866daf78e2446bda8036dcbabafcf4542c14b2d68ab622c26f9ba6085c`.
- Official moteus register documentation confirms mode 0 means stopped, and
  register `0x004` is measured Q-phase current in amperes. Source:
  https://mjbots.github.io/moteus/protocol/registers/. Therefore the near-zero
  encoder speed/mode-0 sample supports that the wheel had stopped at capture;
  the persistent fresh −0.49 A Q-current sample remains a separate mismatch
  with this Cube profile's 0.1 A re-arm threshold. It is not safe to infer that
  the current is a sensor offset or ignore it without further evidence.
- The updated Ground Station remains open and connected to USB with the X RPM
  controls loaded. It has sent no new target since the rejected step. Next
  action remains diagnosing the persistent X Q-current reading while holding
  motor output inhibited; do not resume the ramp until the Cube's preflight
  accepts the measured settled state.

### IMU and wheel snapshot for motion tracking — 2026-12-05 16:55 UTC

- Preserved the Ground Station Diagnostics capture at
  `chat_outputs/usb-x-live-check-2026-12-05/gs-diagnostics-imu-at-1655.png`,
  SHA-256 `a6a3546302ae1896d3ac29aa5050d0c4f397f0ff88a3d048335a51d04f0de1ef`.
  Its UI timestamp is 16:55:08.097 UTC.
- At that capture the Cube reported raw gyroscope
  (+0.01882, +0.01719, −0.01772) rad/s and accelerometer
  (−1.1606, +9.5349, +1.9118) m/s². These are one stationary-looking sample,
  not a synchronized motion trace; they cannot establish whether the Cube
  moved during the brief wheel spin.
- The direct wheel feedback in the same capture was X −0.2 RPM and −0.52 A,
  mode 0/fault 0, with RPM/diagnostics ages 0.18/0.08 s. Y was −0.6 RPM and
  approximately 0 A; Z 0.0 RPM and approximately 0 A (Z sample age 0.41 s).
  This supports X being stopped at capture, while the persistent X Q-current
  still violates the configured ±0.1 A re-arm condition. No new target was
  sent.
- The difference between the 16:52:13 and 16:55:08 gyro snapshots is small
  (about 0.001–0.002 rad/s per component) and is consistent with ordinary
  sample variation, but two snapshots are insufficient to quantify motion.
  Attitude/IMU measures Cube body rotation and acceleration; encoder RPM is
  the direct wheel-speed reading. To track a future movement, record the raw
  IMU trace and independent RPM samples continuously with a common time base
  before, during, and after the command. Do not infer the wheel's speed from
  body IMU or from the target trace.
- A newer live capture was not possible from this execution environment:
  `/dev/ttyACM0` and the desktop display are not visible here. This entry is
  limited to the timestamped Ground Station screenshot above; it does not
  claim current live Cube access.
- Source inspection confirms the Diagnostics “Export last 10 s raw IMU/MAG
  trace” writes original gyro, acceleration, magnetometer values, the Cube
  timestamp, and Ground Station monotonic receive time. It does not include
  motor RPM or controller state, so it cannot by itself synchronize body
  motion with wheel response. No exported CSV was present in the X-check
  capture folder. For the next supervised attempt, preserve this sensor CSV
  alongside a timestamped RPM/command capture; keep the two streams distinct
  until their receive-time alignment is verified.

### Live read-only follow-up — 2026-12-05 17:06 UTC

- Escalated read-only access now confirms USB `303a:1001` is enumerated and
  `/dev/ttyACM0` exists. Ground Station PID 186645 is the only process holding
  the serial device. The existing session remains on Cube Diagnostics; no
  second serial client was opened and no command was sent.
- Captured the live window at 17:06:34.353 UTC:
  `chat_outputs/usb-x-live-check-2026-12-05/gs-diagnostics-live-1706.png`,
  SHA-256 `1e3b9848e796b50df6eee62efdb725f68699f47ac623aae03c065d20fff8eb0a`.
  Battery was 24.366 V. X was +0.1 RPM, mode 0, fault 0, with speed and
  diagnostics ages 0.19/0.15 s; measured Q current was −0.57 A. Y was −0.4
  RPM and fresh. Z was +0.1 RPM and fresh in this capture (0.21/0.18 s).
- IMU at the same capture reported gyro
  (+0.01852, +0.01852, −0.01785) rad/s and acceleration
  (−1.1073, +9.5469, +1.8429) m/s². Compared with 16:55:08, these values are
  similar, so there is no evidence of sustained body motion in these two
  separated snapshots. They do not measure the earlier brief spin.
- Source review confirms the firmware requests moteus diagnostics registers
  `0x003..0x004` and maps register `0x004` directly to measured Q current as a
  decoded finite IEEE float; the Ground Station displays that value without
  rescaling. This is consistent with the moteus register table’s unit of
  amperes, but does not independently prove whether the controller’s reported
  −0.57 A is a true physical current or an offset/configuration/reporting
  anomaly. Mode 0 and near-zero encoder speed coexist with this value. Keep
  the ±0.1 A re-arm gate in place until the discrepancy is explained.
- The Diagnostics CSV export dialog opened, but no CSV was written. Do not
  treat an IMU/MAG CSV as captured. The existing screenshots remain snapshots;
  synchronized motion analysis still needs a successful time-series export.

### Preparing a full synchronized run capture — 2026-12-05 17:16 UTC

- The operator proposed reproducing the X command while recording every
  reading. That is the right diagnostic approach, but the live X Q-current
  remains outside the Cube's preflight threshold; no setpoint was sent.
- Source inspection found that the Telemetry tab keeps only the latest 500
  decoded frames, while the plot keeps a 20-second, 600-point display history.
  Neither is a durable record of a full ramp. The existing IMU export also
  excludes motor and command records.
- Added a bounded, 50,000-record Ground Station motion trace. It timestamps
  decoded RX frames and successfully sent TX frames with host monotonic time
  and UTC, preserving their JSON payloads. Captured IDs include motor speeds,
  motor diagnostics, raw IMU/MAG, battery, sensor status, RPM/STOP commands,
  ACKs, command rejections, and feedback-timeout readback. The Cube Diagnostics
  tab now has “Export motor + IMU run trace” (JSONL). This is passive logging;
  it does not change motor guards or send commands. A UI restart is required
  before the recorder is available in the active session.
- Focused trace tests passed 2/2; `py_compile` passed for the recorder and
  edited Ground Station UI modules; `git diff --check` was clean.
- Restarted the idle Ground Station to load the recorder. The refreshed UI at
  17:15:28 showed USB connected, battery 24.359 V, X +0.2 RPM, Q current
  −0.52 A, mode 0/fault 0, speed/diagnostics ages 0.32/0.23 s. IMU was
  gyro (+0.01905, +0.01585, −0.01945) rad/s and accel
  (−1.1522, +9.5355, +1.8537) m/s². Z was stale at 0.78 s; it is not an
  X-only gate. No motor target was sent.
- Screenshot `chat_outputs/usb-x-live-check-2026-12-05/gs-diagnostics-trace-live-1715.png`,
  SHA-256 `9df5a075c9c258a2a6c1c8e15d61004bc0873859eb112c5f5351be5b46c80d82`.
- The run trace is now implemented but a JSONL capture has not yet been
  exported. The fresh screenshot's X Q-current still exceeds the Cube's
  configured ±0.1 A re-arm window. Keep output inhibited and investigate this
  discrepancy before reproducing the movement command; do not lower or bypass
  the gate based on the IMU or visual reading alone.

### Idle-trace result; no motor movement — 2026-12-05 17:18 UTC

- Exported the current bounded Ground Station buffer to
  `chat_outputs/usb-x-live-check-2026-12-05/x-idle-baseline-trace-1716-1718.jsonl`.
  SHA-256 `5a879dcbc57520ed2f67dc41340050ce8d6f2db0685b76fc7e0bf9e523bd102f`;
  3,562 records spanning 17:16:52.537–17:18:03.225 UTC. This is only an idle
  baseline, not a movement capture. There are no motor-target or STOP TX
  records in it; no movement occurred in this interval.
- Across 703 valid speed packets, X measured RPM ranged −1.16 to +1.15
  (mean −0.001). Across 690 valid controller diagnostic replies, X Q current
  ranged −0.623 to −0.487 A (mean −0.534 A), while mode was 0, fault 0, and
  reported torque exactly 0.000 Nm in all 690 replies. Y and Z Q current means
  were +0.00044 A and −0.00295 A respectively, with their torque also 0.000
  Nm and mode 0/fault 0 throughout. The nonzero current report is isolated to
  X and persists across this 71-second idle capture; it is not a one-sample
  transient or a display-rounding effect.
- Z had 15 reply timeouts and 2 reply errors among 670 queries in this trace;
  this remains context only and does not gate the X-only run.
- This strengthens the diagnosis that the re-arm block comes from a
  persistent X Q-current/torque inconsistency. It does not establish whether
  the value is stale, offset, or true current. Official moteus documentation
  defines mode 0 as stopped and register `0x004` as measured Q current in
  amperes, but does not state that this value must be zero in mode 0:
  https://mjbots.github.io/moteus/protocol/registers/. The physical baseline
  identifies these controllers as moteus r4.11, so current-sense claims for a
  different controller model are not sufficient to relax this gate.
- The operator noted the saved CSV contained no motor movement. Agreed: it is
  idle-only sensor data and cannot serve as proof of the requested run. The
  JSONL above is retained solely as a timestamped baseline for comparison;
  do not ask the operator to save this idle trace again.

### Follow-up: verify the X-current telemetry path — 2026-12-05

- Reviewed the full request/decode/display path against the moteus CAN
  protocol. The Cube sends a float-register read of `0x003..0x004` (request
  subframe `0x1e, 0x03`), and the decoder assigns returned register `0x003` to
  output torque and `0x004` to measured Q current. The controller reply is
  timestamped per wheel; the Ground Station validates and displays the value
  directly, without scaling or substituting another field.
- The existing transport unit tests contain request-byte assertions and a
  paired torque/current reply vector (`−0.8 Nm`, `1.25 A`) which verifies that
  the two decoded registers do not get swapped. This makes a simple register
  order or UI scaling mistake less likely. It does not independently verify
  that this physical controller’s Q-current measurement is calibrated.
- The idle trace shows X current varying between samples (−0.623 and −0.487 A,
  mean −0.534 A) while the reported torque stays exactly 0 Nm, the mode stays
  0, and measured RPM remains within about ±1.2 RPM. The Cube's X-only
  preflight and the GS both enforce the configured ±0.1 A idle-current gate;
  therefore neither can start the requested motion from these observations.
- Official moteus documentation identifies mode 0 as stopped and register
  `0x004` as measured Q-phase current in amperes. It does not say that a
  stopped controller must report exactly zero Q current. The current trace
  therefore establishes a persistent observed discrepancy, not its cause.
  References: [moteus CAN protocol](https://mjbots.github.io/moteus/protocol/can/)
  and [moteus register reference](https://mjbots.github.io/moteus/protocol/registers/).
- No command, motor output, firmware flash, or guard change was made during
  this source review. The next useful evidence is an independent read of the
  same X controller’s live diagnostic register (or a controller-side current
  calibration/reference check) while outputs remain stopped. Until that
  agrees with the Cube reading or explains the offset, keep the current gate
  and do not claim a movement trace exists.
- New manufacturer-source lead: the official `mjbots/moteus` changelog has an
  unreleased firmware fix for r4.8-and-later/r4.11-class current-sense behavior.
  It says re-running the DRV8353 current-sense amplifier auto-calibration at
  every enable could leave a step in one phase current reading at zero current
  on some units, degrading low-current control. This is a plausible lead for
  the observed X-only offset, not proof: the installed moteus firmware version
  is absent from Cube telemetry, and the reported quantity is Q current rather
  than a direct phase-current channel. Do not apply a correction or update
  controller firmware until its version and applicability are confirmed.
  Source: [official moteus firmware changelog](https://github.com/mjbots/moteus/blob/main/CHANGELOG.md).
- This narrows the next read-only investigation: obtain the moteus firmware
  version for each CAN node, compare it with the changelog fix, and then decide
  whether the −0.53 A X report is a controller measurement issue or a Cube
  transport issue. The current Cube query does not request the firmware-version
  register, so that version has not yet been established.
- At 17:28:56 UTC, a fresh host-side USB check again found Cube VID:PID
  `303a:1001` at `/dev/ttyACM0`; `fuser` identified Ground Station PID 188589
  as the serial owner. Do not start a second USB client. The app is running,
  but this shell could not capture its X display; no fresh post-17:18 numeric
  telemetry was obtained and no command was sent.

### Read-only moteus version telemetry added locally — 2026-12-05

- Added a request for moteus register `0x101` (firmware version) to the
  Cube's existing read-only CAN-FD diagnostics query. The reply decoder treats
  this register as optional; a controller error/unavailable version does not
  invalidate its existing speed, mode, fault, current, voltage, or temperature
  feedback. The value is published as an optional raw uint32 array in
  `MOTOR_DIAGNOSTICS`, accepted by older/newer Ground Station schemas, and shown
  as a version column in the shared Cube Diagnostics motor table.
- Added protocol/decoder/session/model coverage. Host C++ build succeeded for
  `adcs_motor_transport_test` and `adcs_tmtc_test`; CTest passed
  `control.motor_transport` and `control.tmtc_session` (2/2). Python motor
  telemetry/sensor validation tests passed (24/24), and `py_compile` passed for
  the edited Ground Station modules. `git diff --check` passed; Git reported
  only the existing CRLF normalization warning for `Cube_Firmware/dependencies.lock`.
- This is a local source change only. It has not been built with ESP-IDF,
  flashed, or observed on the Cube. No motor command or controller-setting
  change was made. Do not delay the requested X check for this diagnostic: if
  the operator's power cycle clears the existing X-current preflight block,
  continue the supervised check on the current image. If the block remains,
  preserve it and use the version telemetry after a fresh backup/build/flash
  to verify whether the moteus changelog lead applies.
- At 17:36 UTC the operator said they would power-cycle the Cube and then
  wanted the motor check. The USB device is currently enumerated and still
  owned by the existing Ground Station process; the operator has not yet
  reported the power-cycle complete. No RPM command has been sent. After the
  operator reports it is back, reacquire fresh X feedback and use the current
  firmware's own preflight before giving the countdown.

### Power-cycle verification — 2026-12-05 17:41 UTC

- After the operator's power cycle, the Espressif USB device is again present as
  `303a:1001`, Bus 001 Device 007, at `/dev/ttyACM0`. `fuser` shows the existing
  Ground Station process (PID 188589) as the sole serial owner; it is running
  `python -m Ground_Station.ground_station --transport serial --serial-port
  /dev/ttyACM0 --auto-connect`. No second serial client was opened.
- Captured the visible Ground Station Diagnostics tab at 17:41:31 UTC. It shows
  battery 24.328 V; Wheel X −0.3 RPM, 0.00 A Q current (display precision),
  mode 0, fault 0, speed age 0.11 s and current age 0.06 s. Y is −0.1 RPM,
  mode 0/fault 0; Z is −0.5 RPM, mode 0/fault 0. All rows display recent RPM
  and current telemetry. X is therefore freshly idle in this screenshot; this
  does not yet prove the Ground Station's timed-run preflight history or Cube
  command gate will accept a run.
- Screenshot: `chat_outputs/usb-x-live-check-2026-12-05/gs-diagnostics-post-cycle-1741.png`
  SHA-256 `aa5b310128a6a429d50bda0cb4f9f0625424975010c4918f30725c3e0393bc7a`
  (115,463 bytes).
- No RPM command, STOP command, firmware flash, or motor-output change has
  occurred after the power cycle. Awaiting current operator confirmation that
  they are beside the Cube, the X wheel is clear, and ready for the first
  600 RPM / 0.5 s movement step before initiating the Ground Station ramp.

### Ground Station reconnected; capability verified, live preflight still needed — 2026-12-05 18:31 UTC

- Revalidated the physical USB path: `lsusb -d 303a:1001` reports Espressif Bus 001 Device 007; `/dev/ttyACM0` exists. Ground Station PID 193647 is the sole serial owner, running `python -m Ground_Station.ground_station --transport serial --serial-port /dev/ttyACM0 --auto-connect`.
- The active application partition readback remains SHA-256 `3a348c3fb9f9a2c448139c97e74bb87fb4c982e4922ddcb615012ba0d8ebb7c5`, matching the X-only command-enabled image. No flash or motor command was made in this check.
- The visible Ground Station event log records its 18:19:38.758 USB capability recheck as `device=CUBE, SET_WHEEL_RPM=True, wheel_rpm=(-3000.0, 3000.0)`. This confirms the command capability/range gate only; it is not a current motor preflight.
- The previous visual Overview capture at 18:20:04 showed X +0.5 RPM, mode 0, fault 0, with live feedback age about 0.3 s; Z was stale and remains irrelevant to this X-only check. That reading is now too old for a new movement. The latest visible UI is on Event Log, and no new live X/battery/controller sample is available from that view.
- Attempts to switch the visible notebook in this execution did not change its selected page. No command was injected around the GS. Next, inspect fresh X/battery/mode/fault feedback through the Ground Station Control/Diagnostics page, then use its normal X-ramp button only if preflight passes. First movement remains 600 RPM for 0.5 s with the named countdown; inspect the new mode-abort detail and let the existing abort send STOP if needed. Z remains excluded from the X gate.

### Live Control view reopened; ramp not started — 2026-12-05 18:37–18:40 UTC

- Resized the existing Ground Station window to the available desktop so the complete Control panel and X-ramp button are visible. The same Ground Station PID 193647 remains the sole `/dev/ttyACM0` owner; no second client was opened.
- The 18:37:34 Control screenshot showed Wheel X measured about +0.5 RPM and `LIVE`, Y about −0.2 RPM and `LIVE`; Z was shown around zero and its history was sparse. This confirms the Control panel was receiving live X/Y data at capture time. Battery and controller mode/fault details were not on this panel; they must still be checked in Diagnostics or by the ramp's own preflight.
- Screenshot saved at `chat_outputs/usb-x-live-check-2026-12-05/gs-control-live-1837.png`, SHA-256 `b51d4bdc8a073f436cf5e58940a41ae8365df52d95ede7b344c5885c57659314`.
- Correction: the prior chat message displayed “3 … 2 … 1” but I did **not** successfully activate the Ground Station ramp. No X RPM target or STOP from a new test is evidenced in the Event Log; no movement test is claimed. The ramp remains pending.
- The next action is to activate the visible `RUN X RAMP 600 → 3,000 RPM` button in Control through the Ground Station UI, verify its own countdown appears, and capture the run trace. The app must be observed through the sequence; if its preflight rejects, record the exact reason without sending an alternate command. The first target remains 600 RPM for 0.5 s, and the active mode/freshness/stop guards remain unchanged.

## Separate colleague-demo Wi-Fi investigation and measured X pulse — 2026-12-05

- The active work was redirected to the separate colleague demo. Its package
  was flashed at its documented offsets after a full 8 MiB backup. The backup
  is `chat_outputs/demo-probe-2026-12-05/pre-demo-full-8MiB-2026-12-05.bin`,
  exactly 8,388,608 bytes, SHA-256
  `898bd7bff227ab1bb0439ba5f1ed4b8cbd2896f5a9bb2460cb59c55e2e399dee`.
  The four packaged firmware hashes match `firmware/SHA256SUMS.txt`; no erase
  or NVS write was issued. This is separate from the local USB/TMTC firmware
  work recorded above.
- On the demo WebSocket page, one supervised X + step was issued from zero,
  then STOP. Its target was 600 RPM for approximately 0.59 s, peak measured
  controller RPM was 594.4, and measured speed fell below 2 RPM about 0.70 s
  after STOP acknowledgement. This is an observed demo command/telemetry
  exercise, not the formal exact 0.5 s step and not a test of our USB firmware.
  The physical axis/direction report for this specific pulse remains pending;
  do not infer physical mapping from the logical X telemetry slot alone.
- A new read-only follow-up on the demo ran at 20:32–20:34 UTC. It verified
  `/info` as `65b2a8f`, ESP-IDF v6.1, IP `192.168.4.1`; two sanitized HTTP
  snapshots succeeded. A 60-second observer sent one session PING and no
  motor/mode/STOP/buzzer/camera/CAN command. It recorded 1,498 controller
  telemetry frames at 25.0 Hz, 595 camera frames at 9.9 fps, all three
  controllers at mode 0/fault 0, zero CAN drops, and battery around 24.50 V.
  Each reported controller speed remained within ±2 RPM at the zero setpoint.
  The separate Cube RPM estimate simultaneously ranged around ±80–103 RPM,
  so it remains untrusted as physical shaft-speed feedback.
- Evidence and hashes are in
  `chat_outputs/demo-probe-2026-12-05/` and summarized in
  `Docs/integration/COLLEAGUE_DEMO_REQUIREMENTS_AND_PROBE.md`. The demo path
  uses Wi-Fi; the USB Ground Station ramp remains **not run** and must not be
  reported as completed by this demo test. No physical ramp beyond the single
  X pulse has been run.
- A fresh read-only preflight at 20:45 UTC captured 375 `CBTM` frames over
  14.887 s (25.12 Hz, maximum gap 0.151 s), all axes at zero target/mode/fault,
  zero CAN-drop delta, and pack voltage 24.472–24.478 V. The raw capture is
  `chat_outputs/demo-probe-2026-12-05/ws-preflight-2045.jsonl` (SHA-256
  `c1d0b8d7f8704323c2a52db42ba79dd477f4d0c2678a5cccccced3627728ccc0`). No
  motor command was sent. The physical ramp still requires current operator
  readiness; the earlier demo X pulse's physical motor/direction is not yet
  identified.
- At 20:53–20:58 UTC, Edge was reopened to the demo page and visually verified
  connected at `192.168.4.1`, IDLE, image on (~10 fps), with all wheel targets
  zero and each visible wheel showing stopped/no fault. The new 15 s Wi-Fi
  capture contains 375 `CBTM` frames at 25.07 Hz, 0.156 s max gap, no CAN-drop
  increase and 24.447–24.453 V battery. Screenshot:
  `chat_outputs/demo-probe-2026-12-05/desktop-demo-controls-scrolled-2058.png`
  (SHA-256
  `06633449dc34124299b578e82c50d261d588eeec5f545bd779dc43fa7861592f`). Raw
  capture:
  `chat_outputs/demo-probe-2026-12-05/ws-preflight-visible-2057.jsonl` (SHA-256
  `7fd09d178e34fcf97d86bfffe954d531250d482a60715f48827e4975b5060070`). No
  motor command was sent; the prior physical readiness confirmation is no
  longer current enough to assume for a new run.

### Colleague demo selected for separate Wi-Fi ramp goal — 2026-12-05 20:02 UTC

- The active task switched from the project's USB Ground Station image to the
  colleague's packaged Wi-Fi demo. That demo was flashed using its documented
  four offsets after a verified full 8 MiB backup; current live `/info` now
  identifies app `65b2a8f`, IDF v6.1, factory partition. The backup and flash
  manifest are in `chat_outputs/demo-probe-2026-12-05/`. No erase command was
  issued and NVS was not written.
- After a demo HTTP restart, the Wi-Fi page reconnected and a fresh 15-second
  read-only stream showed approximately 25 Hz telemetry, three moteus
  position-mode (mode 10) controller slots with fault 0 and zero CAN drops,
  and battery around 24.68 V. The page-level wheel selection is velocity mode;
  these are distinct layers.
  See `Docs/integration/COLLEAGUE_DEMO_REQUIREMENTS_AND_PROBE.md` and the
  owner-only captures in `chat_outputs/demo-probe-2026-12-05/`.
- A separate operator-requested demo-page X pulse was later sent over Wi-Fi:
  600 RPM target for about 0.59 s, peak measured 594.4 RPM, STOP ACK status 0,
  and measured settling below 2 RPM about 0.70 s after STOP ACK. Evidence and
  limitations are recorded in `COLLEAGUE_DEMO_REQUIREMENTS_AND_PROBE.md`.
  This does not count as a run by our USB firmware. The USB Ground Station
  ramp above remains unperformed; returning to it requires restoring its
  separate image using the relevant flash manifest and rollback procedure.

### Colleague demo fresh idle audit — 2026-12-05 21:02–21:05 UTC

- Cross-record only: the separate colleague demo, not this project's USB
  firmware, was observed over Wi-Fi at `192.168.4.1`. A new 60-second
  read-only stream delivered 1,497 motor telemetry frames (25.07 Hz), 601
  camera frames (~10.03 fps), and 103 successful keepalive ACKs. All wheel
  targets, modes and faults were zero; controller-reported RPM stayed within
  about ±1.9 RPM; CAN-drop count did not increase; pack voltage was
  24.436–24.444 V. The Edge page was visibly connected and displayed idle
  readings. No motor command or USB Ground Station action was made.
- Raw capture, decoded CSV, summary, HTTP snapshots and screenshot are recorded
  with hashes in
  `Docs/integration/COLLEAGUE_DEMO_REQUIREMENTS_AND_PROBE.md`, section
  “Fresh Wi-Fi idle audit and visible page”. This does not change the USB
  project's hardware-test status and does not count toward the USB motor
  check.

## Project firmware restored; X-only Wi-Fi check staged — 2026-12-05 23:09 UTC

- The user explicitly retracted the previously recorded 12 V phase-voltage
  limit and said it was invented. It is not a requirement or gate for this
  check. The current X profile retains its software target ceiling of 3,000
  RPM, its 0.05 N·m velocity torque limit, acceleration bound, measured-speed
  stop, current/fault checks, host-command lease, and stop confirmation. The
  software target ceiling is not a verified controller-side overspeed clamp.
- Before replacing the colleague's demo, captured an 8 s passive Wi-Fi
  baseline: 201 `CBTM` frames (~25 Hz), all wheel targets zero, no mode/fault
  changes, battery 23.810–23.814 V. Raw capture SHA-256
  `ef0397cac2fcce82a6fec84a22ddbd2120516b7ffad273d06a8401df24bf25da`.
- Took a fresh full 8 MiB backup of the demo flash:
  `chat_outputs/usb-x-code-check-2026-12-05/pre-project-flash-full-8MiB.bin`,
  8,388,608 bytes, SHA-256
  `6aca12a48355af46c49ad0abcff5bc000ff1e8b5714f0bf33d5fa330a94ac3e2`.
- Rebuilt the current Cube source with ESP-IDF 6.1.1 and the local X-only
  profile. The profile enables only X output (bus 0/node 1), requests Wi-Fi AP
  mode for the Ground Station, and advertises a ±3,000 RPM command range. The
  Cube now creates the local AP `Cube-ADCS-XCheck` and exposes its TMTC server
  on TCP port 5000. AP credentials are held only in the local commissioning
  profile; the firmware does not print them. Wi-Fi storage is RAM-only during
  runtime. The Ground Station must use Wi-Fi/TCP; USB was used for flashing
  and status probes only.
- The first build's idle-current preflight threshold (0.1 A) was below the
  controller's observed X baseline. A 20 s read-only capture contained 169
  valid X diagnostics: q-current 0.374–0.467 A (median 0.416 A), mode 0, fault
  0, output torque 0, and measured speed −1.25 to +1.29 RPM. Y and Z also
  showed repeatable signed current offsets with mode/fault/torque zero. This
  is recorded as a measured idle-current baseline, not proof of actual motor
  torque. The X-only local profile now sets the preflight threshold to 0.6 A,
  just above this measured range; its command current/torque limits are
  unchanged. Capture SHA-256
  `8c86f0aec69278b612a2fc113ac0b6725b87b271e17e87840aa30e4c9cee2501`.
- After that profile adjustment, took another fresh full-flash backup of the
  first project image:
  `chat_outputs/usb-x-code-check-2026-12-05/pre-current-offset-tuned-full-8MiB.bin`,
  8,388,608 bytes, SHA-256
  `e286f6c75fa166a16704b969d4ec25980650483d9d89a1ea97b4d9497dd258c0`.
- Final app image:
  `chat_outputs/usb-x-code-check-2026-12-05/cube_adcs.bin`, 1,191,424 bytes,
  SHA-256 `4c58182599fabc730be383db679636c0fe64cc05ee3ed4c13ca9761b9fa9dfe7`.
  It was flashed only to the factory app partition at `0x20000`; esptool
  verified the written image hash. Bootloader, partition table, and NVS were
  not erased or written.
- A post-flash USB read-only probe confirmed `LINK_STATUS` state 3 at
  `192.168.4.1`, no Wi-Fi startup error, capability range ±3,000 RPM, and the
  battery at 24.86 V (4.14 V average per cell; warning/critical false). X/Y
  speed and diagnostics were fresh, mode 0, fault 0, and zero output torque;
  X q-current remained about 0.466 A and speed about −0.29 RPM. Z freshness
  remained intermittent and is not an X-test gate. No motor command was sent.
  Probe SHA-256 `3452690d68ae1820ee62475e947d0bb1cc94bca064e4abe3ddecae1bf1102665`.
- Windows was connected to the project AP. Ground Station process PID 214540
  is open and has an established TCP connection to `192.168.4.1:5000`. The
  Ground Station window is visible under WSLg. A screenshot could not be
  captured because the WSLg X server rejected `X_GetImage`; this is not being
  reported as a screenshot-verified display of live plotted values.
- The direct RPM path has a 300 ms host-command lease; its controller velocity
  frame carries a 100 ms watchdog. The generic `CAPABILITIES.link_loss_action`
  remains `NONE`; these path-specific timeout behaviors are separate. The
  final movement attempt still must be watched in the visible Ground Station.
- **Current stop state:** all outputs are idle. No motor command has been sent
  by this project image. The X-only ramp is ready after the operator confirms
  they are beside the Cube and the X wheel is clear. Start at the reviewed
  600 RPM step; stop and confirm measured settling before each next step. Do
  not gate this X-only check on Z freshness.

## Provisional current and torque settings — 2026-12-05

- The user clarified that the 5 A current basis, 2.5 A software current
  tripwire, and 0.05 N·m velocity torque value were guesses/working
  assumptions. They are not verified motor ratings or controller-side limits.
- Keep these values explicitly provisional and open to evidence-based
  adjustment or complete removal, like the withdrawn 12 V value. The older
  colleague demo did use a 0.05 N·m request and the X wheel moved, but that
  observation does not validate the value for this firmware or establish a
  safe rating.
- This update changes source comments and documentation only. It does not
  change the numeric values in the staged/flashed profile, rebuild or reflash
  the Cube, or issue motor commands. The user-directed 3,000 RPM test ceiling
  remains a separate software bound and is not a verified controller clamp.

## X +1200 RPM early-stop diagnosis and timestamp guard — 2026-12-06

- Re-read the active goal objective, current source, build artifacts, and the
  complete progress record before continuing. The previous physical attempt is
  still an aborted attempt, not a successful 1.0 s run: Ground Station sent
  Wheel X +1200 RPM (seq 7), received acceptance, refreshed the same target
  (seq 8) about 127 ms later, then received `ACTIVE_RPM_FEEDBACK_STALE` and
  sent STOP. The Cube accepted STOP. Captured controller telemetry remained
  mode 0/fault 0; the sampled X speed stayed close to zero. Raw evidence:
  `chat_outputs/usb-x-code-check-2026-12-05/x-1200rpm-1s-mode-transition-retry-2026-12-05.jsonl`.
- Source review found a concrete false-stop path. Both `observation_task` and
  `network_task` call `MotorCheckRuntime::poll(now)`. The observation task
  captures `now`, performs sensor/battery work, and only then calls the motor
  poll. A concurrent Ground Station command can start after that timestamp was
  captured. The old poll code treated `now < direct_rpm_started_us_` as stale
  feedback, which can immediately latch `ACTIVE_RPM_FEEDBACK_STALE` before
  the 500 ms feedback window elapses. This matches the observed short interval
  and is reproducible in a host regression fixture; the old physical log does
  not contain the two internal timestamps, so attribution of that exact prior
  event remains strongly supported by code and timing, not directly logged on
  the Cube.
- Fixed `MotorCheckRuntime::poll` to advance a caller-provided poll timestamp
  to the current monotonic clock when another task has made it stale. This
  retains the actual 500 ms feedback expiry and the existing stop/inhibit
  behavior; it does not relax stale-feedback, fault, lease, watchdog, battery,
  or RPM guards. Added a regression test that starts a command after a poll
  timestamp was captured, then verifies that the delayed poll does not stop
  the command immediately and that valid feedback can subsequently be seen.
- Verification passed: `cmake --build chat_outputs/usb-motor-host -j2`;
  `ctest --test-dir chat_outputs/usb-motor-host --output-on-failure` (82/82);
  `.venv/bin/python -m unittest Tests.test_timed_motor_run
  Tests.test_wheel_rpm_heartbeat` (25/25).
- ESP-IDF 6.1.1 build passed with runtime, sensing, motor transport, the local
  X-only profile and a build-local sdkconfig. Command:
  `idf.py -C Cube_Firmware -B chat_outputs/x-1200-poll-timestamp-fix-build-2026-12-06
  -DIDF_TARGET=esp32s3
  -DSDKCONFIG=$PWD/chat_outputs/x-1200-poll-timestamp-fix-build-2026-12-06/sdkconfig
  -DADCS_ENABLE_RUNTIME=ON -DADCS_COMPILE_SENSING_DRIVERS=ON
  -DADCS_COMPILE_MOTOR_TRANSPORT=ON
  -DADCS_RUNTIME_PROFILE_HEADER=$PWD/chat_outputs/usb-x-code-check-2026-12-05/board_profile.hpp
  build` (after setting the project-local ESP-IDF 6.1 `IDF_TOOLS_PATH` and
  sourcing its `export.sh`). Image:
  `chat_outputs/x-1200-poll-timestamp-fix-build-2026-12-06/cube_adcs.bin`,
  1,191,056 bytes, SHA-256
  `2f8e1f184a6cf33a9e373cde74cc75b9bafa44292bf878e36b2e3cb4c03f9f6d`.
  The initial accidental minimal configuration was recognized by its missing
  runtime components and small image; it was not flashed. The separately
  configured full runtime image above is the candidate image.
- The current read-only TCP monitor at 00:47 UTC showed battery 24.74 V,
  warning/critical false, controller mode 0/fault 0, and fresh X telemetry near
  zero RPM. It also showed Z packet timeouts, which remain outside this X-only
  test gate. No motor command was sent in this diagnostic session.
- Flashing is pending because this WSL environment currently has no
  `/dev/bus/usb` and no `/dev/ttyACM0`; `lsusb -d 303a:1001` reports libusb
  initialization error `-99`. Windows `usbipd` cannot be queried through this
  sandbox because WSL-to-Windows interop fails with `UtilBindVsockAnyPort`.
  Therefore no fresh full-flash backup was taken and no firmware was flashed.
- Next: restore USB visibility to this WSL environment, verify the Cube and
  sole serial ownership, take/verify a fresh 8 MiB backup, flash only the app
  image at `0x20000`, confirm fresh idle feedback, then launch the USB Ground
  Station and resume supervised X +1200 RPM / 1.0 s attempts with a named
  countdown. Reconfirm operator readiness before each physical movement. Count
  only three consecutive complete and independently measured runs toward the
  goal.

### USB access recheck and continued idle observation — 2026-12-06 00:51 UTC

- Re-polled the running read-only TCP Ground Station capture. At 00:51:01 UTC
  it showed pack voltage 24.72 V, no battery warning/critical state, X/Y mode 0
  and fault 0 with measured speeds near zero. Z was invalid in that sample;
  the X-only test does not require Z feedback. This monitor has sent no motor
  commands; it is not the USB test Ground Station required by the active goal.
- Rechecked this WSL environment: `lsusb -d 303a:1001` still returns libusb
  error `-99`; `/dev/bus/usb` and `/dev/ttyACM*` are absent. The candidate image
  therefore remains unflashed and no fresh backup has been made. Waiting for
  the user to attach/re-expose the Cube to this WSL session, then continue with
  full backup, flash, USB telemetry verification and the supervised test.

## USB X command refresh fix flashed; first full 1 s run — 2026-12-06 01:51 UTC

- The user asked to remove the controller-mode check. Kept mode telemetry and
  stop confirmation: the active velocity run must report controller mode 10;
  a completed STOP must be confirmed by fresh mode 0 and near-zero measured
  RPM. The fix below addresses the demonstrated false rejection without
  bypassing these checks, stale feedback, controller faults, RPM bounds,
  battery interlock, watchdog, or STOP behavior.
- Three pre-fix physical attempts were safely aborted after a repeated
  `SET_WHEEL_RPM` was rejected as `NOT_ALLOWED_NOW / FEEDBACK_HEALTHY`. All
  three accepted STOP and later confirmed measured settling; none counts as a
  full-duration success.
- Source diagnosis: slot validation had used the timestamp of the most recent
  Cube-local velocity watchdog refresh as the minimum accepted feedback time.
  Since that refresh repeats every 50 ms, a healthy target refresh could be
  rejected until another CAN poll arrived. Rejection detail independently
  checked from timestamp zero and misleadingly said `FEEDBACK_HEALTHY`.
  Added a target-specific feedback check anchored to the beginning of the
  current host target; it still validates hardware source, freshness, mode,
  fault, speed and current. Added a runtime regression that models Cube-local
  refreshes during repeated host target requests. The existing bounded
  snapshot-lock wait remains. Host/native runtime and focused Python tests
  passed before the image was built.
- Candidate image:
  `chat_outputs/x-1200-snapshot-race-fix-build-2026-12-06/cube_adcs-target-feedback-2026-12-06.bin`,
  1,191,200 bytes, SHA-256
  `9b8c55eece882b9982c3ff7eed24b468db33b759d877dbe6c1799d8d934072a9`.
- Fresh pre-flash full-flash backup:
  `chat_outputs/x-1200-snapshot-race-fix-build-2026-12-06/preflash-full-after-attempt3-8MiB.bin`,
  exactly 8,388,608 bytes, SHA-256
  `c44ef0f76d449e8aa8d8057bbcbc592cbcc80ef89a18075b1bb12f33d910363e`.
  Its app region at `0x20000` byte-for-byte matched the previously installed
  candidate-3 image (`de73f070…0222915`).
- Flashed only the app at `0x20000`; NVS, bootloader and partition table were
  left untouched. esptool wrote 1,191,200 bytes and reported `Hash of data
  verified`; a separate `verify-flash` reported `Verification successful
  (digest matched)`. The command used ESP-IDF 6.1 Python/esptool 5.7.0 at
  460800 baud, ESP32-S3, DIO, 8 MB, 80 MHz, then hard reset.
- Reopened the visible, command-enabled Ground Station as sole serial owner.
  Capability response identified `device=CUBE`, `SET_WHEEL_RPM` and
  `STOP_WHEELS`, and software command range ±3,000 RPM. Fresh preflight passed:
  battery 24.636 V (average estimate 4.106 V/cell), no warning/critical lock;
  X speed 0.31 RPM, 0.222 s old, mode 0/fault 0; X diagnostic age 0.098 s.
- Attempt 4 displayed the named countdown `MOTOR CHECK — Wheel X, +1200 RPM,
  1.0 s — countdown 3/2/1`. It sent seven X-only +1,200 RPM target commands,
  all acknowledged accepted; Y and Z were not commanded. First target to STOP
  was 1.020 s. During the command window, independent hardware speed samples
  were: X −0.29 to +1,208.31 RPM (10 samples), Y −0.69 to +0.98 RPM (10),
  Z −0.89 to +7.78 RPM (10). X diagnostic telemetry reported velocity mode 10
  with fault 0 in eight samples during the active window. Ground Station sent
  STOP at the requested end; it later reported `STOP CONFIRMED from measured
  RPM after 2.22 s`, with fresh mode 0 and settled X speed. No safety abort or
  command rejection occurred.
- Operator confirmed seeing Wheel X move during attempt 4, with Y/Z still, and
  confirmed readiness to continue. This is the first run meeting the full
  one-second command and measured-stop criteria after the fix; it is success
  1 of 3 consecutive runs. It is not, by itself, completion of the reliability
  goal.
- Timestamped raw capture:
  `chat_outputs/x-1200-snapshot-race-fix-build-2026-12-06/x1200-1s-usb-attempt-4.jsonl`,
  SHA-256 `935ed327b418d110716acdebc09b78993cf4386db717e4e4a259ba4bdf31ff72`.
- Attempt 4 was followed by attempt 5 after fresh preflight and renewed
  operator readiness. Do not remove the mode-0 settled-stop requirement.

## X +1200 RPM reliability run 2 of 3 — 2026-12-06 01:55 UTC

- Reopened the visible command-enabled USB Ground Station with the same
  flashed candidate-4 image; the user reconfirmed X-only movement and readiness
  after attempt 4.
- Attempt 5 preflight passed with fresh hardware X speed (−0.21 RPM, 0.099 s
  old), mode 0/fault 0, diagnostics 0.082 s old, and pack voltage 24.612 V;
  battery warning and critical lock were false.
- The Ground Station showed the named X / +1,200 RPM / 1.0-second countdown.
  Six X-only target requests were sent and all six ACKs were accepted. Y/Z
  were not commanded. First target to STOP was 1.006 s.
- Independent measured RPM during the command interval: X −0.04 to
  +1,207.22 RPM (10 samples), Y −1.25 to +1.36 RPM (10 samples), Z −0.78 to
  +0.88 RPM (10 samples). Eight X diagnostic samples reported mode 10 during
  the active window; faults remained zero. STOP was sent at end of requested
  duration and the Ground Station confirmed measured settling with fresh mode
  0 after 2.29 s. No command rejection or safety abort occurred.
- Result: success 2 of 3 consecutive runs after the feedback timestamp fix.
  Waiting for the user's observation of physical wheel movement and renewed
  readiness before run 3.
- Timestamped raw capture:
  `chat_outputs/x-1200-snapshot-race-fix-build-2026-12-06/x1200-1s-usb-attempt-5.jsonl`,
  SHA-256 `196c9db79a05bce51684b2f019240f836634fac8af697e7f5672e3a58d489cc3`.

## X +1200 RPM attempt 6 aborted by host-lease edge — 2026-12-06 02:00 UTC

- The user reconfirmed readiness. The named countdown and live preflight passed:
  Cube capabilities advertised the USB `SET_WHEEL_RPM`/`STOP_WHEELS` path;
  battery 24.642 V with no warning/critical lock; X measured −0.54 RPM,
  0.207 s old, mode 0/fault 0, diagnostics 0.116 s old.
- The first three +1,200 RPM target requests were accepted. The next refresh,
  302.656 ms after the preceding Ground Station send, was rejected with
  `MOTOR_OPERATION_BUSY_OR_STOP_NOT_SETTLED`. The Ground Station immediately
  sent STOP. X reached 1,199.52 RPM in independent hardware telemetry while
  mode 10/fault 0; Y stayed within −1.15 to +1.37 RPM. Z had only five valid
  samples, all near zero; it was not commanded. STOP was confirmed from fresh
  measured feedback after 2.06 s, and the user confirmed X moved, is now
  stopped, and no other wheel moved.
- Source/timing diagnosis: Cube firmware's direct-RPM host lease is 300 ms.
  The observed 302.656 ms gap is beyond that lease. The Cube's `poll()` sets
  its internal stopping state when the lease expires; `set_wheel_rpm()` then
  rejects another SET while that stop is being confirmed. The Ground Station
  already intends a 50 ms refresh, but `_refresh_targets()` suppresses every
  refresh while any prior SET ACK is outstanding. One target ACK took about
  254 ms, so the client waited on ACK latency and nearly crossed the host
  lease. Telemetry was fresh and showed mode 10 at the rejection; this was not
  the earlier feedback timestamp problem. The exact lease-expiry timestamp is
  not exported by the current firmware telemetry, so this is a source-backed
  timing diagnosis rather than a directly logged internal lease flag.
- Run 6 is an aborted diagnostic run, not a one-second success. This failure
  breaks the consecutive-success streak; earlier successful runs remain valid
  evidence but cannot complete the three-consecutive-run criterion after the
  newly found host-refresh issue.
- Ground Station fix implemented locally: continue the 50 ms target refresh
  while earlier identical-target ACKs are pending; cap outstanding SET
  commands at four; if that cap stays full for 150 ms, send STOP before the
  Cube's 300 ms lease can expire. Any rejected in-flight target ACK still
  aborts the run. The Cube lease, controller watchdog, feedback checks, and
  stop confirmation are unchanged. Added regression tests for refresh during
  an outstanding ACK, the four-command cap, backlog-triggered STOP, and
  rejection of any pending target request. After adding delayed-rejection
  handling below, the focused motor-run suite passed 30/30; the broader
  Ground Station/control run passed 45 tests with 2 skipped.
- Next: after fresh operator readiness and Ground Station preflight, repeat
  the X-only +1,200 RPM / 1.0 s test on this same firmware with the updated
  Ground Station. Count three consecutive successful runs after this client
  fix; reflash is not required for this Python-only change.
- Timestamped raw capture:
  `chat_outputs/x-1200-snapshot-race-fix-build-2026-12-06/x1200-1s-usb-attempt-6.jsonl`,
  SHA-256 `6de387a7f98b7fdea4be49c1575f21e21d15bcd91a7864295b0b37ef3301880f`.

## X +1200 RPM attempt 7 with bounded heartbeat — 2026-12-06 02:10 UTC

- The updated command-enabled Ground Station passed fresh preflight: X speed
  −0.53 RPM (0.113 s old), mode 0/fault 0, diagnostics 0.078 s old, pack
  24.635 V, warning/critical false. The user confirmed readiness and later
  confirmed X moved alone and Y/Z did not move.
- The countdown named X, +1,200 RPM, 1.0 s. The Ground Station sent 14
  identical X target refreshes, all 14 ACKs accepted. The longest interval
  between sends was 169.9 ms, down from 302.7 ms in aborted attempt 6; the
  300 ms Cube lease was not crossed. Y/Z were not commanded.
- Independent measured RPM during the command interval: X +0.17 to
  +1,198.20 RPM (9 valid samples), Y −0.69 to +0.92 RPM (9), Z −1.40 to
  −0.42 RPM (7). X diagnostics reported mode 10/fault 0 in eight samples.
  STOP was sent after 1.004 s. The Ground Station logged three stale samples
  during coast-down and did not allow another run; fresh measured feedback
  later confirmed mode 0 and settled X speed after 2.16 s.
- Result: successful full-duration run 1 of 3 after the bounded-refresh fix.
  A later source-only adjustment ensures a delayed rejection for an already
  queued SET does not cancel measured STOP confirmation. It does not change
  the successful run path. Added regression coverage; focused suite passed
  30/30 and broader Ground Station/control suite passed 45 with 2 skipped.
- Timestamped raw capture:
  `chat_outputs/x-1200-snapshot-race-fix-build-2026-12-06/x1200-1s-usb-attempt-7.jsonl`,
  SHA-256 `9f1682f861ceb0f8b726c57466adce30b04321222cd20e009e89a1d9c125b0a4`.
- Next: after the user's renewed readiness confirmation, repeat the same
  target/duration as attempt 8 using the current Ground Station source. No
  firmware flash is needed for these Python-only client changes.

## X +1200 RPM attempt 8 with bounded heartbeat — 2026-12-06 02:15 UTC

- The updated command-enabled Ground Station passed fresh preflight: X speed
  +0.03 RPM (0.133 s old), mode 0/fault 0, diagnostics 0.118 s old, pack
  24.621 V, warning/critical false.
- The named countdown ran; 14 identical X target requests were sent and all
  were acknowledged accepted. The longest interval between SET sends was
  147.0 ms, below the 300 ms Cube host lease. Y/Z were not commanded.
- Independent speed samples during the active command: X +0.19 to
  +1,200.42 RPM (11 valid samples), Y −1.11 to +1.48 RPM (11), and Z −0.05
  to +0.26 RPM (3 valid samples). X controller diagnostics showed mode 10,
  fault 0 in five samples; no command rejection occurred. STOP was sent after
  1.003 s and fresh measured RPM confirmed settled mode 0 after 2.13 s.
- Operator confirmed X moved alone and was ready for attempt 9. This is success
  2 of 3 consecutive runs after the heartbeat change; the limited Z samples
  are recorded, but Z was uncommanded and the user confirmed no other wheel
  moved.
- Timestamped raw capture:
  `chat_outputs/x-1200-snapshot-race-fix-build-2026-12-06/x1200-1s-usb-attempt-8.jsonl`,
  SHA-256 `5efd85c957cc4145c00e09cfa5c72dfa27778abca61436c9d1b563f80ad8f54c`.

## X +1200 RPM attempt 9 with bounded heartbeat — 2026-12-06 02:17 UTC

- The updated command-enabled Ground Station passed fresh preflight: X speed
  −0.89 RPM (0.259 s old), mode 0/fault 0, diagnostics 0.242 s old, pack
  24.640 V, warning/critical false.
- The named countdown ran; 13 X-only +1,200 RPM target commands were all
  acknowledged accepted. Longest SET-send gap was 148.0 ms. No Y/Z target was
  issued.
- Independent speed samples during the active command: X +0.06 to
  +1,207.51 RPM (11 valid samples), Y −0.64 to +1.11 RPM (11), and Z −0.72
  to +0.46 RPM (11). X diagnostics reported mode 10/fault 0 in eight samples.
  STOP was sent after 1.003 s; fresh measured feedback confirmed settled mode
  0 after 2.10 s. No command rejection or safety abort occurred.
- Operator confirmed physical X movement and no other wheel moved. Runs 7, 8,
  and 9 are three consecutive successful one-second X tests after fixing the
  client refresh/ACK backlog. All use the same +1,200 RPM target and keep
  Y/Z uncommanded. The earlier attempts 1–3 and 6 remain recorded as safe
  failures; they are not counted as passes.
- Timestamped raw capture:
  `chat_outputs/x-1200-snapshot-race-fix-build-2026-12-06/x1200-1s-usb-attempt-9.jsonl`,
  SHA-256 `82820ffdfd8412a4d0b0ae17603239974df5e0e557590f501bf90a937590dcdb`.

## X-wheel verification goal completion audit — 2026-12-06

- Three consecutive full-duration runs now pass after the Ground Station
  heartbeat/ACK-backlog change: attempts 7, 8, and 9. Each used the ordinary
  writable Ground Station USB TMTC path, fresh passing X/battery preflight,
  the named 3–2–1 countdown, X only at +1,200 RPM for about 1.0 s, and STOP
  followed by fresh measured settling. The operator confirmed X moved alone
  after each run. There were no rejected commands in these three runs.
- Per-run measured X peaks were approximately 1,198.20, 1,200.42, and
  1,207.51 RPM. All are below the 3,000 RPM project test ceiling. X diagnostics
  reported velocity mode 10 with fault 0 during operation and mode 0 after
  settling. Y/Z received no nonzero target commands; measured values remained
  near zero where valid samples were received. Run 8 had only three valid Z
  speed samples, retained in its raw capture; this X-only goal did not use Z as
  a movement or preflight gate.
- STOP-to-settled confirmation times: 2.16 s, 2.13 s, and 2.10 s. Attempt 7
  reported three transient stale telemetry updates while coasting, withheld
  permission for another run, and then confirmed settled from fresh mode-0
  near-zero speed. This was captured rather than interpolated.
- The Ground Station stores targets only from accepted SET/STOP ACKs in
  `target_history`; valid hardware `MOTOR_SPEEDS` updates enter a separate
  `measured_history`. The motor UI renders both as labeled, distinct series.
  Raw captures preserve the target TX/ACK and independent measured telemetry
  used in these trials. No screenshot of the live plotting canvas was saved.
  The operator confirmed that both target and measured traces were visible in
  the Control tab during runs 7–9.
- Verification after the final Ground Station code changes:
  `.venv/bin/python -m unittest Tests.test_wheel_rpm_heartbeat
  Tests.test_timed_motor_run` — 30 tests passed; and
  `PYTHONPATH=Tests:. .venv/bin/python -m unittest Tests.test_control_commands`
  — 45 tests passed, 2 skipped. `git diff --check` passed; Git emitted only a
  CRLF-to-LF warning for the existing `Cube_Firmware/dependencies.lock`.
- The flashed Cube image remains
  `9b8c55eece882b9982c3ff7eed24b468db33b759d877dbe6c1799d8d934072a9` at
  application offset `0x20000`; it was verified by esptool. The pre-flash
  full-flash backup remains 8,388,608 bytes with SHA-256
  `c44ef0f76d449e8aa8d8057bbcbc592cbcc80ef89a18075b1bb12f33d910363e`.
  No firmware/NVS changes were made for the later Ground Station-only fixes.
- Known scope limit: these tests validate the +1,200 RPM X path and measured
  stop, not the unverified factory/controller speed clamp, guessed current or
  torque values as motor ratings, Y/Z powered operation, or attitude
  stabilization. Those remain separate work.

## Readiness capture for requested nine axis checks — 2026-12-06

- The operator requested camera display repair and preparation for three
  checks per physical axis. No motor command or output-setting change was made.
- Windows had disconnected from `Cube-ADCS-XCheck`; reconnecting to its saved
  profile restored the `192.168.4.1:5000` route (150 Mb/s reported Wi-Fi link,
  99% signal). USB was visible in WSL as `303a:1001` at `/dev/ttyACM0`.
- A 60.185 s normal Ground Station read-only Wi-Fi capture received 4,648
  messages with no sequence gaps, out-of-order events, missing frame IDs, or
  incomplete camera frames. It assembled 236 complete camera frames (3.941
  fps); mean JPEG size was 2,990.4 bytes; mean/p95 chunk transfer was
  58.519/109.372 ms. The raw capture is
  `chat_outputs/telemetry-pre-motor-check-readiness-wifi-reconnected-2026-12-06.jsonl`,
  SHA-256 `cb0d009cc6a18098eca4c499c7df4a3047afef175582b187501ee192314ce25c`.
- Current per-axis feedback: X 580/580 accepted poll replies and 589/589
  valid speed samples; Y 580/580 and 589/589; Z 475/532 accepted replies
  (53 timeouts, 4 decode errors) and 588/589 valid speed samples. X/Y p95
  sample ages were 58.542/70.912 ms; Z p95 was 257.913 ms and maximum was
  468.902 ms, close to the 500 ms freshness limit. All CAN buses reported zero
  driver receive errors and zero overflows; Z had 46 drained and 6 unmatched
  frames. This is adequate evidence to prepare axis-by-axis tests under the
  operator's previously accepted Z tolerance, but Z remains less reliable and
  must be rechecked immediately before any Z movement.
- All three controller diagnostics were valid with mode 0 and fault 0. Battery
  samples were 25.219–25.277 V pack (4.203–4.213 V six-cell average estimate),
  with warning false but `critical_shutdown=true` in every captured record.
  The buzzer diagnostics show one SOS request and nine completed pulses. The
  critical state is latched, so its flag does not mean the current 25.2 V
  reading is below the 21.0 V threshold. The firmware does not publish the
  earlier voltage/sample that set the latch. Ground Station therefore locks
  motor controls; do not clear or bypass this lock to start the tests.
- The active firmware advertises RPM commands up to ±3,000 RPM, but its local
  built profile has `commandable_wheel_mask=0x01`: X is commandable, Y and Z
  explicitly reject output. A tri-axis firmware image is required before all
  nine requested checks can run. This profile must not be mistaken for a
  three-axis command-enabled build. The current telemetry task kept the
  X-only profile and made no Y/Z output change.
- Camera chunks were arriving and assembling, but WSL system Python lacked
  Pillow, so the Tk camera view could not decode/draw JPEGs. Installed Pillow
  13.0.0 into ignored `.camera-deps/wsl-venv`, leaving `.venv` and system
  packages unchanged. A live frame decoded successfully in the Ground Station.
  The latched critical-battery modal then blocked further UI processing until
  acknowledged; the image may be behind that popup. WSL launch instructions
  are in `Ground_Station/ground_station/README.md`. The restricted agent
  environment could not inspect the WSL host process namespace, and relaunch
  failed because Tk could not connect to display `:0`. The automatic-review
  check rejected launching it with motor controls enabled during this
  verification.
- Short decoder evidence is
  `chat_outputs/camera-image-decode-verify-2026-12-06.jsonl`, SHA-256
  `612fb6814da19ed8d5220734b428537463c3a9d3702c8ce39ce470541c06ce1e`. It
  decoded one complete frame before the critical modal blocked the 15 s UI
  session; no conclusion about scene brightness was made.
- Before movement, resolve the latched battery condition through the normal
  battery/recovery procedure, confirm the required command-enabled three-axis
  image and its stop/freshness behavior, then confirm operator presence and
  wheel clearance. A reasonable nine-run comparison is 0.5 s, 1.0 s, and 2.0
  s per axis at the prior +1,200 RPM X-test target, one wheel at a time; the
  exact target/direction/durations remain pending operator confirmation.

## Critical-battery latch source review — 2026-12-06

- Source review found the firmware latches critical state on a single accepted
  battery sample at or below 21.0 V pack. The current telemetry omits the
  sample that first set the latch, so the 25.2 V readings cannot identify its
  cause.
- The battery input profile allows `pin_min_mV = 0`, and the ADC conversion
  accepts an exact zero pin reading as a valid 0 V pack sample. Thus, a valid
  zero reading during startup, battery disconnect, or ADC transient is a
  plausible cause of a critical latch, but the available capture does not prove
  that this happened.
- `LowBatteryCritical` is a RAM-only latch in the inspected source; no explicit
  recovery/reset command or recorded trigger voltage/time was found. Do not
  infer that the present image persisted the latch across reboot. No reset,
  firmware change, or motor command was made during this review.
- Recommended correction work: add trigger-time/raw/filtered voltage and sample
  validity to diagnostics, reject known disconnected/zero-input readings as
  invalid, and define an explicit recovery policy that requires stable valid
  pack voltage above a documented recovery threshold while outputs remain
  inhibited. Validate this with unit tests and a motor-disabled image before
  considering any command-capable firmware. This correction was not applied in
  the telemetry-latency goal.

## Ground Station warning recheck procedure — 2026-12-06

- Operator requests that the Ground Station be restarted whenever battery
  warning behavior is rechecked, to clear its prior display/session state.
- Enforce one-instance operation: verify the current Ground Station process has
  exited before launching its replacement. Never launch a second instance to
  refresh or inspect the warning.
- Restarting the Ground Station resets only its local UI/session state. It does
  not clear or re-arm the Cube's critical battery latch. A fresh critical flag
  must be shown as critical again; the host restart must never be treated as a
  way to restore motor control.
- At this check, the agent shell could not inspect the WSL host's process
  namespace and could not open display `:0` (`xwininfo` returned “unable to
  open display”). The actual live Ground Station count is therefore unknown.
  No replacement window was launched, so this check did not create a duplicate
  Ground Station instance.

## Battery alert corrections and X-only candidate build — 2026-12-06

- Confirmed from the saved 60.185 s Wi-Fi capture that the visible alert was
  triggered by `critical_shutdown=true`, while `low_warning=false` and the pack
  measured about 25.22–25.27 V. The buzzer diagnostics show one completed SOS
  request (nine elements); this is consistent with the normal warning having
  asserted earlier and then cleared while the critical latch remained set.
  The capture starts after the critical transition, so the exact triggering
  sample is unavailable. The earlier 7.5255 V USB-only sample is a plausible
  trigger only if it occurred in the same Cube boot; this is not proven.
- Source correction: a zero ADC pin reading at the configured zero minimum is
  now rejected (`BelowRange`) instead of being accepted as a real 0 V pack.
  Warning assertion/recovery dwell now restarts after invalid, nonmonotonic, or
  more-than-250 ms-spaced samples. Active warning state is retained through
  invalid samples; the Cube still owns the one-second assertion and three-
  second recovery qualification.
- Ground Station correction: battery records are rejected if stale in the UI
  queue, stale when published by the Cube, duplicated, or out of order. Normal
  warning and critical-latch popups are now distinct, modeless windows; the
  critical text states that acknowledging the display does not clear the Cube
  latch. Freshness, warning/critical distinction, and popup behavior are
  covered by the battery Python tests.
- Corrected a misleading source comment: critical latch state is RAM-only and
  clears when the firmware process restarts. A persistent inhibit and explicit
  safe re-arm policy remain unresolved; do not treat a restart as proven safe
  re-arm. The test image has not been flashed.
- Verification: `ctest --test-dir .build/host --output-on-failure` passed
  82/82; `python -m unittest discover -s Tests -q` passed 519 tests with 88
  skipped; `git diff --check` passed.
- Built a separate ESP-IDF 6.1.1 X-only candidate using
  `chat_outputs/usb-x-code-check-2026-12-05/board_profile.hpp` and a copied
  build-local sdkconfig. It enables Wi-Fi AP and wheel RPM control only for X
  (`commandable_wheel_mask=0x01`), keeps Y/Z output disabled, and uses the
  3,000 RPM firmware ceiling. Artifact:
  `chat_outputs/battery-warning-x-check-build-2026-12-06/cube_adcs.bin`,
  1,198,048 bytes, SHA-256
  `18e118ee2848230862aafc7abb98b8368ad683473e24175093e2feca525bfed8`.
  This is a build result only, not a flash or runtime verification.
- Current check: the agent sandbox cannot access `/dev/ttyACM*`, the WSL host's
  process namespace, or desktop display `:0`. The Ground Station instance count
  is unknown; no new instance was launched. No fresh
  full-flash backup has been taken for this candidate; therefore no flash or
  physical motor test was performed. Before an X run, restore display access,
  open one read-only Wi-Fi Ground Station instance, verify fresh safe battery
  telemetry and X feedback, resolve/re-arm the Cube critical latch using an
  explicit safe procedure, and take a fresh verified full-flash backup before
  flashing the candidate.

## Read-only warning recheck with single Ground Station — 2026-12-06

- Using host-device access, verified `303a:1001` at `/dev/ttyACM0`. Before
  opening the UI, the host process check found no existing Ground Station
  process and no TCP connection to `192.168.4.1:5000`. Started exactly one
  Ground Station with `--transport tcp --host 192.168.4.1 --port 5000
  --auto-connect --read-only` (PID 373341 at verification). It connected from
  `192.168.4.2` to `192.168.4.1:5000`; subsequent process check still showed
  exactly one Ground Station process. Runtime stayed read-only; no command was
  sent.
- The visible popup title is “Critical battery - outputs inhibited”. Captured
  the popup window at
  `chat_outputs/battery-warning-check-2026-12-06/critical-popup.png`, SHA-256
  `5bdb7f3c15e5f03e45788f131d86d30111cc0e423f7c0b2e6e4bebb45e8b3006`. It
  reports a live pack reading of 25.11 V against the 21.0 V critical threshold,
  says the Cube remains awake and commands are inhibited, and says acknowledging
  only closes the message. This visually confirms the UI is distinguishing a
  latched critical state from the ordinary 22.8 V warning.
- A direct screenshot of the main Ground Station window failed with X11
  `BadMatch`; the alert window itself was captured and visually inspected.
  This is a genuine Cube-reported critical latch at a currently healthy pack
  voltage, not evidence that the present low-warning flag is active. The saved
  data still lacks the original trigger sample. Do not dismiss this latch as a
  normal warning and do not send motor commands.
- The user requests a Ground Station restart for each warning recheck. This
  check began with zero existing instances, launched one, and leaves it as the
  sole read-only instance. Before any later recheck, stop this process and
  confirm it exited before opening its replacement.

## Critical battery recovery policy update — 2026-12-06

- Compared source in the previous local snapshot `7aea136` (`Snapshot_2.12.26`)
  with the current source. The previous firmware had one low-battery warning
  state at 21.0 V pack (3.5 V/cell average), a one-second assert and a 21.6 V
  clear threshold after three seconds. It requested the buzzer only; it had no
  critical-shutdown telemetry field and no motor lock. The current branch
  separates a higher 22.8 V warning from the 21.0 V critical stop/inhibit.
- The permanent session lock is therefore not behavior inherited from that
  snapshot: it was introduced by the later critical latch. User clarified that
  the warning should remain, while motors must be available above 21 V and a
  transient/initial mismatch must not lock Ground Station or Cube controls for
  the rest of the session.
- Implemented the agreed recovery behavior in source: a valid sample at or
  below 21.0 V requests STOP and inhibits outputs; the critical flag clears
  after one continuous second of accepted samples above 21.0 V. Invalid
  samples, out-of-order data, or sample gaps over 250 ms restart the recovery
  dwell. The motor-check runtime releases only its battery-created inhibit
  after STOP feedback has confirmed idle; unrelated motor/feedback faults stay
  latched. The pulse and stabilization runtimes also clear battery-only state
  after their STOP/inactive conditions are satisfied. Warning at 22.8 V and
  its SOS path remain independent; warning alone does not block motion. No deep
  sleep was added.
- Updated Ground Station critical-alert/footer language to explain temporary
  inhibit and safe recovery. Its existing initial fail-closed behavior remains:
  it waits for fresh valid battery telemetry, then permits motion when pack is
  above 21 V and `critical_shutdown=false`, regardless of `low_warning`.
- Added firmware tests for threshold boundaries, one-second recovery, invalid
  sample and long-gap reset, and command re-admission only after STOP feedback
  dwell. Added a Ground Station regression test that warning at 22.5 V does
  not lock wheel commands.
- Validation is underway. No flash, live Cube reset, battery manipulation, or
  motor command has been performed for this change. Before the next physical
  warning check, relaunch the Ground Station only after verifying the previous
  instance exited; never keep two instances open.

## Critical battery recovery flashed and post-flash probe — 2026-12-06

- The old snapshot is not exactly equivalent to today's policy: at
  `7aea136`, the single warning asserted at 21.0 V and requested the buzzer but
  did not stop motors. Current policy retains the higher 22.8 V warning and a
  separate 21.0 V critical stop. The requested behavior is now explicit:
  warning alone never locks motion; a critical stop clears only after a full
  second of fresh samples above 21 V and a confirmed stop.
- Host validation after the recovery change: native CTest passed 82/82;
  `.venv/bin/python -m unittest Tests.test_battery_warning` passed 10/10; the
  full Python suite passed 520 tests with 88 skipped. The added runtime case
  also verifies that a stop-confirmation timeout does not re-arm outputs; the
  focused `adcs_motor_check_runtime_test` passed after that addition. Firmware candidate built with
  ESP-IDF 6.1.1 at
  `chat_outputs/battery-recovery-build-2026-12-06/build/cube_adcs.bin`;
  size 1,198,512 bytes; SHA-256
  `95a0c41227baf29fb618d38f51c641195cf91cb2bf1f3e608022484cf91949a3`.
  Profile is X-only (`commandable_wheel_mask=0x01`), with the established
  ±3,000 RPM command range. No Y/Z output was enabled by this image.
- Fresh pre-flash readback saved at
  `chat_outputs/battery-recovery-build-2026-12-06/cube-full-flash-preflash.bin`,
  exactly 8,388,608 bytes (8 MiB), SHA-256
  `bb59cd691ec931fd059f2d5d7db7c7f3d13255751fd2c24906f187bbdee9bd5a`.
  The ESP32-S3 flash ID confirmed 8 MiB. Only the application image at
  `0x20000` was written; NVS, OTA metadata, and other partitions were not
  erased or written. Esptool verified the programmed image bytes and reset the
  Cube.
- After flashing, the project `tools/usb_tmtc_probe.py` was run read-only from
  the existing `.venv` (the separate camera venv lacks pyserial). Its output is
  `chat_outputs/battery-recovery-build-2026-12-06/usb-postflash-probe.txt`.
  The first attempt from `.camera-deps/wsl-venv` failed at import because that
  camera-only environment has no `pyserial`; neither environment was changed.
  It received 129 `BATTERY_DATA`, 130 `MOTOR_SPEEDS`, 130
  `MOTOR_DIAGNOSTICS`, 313 camera chunks, and fresh IMU/MAG frames. Battery
  sample: 25.1338 V pack (4.1890 V/cell average estimate), `low_warning=false`,
  `critical_shutdown=false`; buzzer request count 0. All three motors reported
  valid speed samples (130/130 each), mode 0 and fault 0; measured speeds were
  near zero. These observations show that this boot has no critical inhibit
  and that the X RPM command is advertised. No motor command was sent.
- The one Ground Station instance was restarted after flashing as requested,
  read-only over TCP/Wi-Fi. At verification it was the only GS process (PID
  383061), but its TCP SYN remained pending because WSL routed
  `192.168.4.1` through Ethernet (`192.168.1.1`) from source `192.168.1.234`.
  The image configures the `Cube-ADCS-XCheck` AP; Windows Wi-Fi must reconnect
  to that SSID before the UI camera and telemetry can be verified. Keep this
  sole GS instance; do not launch a second one. The USB probe verified
  telemetry/camera chunks independently but does not prove that the rendered
  Ground Station camera image is visible.
- Current state: source tests pass; firmware is flashed and post-flash
  read-only telemetry confirms a safe 25.13 V pack, no warning/inhibit, and active X capability.
  No physical motor run has been made on this newly flashed image. Next, restore
  the Windows Wi-Fi route to `Cube-ADCS-XCheck`, verify the existing GS connects
  and shows fresh camera/battery/motor readings, then obtain a fresh operator
  readiness confirmation and countdown before the X duration checks.

## Fresh Ground Station battery-warning recheck — 2026-12-06

- Followed the operator's instruction to restart the Ground Station for this
  warning recheck. Confirmed the previous sole instance had exited before
  launching one command-capable instance. It connected over Wi-Fi to the
  Cube's `Cube-ADCS-XCheck` AP at `192.168.4.1:5000`; WSL route was
  `192.168.4.1 dev eth2 src 192.168.4.2`, and a TCP connection succeeded.
  No USB runtime session was opened and no motor command was sent.
- The Overview screenshot confirms `CONNECTED`, live attitude and a rendered
  live camera image. Measured motor speeds were X +0.4 RPM, Y -0.0 RPM, Z
  -0.5 RPM, with sample ages 0.1–0.2 s, mode 0 and fault 0. Screenshot:
  `chat_outputs/battery-recovery-build-2026-12-06/ground-station-warning-recheck.png`
  (SHA-256 `eaf6cdb6a6b4f0ebe2c2d7ec68b68cedc32af629109b1b6e0734a4040ea5daf3`).
- Cube Diagnostics showed 25.028 V filtered / 25.049 V raw, 4.171 V average
  per cell, and the 22.8 V warning threshold. No warning popup was visible;
  this is expected because the current pack is above 22.8 V. This is a healthy
  live-state check, not a physical low-voltage warning test. The telemetry does
  not justify discharging the battery to exercise the warning.
- Motor feedback remained live: X -0.3 RPM, Y -0.6 RPM, Z approximately 0 RPM;
  RPM ages were 0.12/0.09/0.31 s, all below the 0.5 s freshness bound. CAN
  diagnostics were X 7,834/7,836 replies (1 timeout, 1 error), Y 7,837/7,837
  (no timeout/error), and Z 7,673/7,764 (77 timeouts, 13 errors). These Z gaps
  remain recorded; they do not prevent this X-only check, but no Y/Z actuation
  is enabled in the flashed profile.
- Diagnostics screenshot:
  `chat_outputs/battery-recovery-build-2026-12-06/ground-station-warning-diagnostics-recheck.png`
  (SHA-256 `d8569f55c765486a94accd171f74aa60bb2e4dea2f82bd1b97be06ce48fc4349`).
- Rechecked regression coverage after this live capture: the battery-specific
  Python suite passed 10/10; the native host CTest suite passed 82/82; and
  `git diff --check` passed. The full Python suite had previously passed
  520 tests with 88 skipped after the recovery changes.
- Policy comparison remains: snapshot `7aea136` used one warning at 21.0 V,
  qualified for 1 s and cleared above 21.6 V after 3 s; it did not inhibit
  motors. Current policy keeps the requested 22.8 V warning and a distinct
  21.0 V critical stop. The warning alone never disables motors. A critical
  stop is temporary: after accepted voltage remains above 21.0 V for 1 s, the
  Cube waits for confirmed stop/idle before clearing only the battery-created
  inhibit. The Ground Station unlocks on fresh valid safe telemetry and does
  not retain an initial battery mismatch for the entire session. Unrelated
  motor faults remain latched.
- The current pack is above both thresholds, `low_warning=false` and
  `critical_shutdown=false` in the post-flash probe; the X command capability
  is advertised. This establishes that the battery state is not blocking
  commands now, but does not itself constitute an X movement test. Before the
  first run, re-confirm operator presence and readiness, then use the required
  named countdown. Never infer a physical warning test from this normal-voltage
  observation.

## X RPM startup-refresh rejection fix — 2026-12-06

- The operator reported `ACK ref_seq=35 (SET_WHEEL_RPM) accepted=False`,
  followed by `COMMAND_REJECTED: NOT_ALLOWED_NOW -
  X_FEEDBACK_NOT_NEWER_THAN_COMMAND`. This is a startup timing race: the
  Ground Station refresh interval is 50 ms while the motor feedback poll is
  100 ms. A same-target keepalive can therefore arrive after the initial RPM
  command but before the first newer measured-speed sample. The pre-existing
  guard correctly rejected a *new* target without fresh feedback, but also
  rejected this unchanged keepalive; the Ground Station then aborted the
  timed run.
- Updated `Cube_Firmware/components/adcs_runtime/src/features/motor_check/`
  `motor_check_runtime.cpp` so that, only during the bounded startup grace and
  only for the precise `X_FEEDBACK_NOT_NEWER_THAN_COMMAND` reason, an active
  X command may be refreshed with exactly the same target. A changed target,
  stale feedback, fault or other rejected state remains rejected. Added a
  deterministic runtime regression covering accepted same-target refresh,
  rejected target change before fresh feedback, and normal behavior once fresh
  feedback arrives.
- Validation: focused `control.motor_check_runtime` passed; the complete
  native CTest suite passed 82/82. The latest ESP-IDF 6.1 image is
  `chat_outputs/battery-recovery-build-2026-12-06/build/cube_adcs.bin`,
  1,199,024 bytes, SHA-256
  `150b7f9493382506f2bbe473889b22b3739ebac676b646b9ab792892d918b2cd`.
  The selected profile is unchanged and remains X-only, with an advertised
  RPM range of ±3,000.
- Before flashing, a fresh full 8 MiB readback was saved as
  `chat_outputs/battery-recovery-build-2026-12-06/`
  `cube-full-flash-before-startup-refresh-fix.bin`, SHA-256
  `31c5f3a2fe1a8b5231d19a48a5eb6fca530a22da7f77b705c9f0bbeeba28e629`.
  The app alone was written at `0x20000`; esptool verified the programmed
  image hash. NVS, partition table and OTA metadata were not erased or written.
- Read-only post-flash USB probe:
  `chat_outputs/battery-recovery-build-2026-12-06/`
  `usb-post-startup-refresh-fix-probe.txt`, SHA-256
  `fd5b967ef964327f1bfafea4b983c58390c4b8e17f80679a7a9dd1153c24973a`.
  It received 130 battery records, 130 speed records and 130 diagnostics
  records, plus IMU, MAG and camera chunks. The latest pack sample was
  24.905 V, `low_warning=false`, `critical_shutdown=false`; X/Y/Z feedback
  was valid with mode 0, fault 0 and zero controller timeouts in the capture.
  Capability now reports `link_loss_action: STOP`. No movement command was
  sent during this probe.
- After the operator's reported rejection, desktop inspection found that the
  existing Ground Station was still running but had been switched to USB
  Serial TMTC; its Event Log showed malformed USB records. I replaced that
  single instance with one Wi-Fi/TCP instance at `192.168.4.1:5000`. Verified
  one `CUBE ADCS | GROUND STATION` window, one Ground Station process (PID
  387477), and an established TCP socket `192.168.4.2:46978` to
  `192.168.4.1:5000`. No second Ground Station remains open.
- A prior saved Control screenshot is not suitable as a run record: its X
  entry displayed `1200300`, showing an incorrect field edit. The current
  Ground Station was relaunched fresh, so no target was entered and no target
  or movement command has been sent on the refreshed session. Desktop capture
  through XGetImage is unavailable in this WSL environment, so current live
  plots/camera rendering have not been independently screenshot-verified.
- Current gate: firmware fix is built, flashed and read-only verified; Wi-Fi
  Ground Station has a live TCP connection. Before any X run, set the X target
  to +1,200 RPM in the current window, verify fresh telemetry and all preflight
  conditions, confirm the operator is beside the Cube with the wheel clear and
  ready, then show the named countdown. No X movement has yet been attempted
  on this fixed image.
- Continued verification at 12:56 UTC: the same sole Wi-Fi/TCP Ground Station
  process (PID 387477) remained alive with an ESTABLISHED connection to
  `192.168.4.1:5000`; the X server lists exactly one Ground Station window.
  No command was transmitted. Awaiting current operator readiness before the
  first movement.

## Checkpoint and battery-warning source audit — 2026-12-06

- Revalidated preservation: current branch `feature/battery-warning-axis-motor-ui`
  is separate from the kept checkpoint. Commit `cddad30fb5faa51aee6e0239adafedd7c80016a8`,
  branch `snapshot-6.12.26`, and tag `Snapshot_6.12.26` are present. The
  sibling bundle `../Snapshot_6.12.26.bundle` passes `git bundle verify` and
  contains the complete tagged history. The current 8 MiB backup and latest
  app image hashes are recorded in the X startup-refresh section above.
- Re-traced the active battery warning path. The Cube evaluates accepted
  voltage samples using Cube monotonic timestamps. It asserts the 22.8 V
  warning after one continuous second at or below threshold, requests one SOS
  on that transition, and clears only after the configured recovery hysteresis.
  The SOS is a one-shot alert; it can finish while `low_warning` remains true.
- The Ground Station validates warning flags/thresholds, then rejects a
  battery record if it is older than 500 ms at receive, older than 500 ms when
  published, duplicate, or out of order. It opens the warning popup only on a
  fresh `low_warning` false-to-true transition. It does not add another one
  second delay; its text states that Cube qualification already completed.
  Critical shutdown is a separate alert/command lock, and the 22.8 V warning
  alone does not inhibit motors. Regression cases cover debounce, invalid and
  stale samples, duplicate/out-of-order frames, popup de-duplication, warning
  without motion lock, and critical recovery.
- The prior report of `critical_shutdown=true` while pack telemetry showed
  approximately 25.2 V cannot be attributed to a specific trigger from current
  records: `LowBatteryCritical` keeps the latch and recovery timer but does not
  retain the voltage/timestamp that first asserted it. Current recovery is
  explicit: fresh accepted samples must remain above 21.0 V for one second,
  after which the runtime waits for configured output STOP confirmation before
  clearing the battery-created inhibit. The historical trigger remains
  unverified; adding trigger-sample diagnostics would require a separately
  versioned telemetry extension.
- Independent preservation audit found the existing raw evidence files
  `chat_outputs/ground_station_x_ramp_live_2026-12-05.jsonl` (SHA-256
  `0b122c1493219e8a904c126819dd64a806499051c9c26c5e04289e528045ecf1`) and
  `chat_outputs/ground_station_motor_readonly_capture_2026-12-05_0303.jsonl`
  (SHA-256 `d78b0a95dd340ef38a7d2fd562621fd6a79ebbba423e650dea7d808ba779e584`)
  remain in place. These are earlier captures, not evidence of the not-yet-run
  X checks on the latest flashed image. `git diff --check` passes after this
  record update.
- Re-ran focused checks during continuation: native CTest
  `control.motor_check_runtime` passed 1/1 from `.build/host`, and
  `.venv/bin/python -m unittest Tests.test_battery_warning` passed 10/10.
  (`.build` itself is only a parent directory; CTest tests are registered in
  `.build/host`.)

## Control-tab static audit while X readiness is pending — 2026-12-06

- Source review of `Ground_Station/ground_station/ui/features/wheel_rpm_control.py`
  and the Control tab confirms: nonzero `SET RPM` is intentionally refused;
  timed `RUN 0.5s`, `RUN 1s`, and `RUN 2s` invoke the supervised timed runner;
  STOP sends `STOP_WHEELS` (or aborts a live timed run); feedback stale-window
  edits are offered only when the Cube advertises both commands and outputs
  are idle. The X ramp is a separate supervised sequence capped by the device
  range. All three are guarded by live battery, speed, diagnostics, mode/fault,
  and stop-settling checks. Regression suites for the runner, refresh heartbeat,
  command gates and Control definitions passed 51/51.
- Static audit found a capability/UI gap that must be resolved before Y/Z
  testing: the flashed local board profile has `commandable_wheel_mask=0x01`
  (X only), but current `CAPABILITIES.limits.wheel_rpm` advertises only the
  shared numeric range, not a per-wheel mask. Consequently the Ground Station
  currently has no evidence with which to disable Y/Z timed buttons. The Cube
  rejects any unconfigured axis at its output gate, so this does not authorize
  Y/Z motion; nevertheless the UI may misleadingly present those buttons as
  available. Before the later Y/Z phase, extend the capability contract and UI
  so only advertised wheels are enabled, add regression coverage, then build,
  back up and flash that updated profile as needed. Do not expand the current
  X-only profile before the operator accepts the X results.
- The post-flash read-only capability probe lists direct wheel RPM and timeout
  commands, PID preset read/save/activate/delete and sensor calibration; it does
  not list `SET_CONTROL_GAINS`, `STABILIZATION_COMMAND`, `MOTOR_CHECK_START`,
  or `MOTOR_PULSE_START`. Therefore device gain application, physical
  stabilization, the legacy three-slot one-second check, and one-shot pulse
  remain unavailable on this flashed image; local PID sliders/presets and the
  virtual calibration preview are not proof those hardware features execute.
  The X direct-RPM timed check is the available physical command path.

## Per-axis Ground Station capability gating and current visual check — 2026-12-06

- The current `CAPABILITIES` packet advertises direct RPM but omits which
  wheels the active board profile permits. The selected firmware profile is
  X-only. The Ground Station now treats a legacy Cube packet without an axis
  list as X-only; an optional ICD 0.8 `wheel_indices` list supports future
  explicit per-axis firmware capability. The RPM panel disables Y/Z SET and
  timed buttons when those axes are not advertised, and `_timed_command`
  independently refuses an unsupported wheel index. This is a Ground Station
  and ICD client-side change; Cube output mapping/profile was not changed and
  no additional firmware flash was made.
- Validation after the change: 81 focused tests across capability parsing,
  protocol validation, wheel RPM gating/heartbeat, timed motor checks, and
  command gates passed. `git diff --check` passed.
- Restarted the single Ground Station from the updated source. Verified one
  process (PID 389390) and one ESTABLISHED Wi-Fi/TCP socket to
  `192.168.4.1:5000`. The Overview screenshot visibly shows a rendered live
  camera image, live attitude/IMU, and measured RPM for X/Y/Z; all show fresh
  sample ages around 0.1 s, mode 0, fault 0. Screenshot
  `chat_outputs/battery-recovery-build-2026-12-06/`
  `ground-station-after-axis-ui-fix.png`, SHA-256
  `be40c7e8e5d015cdf063be92d32f611dec1c7b45615f15e39355edce17d51e27`.
- The Control screenshot verifies X RPM remains enabled and Y/Z controls are
  disabled. X's numeric field was set to 1,200 RPM only; no Enter, SET, or RUN
  action was sent. Measured values remained near zero and live. Screenshot
  `ground-station-after-axis-ui-fix-control.png`, SHA-256
  `0473142268ec60d990742fc52da2f368241bc2d351200db3ddd878fac5e2d001`;
  the final view with X field 1,200 is
  `ground-station-control-x1200-entry.png`, SHA-256
  `49a5a93d9fe0dd6701ea4510a2d1581b2cd4d03841330d98bc8eb96d28d88995`.
- A request to select Cube Diagnostics for a screenshot was rejected by the
  automatic safety review because the proposed new screen coordinate had not
  been verified and a misclick could reach a motor control. No click was made.
  Diagnostics screenshot remains pending; do not retry an uncertain coordinate.
- Current state: firmware fix remains flashed and read-only verified; current
  Wi-Fi Ground Station is command-capable and connected, X target text is set
  to +1,200 RPM, Y/Z actuation controls are visibly locked, and no movement
  command has been sent. Await current operator readiness before the first
  X 0.5 s run.

## Continuation revalidation — 2026-12-06

- Re-read the active goal objective and revalidated this workspace before
  continuing. The branch remains `feature/battery-warning-axis-motor-ui` at
  `7c17d3e`; the pre-existing source edits and untracked paths were preserved.
- The current agent sandbox cannot access the Cube directly: `lsusb -d
  303a:1001` fails with `unable to initialize libusb: -99`, `/dev/ttyACM*` is
  absent, network route inspection is denied by the sandbox, and no Ground
  Station process or Cube TCP socket is visible here. This does not establish
  whether Windows still shows the device as attached; it means this process
  cannot verify the live hardware now. No runtime command was sent.
- Re-ran the complete native suite: `ctest --test-dir .build/host
  --output-on-failure` passed 82/82. Re-ran Python unittest discovery with the
  preserved `.venv`: 524 tests passed, 88 skipped. The focused set also passed
  65/65. These are software checks, not physical motor or battery-warning
  verification.
- The first X 0.5 s / 1 s / 2 s sequence on the currently prepared X-only
  image remains unrun. Before movement, restore access to the Cube Wi-Fi and
  Ground Station in the active runtime, then verify fresh telemetry and
  request/confirm the per-run operator readiness and countdown required by
  the goal. Do not infer the earlier recorded Wi-Fi session is still alive.
- Diagnostics screenshot/full UI audit and the later Y/Z phases remain
  pending. The existing X-only mask and Y/Z UI locks remain in place.
- Continued the source-level UI inventory across Overview, Control, Command
  Console, Telemetry, Cube Diagnostics, and Event Log. The X RPM timed controls
  are command-bound and capability-gated; the all-three sequential check and
  one-shot pulse panels remain disabled/unavailable unless the Cube advertises
  their respective reviewed command contracts. PID-to-device actions are
  capability-gated; local sliders/presets are not device actuation. The
  diagnostics trace exports, telemetry clear, status queries, and connection
  actions have explicit handlers. The main stop action is separately bound to
  the application stop path. This is a source inventory only; live button
  behavior and the final visual audit are not claimed complete without an
  accessible Ground Station window and Cube connection.

## Supervised X checks — 2026-12-06

- Confirmed this WSL environment could access the USB identity and Cube Wi-Fi
  when the read-only commands ran outside the restricted sandbox. `lsusb`
  identified `303a:1001`; the Cube TCP endpoint was `192.168.4.1:5000` from
  WSL `192.168.4.2`. At most one Ground Station process was used at a time.
  Runtime control was sent through the Ground Station over Wi-Fi; USB was not
  used to command motors.
- Captured fresh X idle feedback in Control before each run. Diagnostics
  battery samples during the sequence were 24.847 V, 24.839 V and 24.870 V,
  all above the 22.8 V warning threshold; for the latter two, the Diagnostics
  screenshots were about 30 seconds before movement. The first run's battery
  age at the actual click is not preserved. X feedback was near zero, mode 0,
  fault 0 and live before each run. The available X CAN counters showed no
  timeouts/errors. The Z timeout counter continued increasing, but Z was not
  commanded and its controls were visibly disabled.
- **X, +1,200 RPM target, 0.5 s:** operator confirmed readiness and later
  reported X moved and was stopped. Ground Station displayed `STOP CONFIRMED
  from measured RPM after 2.01 s`. The immediate post-run screenshot had
  target idle and measured near zero. Peak/run trace and ACK timing were not
  preserved, so this is movement and stop evidence, not a complete speed
  response record. Evidence: `ground-station-x-run1-live.png` (SHA-256
  `fb13932795f8a984971da0214c1cee4dc33283f8ed122a37ee383a63a12a80d2`) and
  `ground-station-control-after-x-run1.png` (SHA-256
  `36253c25f5fd631dca561cc6a3bc481c6ace77e7ee400a36340bd3ee4a5ab2e8`).
- **X, +1,200 RPM target, 1.0 s:** operator confirmed readiness before the
  run, and afterward reported X moved and was stopped. The timed-run UI
  includes its own 3-second countdown after selecting RUN; screenshots during
  that countdown showed the target field and measured feedback separately.
  A later screenshot showed target zero and X at +0.9 RPM LIVE. The explicit
  `STOP CONFIRMED` state was not captured before the Ground Station process
  received SIGTERM (exit 143); therefore operator-observed stop and near-zero
  feedback are recorded, but the explicit UI stop confirmation is not.
  Evidence: `ground-station-control-run2-post.png` (SHA-256
  `9745fcb09ffdac31785809ea1bb497b37236dc6ab58739b02e1fd931f8e35886`) plus
  `ground-station-x-run2-012ms.png`, `-054ms.png`, `-124ms.png`, and
  `-299ms.png` under the same evidence directory.
- **X, +1,200 RPM target, 2.0 s:** operator had asked to continue after
  confirming the 1-second run stopped. Diagnostics immediately beforehand
  showed 24.870 V, X −0.5 RPM, Iq 0.43 A, mode 0/fault 0, RPM age 0.18 s,
  current age 0.08 s. The Control screen showed the X target and live idle RPM;
  Y/Z stayed disabled. During the run, one screen showed target +1,200 RPM and
  measured +1.1 RPM; a later screen showed target zero with measured
  +419.7 RPM, then subsequent screens showed near-zero X. The final status
  explicitly read `STOP CONFIRMED from measured RPM after 1.84 s`. This sharp
  single-sample change in the stop interval needs review against raw samples;
  do not call the speed trace clean or infer a continuous coast-down from the
  screenshots. The operator's physical observation for this run has been
  requested and remains pending. Evidence includes
  `ground-station-diagnostics-run3-preflight.png` (SHA-256
  `773789fa4200c104e07b5a8bf36d131537819f8c2e3ed64a0bc020b533c48242`),
  `ground-station-x-run3-{27,33,38,44,53,66,80}.png`, and
  `ground-station-control-run3-settle.png` (SHA-256
  `e90fb9ef749ffec12f4a3d20b6ebf2f4c9788649bcb02f27f2fe6cf5b5c419ff`).
- No raw JSONL/CSV motor telemetry export was captured for these runs. The
  screenshots prove target/measured fields were distinct and live, but do not
  contain enough samples to compute rise time, overshoot, tracking error or a
  complete coast-down curve. Investigate the +419.7 RPM sample and improve
  capture before reporting X response as quantitatively characterized.
- The Ground Station process later received SIGTERM (exit 143) in its managed
  session; no process or TCP connection is currently active. This happened
  after each of two successful relaunches and is not yet attributed to a
  firmware fault. Do not start another instance until the process count is
  checked. No Y/Z movement was attempted; the X results have not yet been
  accepted by the operator, and the 2-second physical observation is pending.
- Updated current-state note: after confirming no Ground Station process was
  running, relaunched exactly one instance in persistent tmux session
  `cube-gs`. At 13:57 UTC, PID 391684 had one ESTABLISHED connection from
  `192.168.4.2` to `192.168.4.1:5000`; Overview showed the camera rendering,
  live attitude/IMU, and live motor RPM. Diagnostics at 13:57:58 showed
  battery 24.837 V, X −0.4 RPM / +0.45 A / mode 0 / fault 0 / RPM age 0.22 s,
  Y +0.3 RPM, Z −0.2 RPM; X/Y counters remained timeout-free while Z had
  continued accumulated timeouts. Control is left open with all measured
  speeds near zero and the command target inactive. Screenshots:
  `ground-station-overview-final.png` (SHA-256
  `fbce52ca3928f9b1394c575d71b38db13ee4f7ccbf56e8d94adfa8793c0aa68d`),
  `ground-station-diagnostics-final.png` (SHA-256
  `4f28a42339059817b899fa4c2c4b34718bf0fa89f0d43f65fea8b5516599a939`), and
  `ground-station-control-final.png` (SHA-256
  `708158c51ebd14ee706b63930825f9c16f50a559900f201cf6033ce40d7abc6c`).
- The final physical observation for the 2-second check is still pending.
  Even after it arrives, wait for the operator's acceptance of the complete
  X series before enabling or testing Y/Z. Preserve the observed +419.7 RPM
  stop-interval sample as unresolved until raw telemetry or a repeatable,
  supervised capture explains it.
- Reviewed the existing trace exporter for the next physical phase. The Ground
  Station already keeps a bounded 50,000-record in-memory JSONL trace containing
  host UTC/monotonic timestamps, sequence numbers and decoded payloads for
  `SET_WHEEL_RPM`, `STOP_WHEELS`, ACK/rejection, `MOTOR_SPEEDS`,
  `MOTOR_DIAGNOSTICS`, battery, IMU and status messages. Cube Diagnostics has
  an **Export motor + IMU run trace** action. It is session-memory only; the
  data disappears if the GS process exits before export. The prior X-run
  processes ended before the export was made, so those raw records cannot be
  reconstructed from screenshots. For remaining tests, keep the persistent GS
  instance alive and export a uniquely named JSONL immediately after each
  run/settle, then hash and analyze it before the next axis.

## Operator confirmation and Y-only preparation — 2026-12-06 14:13 UTC

- The operator confirmed the latest X run moved the wheel and it is now
  stopped, and asked to continue to the next wheel. This supersedes the earlier
  pending physical-observation note for the final X run and is recorded as
  acceptance to prepare the Y phase. The run screenshots still do not provide
  raw sample timing; no numeric response metrics are inferred.
- Revalidated one persistent Ground Station process (PID 391684) and one
  ESTABLISHED Wi-Fi/TCP socket `192.168.4.2:45870 -> 192.168.4.1:5000`. The
  visible Control screen showed live, near-zero independent measured speeds:
  X −0.1 RPM, Y +0.2 RPM and Z +0.7 RPM. This is a new screenshot-level
  observation; battery and detailed motor diagnostic status still need a fresh
  preflight before movement.
- The currently flashed image/profile remains X-only. A Y-only candidate was
  built under `chat_outputs/y-axis-motor-check-2026-12-06/`, retaining the
  existing three-bus/node map and all output preflight, watchdog and stop
  guards, with only `commandable_wheel_mask = 0x02` enabled. Firmware capability
  inspection found that the current Cube `CAPABILITIES` omitted the per-wheel
  authorization field expected by the Ground Station, so its Y control could
  not be enabled reliably from the old profile. Added `wheel_indices` to the
  Cube capability message from the same output-profile mask, wired it from the
  motor runtime, and added a C++ regression requiring a Y-only profile to
  advertise `[2]`. The Y-only Cube image rebuilt successfully with ESP-IDF
  6.1.1; size 1,198,640 bytes; SHA-256
  `cfcf84e5212f050e646e9c7350788ec7cd80dccb47b7ce2c1734a71c6bf62676`.
  The focused `control.tmtc_session` test passed and `git diff --check` passed.
- No flash or movement command has been performed for the Y candidate. The
  operator has been asked to confirm presence, Y-wheel clearance and readiness
  for the first +1,200 RPM / 0.5 s run. Before flashing, take a fresh full 8 MiB
  backup, verify its exact size/hash, flash only the application at `0x20000`,
  verify the flashed bytes, then confirm fresh safe battery/motor telemetry
  and that the GS advertises only Y as commandable. Continue only after that
  preflight and operator readiness pass.

## Y-only image flashed and preflight — 2026-12-06 14:23 UTC

- The Y-only candidate from the preceding entry was flashed successfully to
  factory-app offset `0x20000`. Esptool v5.7.0 wrote 1,198,640 bytes and
  reported `Hash of data verified`. The only erased range was the app region
  (`0x20000` through `0x144fff`); NVS, bootloader, partition table, OTA data
  and OTA slots were not written. Pre-flash full-flash backup remains exactly
  8,388,608 bytes, SHA-256
  `b57a9595f159b2b01f75806dafd66691680b8788d1d0eeed267c82e196118176`.
  Candidate image SHA-256:
  `cfcf84e5212f050e646e9c7350788ec7cd80dccb47b7ce2c1734a71c6bf62676`.
- USB read-only probe after flashing saved as
  `chat_outputs/y-axis-motor-check-2026-12-06/usb-postflash-probe.txt`,
  SHA-256 `bdf893948610476d3bcca5e2bc08500d64e56ab46aa0cecbee0e7c7426da4c5c`.
  It received 129 `MOTOR_SPEEDS`, 129 diagnostics, 129 battery records,
  130 IMU records, 129 MAG records, and 311 camera chunks. The repeated
  `CAPABILITIES` payload advertises `wheel_indices:[2]`, confirming the
  firmware and Ground Station can agree on the Y-only authorization. Latest
  probe battery was 24.857 V, `low_warning=false`, `critical_shutdown=false`;
  modes and faults were 0. Z had 7 reply timeouts and 1 unmatched frame in
  the probe interval; these are recorded, not used as a Y movement gate.
- Reconnected Windows to its saved `Cube-ADCS-XCheck` hotspot profile after
  the reset. Exactly one Ground Station process (PID 391684) remains running;
  its Wi-Fi/TCP socket to `192.168.4.1:5000` is established. Ground Station
  Diagnostics screenshot at 14:23 shows live battery 24.809 V (raw 24.828 V,
  average 4.135 V/cell), fresh Y −0.5 RPM, 0.00 A, mode 0, fault 0, RPM age
  0.15 s and current age 0.12 s. Y CAN: 1,321/1,321 replies, 0 timeouts,
  0 errors, mean 4.5 ms, maximum 27.0 ms. X also has 0 timeouts. Z's
  accumulated diagnostic counters show 1,277/1,302 replies, 23 timeouts and
  2 errors; no Z command is enabled in this image. Screenshot
  `ground-station-y-preflight.png`, SHA-256
  `c1db9683966ddef933fd8c0a51dea15e4388eaf5bd7af75db5ee105df8850fa7`.
- No Y movement has been commanded. Await the operator's explicit Y presence,
  clearance and readiness confirmation before a named +1,200 RPM / 0.5 s
  countdown. The UI confirms live Y telemetry and the firmware capability
  contract; it does not replace the human readiness gate.
- Refreshed the Ground Station Diagnostics at 14:25:51 UTC. Battery was
  24.825 V (raw 24.845 V, average 4.138 V/cell), with no active warning or
  critical state. Y was −0.3 RPM, 0.00 A, mode 0/fault 0, speed age 0.12 s,
  current age 0.05 s. X was −0.9 RPM with the known stationary Q-current
  offset +0.45 A, mode 0/fault 0. X and Y each had 2,855/2,855 replies with
  0 timeouts/errors. Z had 2,808/2,835 replies, 24 timeouts, 2 errors; Z is
  disabled by this image and remains outside this Y-only preflight. Screenshot
  `ground-station-y-preflight-latest.png`, SHA-256
  `8dd4266d2900ad2903abfd89dafef7df6ec9792d76b6c6be06a41de000fcbaa0`.
- Captured Overview at 14:25 UTC: Cube status STANDBY, Wi-Fi/TCP CONNECTED,
  live attitude/IMU, all three measured RPM rows live, and a camera image
  actually rendered (frame counter increasing). Screenshot
  `ground-station-overview-camera-live.png`, SHA-256
  `a7e0fe7aa5b6465b3f19e8c76450b8e74df4cca5988d50da97f251059eb72643`.
  One Ground Station process (PID 391684) and one established Wi-Fi/TCP socket
  were rechecked. Y remains movement-gated only on the pending operator
  readiness confirmation.
- Captured the Control tab at 14:26 UTC as
  `ground-station-control-y-only.png`, SHA-256
  `9fbc0053bb744c33d0f9f3102fc72c18dfda461ea781741c85a069494fcf33e9`.
  The Y control was enabled while X and Z controls were visibly disabled,
  matching the flashed Y-only firmware capability. No Control-tab motor button
  was pressed. The user's latest report that a wheel moved and is now stopped
  does not identify Y or confirm readiness for the pending Y run; no Y movement
  is recorded in this section.

## Z-only check and all-axis update attempt — 2026-12-06 15:30 UTC

- The operator confirmed the Z wheel moved during the +1,200 RPM / 0.5 s
  Ground Station timed run and was stopped afterward. The Ground Station event
  log had recorded accepted `SET_WHEEL_RPM` acknowledgements, STOP sent at the
  end of the requested duration, STOP acknowledgement accepted, and
  `STOP CONFIRMED from measured RPM after 2.06 s`. No raw JSONL trace was
  exported before the next firmware operation; the event log and operator
  report are the preserved evidence. The 1 s and 2 s Z runs remain pending.
- Operator requested all three wheel controls enabled in the Ground Station.
  The existing Z-only image advertises `wheel_indices:[3]`; the UI derives
  enabled wheel controls from this capability, so firmware must advertise an
  all-axis authorization before the UI can enable X/Y/Z.
- Prepared an all-axis board profile from the Z-only profile, changing only
  `commandable_wheel_mask` from `0x04` to `0x07`. It keeps the same bus/node
  map, Wi-Fi AP, 3,000 RPM firmware ceiling, 500 ms feedback-age limit,
  watchdog, stop-confirmation logic, and battery interlock. One-wheel-at-a-time
  operation remains required.
- The first build invocation accidentally omitted the runtime/component
  selection flags and produced an ESP-IDF minimal image (145,760 bytes). It
  was flashed to app offset `0x20000`; esptool verified the written hash. The
  Cube hotspot did not come back, so no motor commands were sent. This was a
  build configuration error. A corrected build now uses
  `ADCS_ENABLE_RUNTIME=ON`, `ADCS_COMPILE_SENSING_DRIVERS=ON`, and
  `ADCS_COMPILE_MOTOR_TRANSPORT=ON` and reports `Minimal build - OFF`. The
  corrected image is 1,198,624 bytes, SHA-256
  `8c09c103a117da16a8408ea8422179fb41f3eec7b60ea8f782c722f1279d03c2`.
- Fresh full flash readback made before the first all-axis flash:
  `chat_outputs/all-axis-motor-controls-2026-12-06/cube-full-flash-preflash.bin`,
  8,388,608 bytes, SHA-256
  `963c6d9202896d215c61df4f7a687bc6467eaedb9cce989b9861a114a1232bfd`.
  This is the known pre-change flash image and can restore the prior Z-only
  app. NVS was not written by the app-only flash.
- Current Cube state is not verified: Windows `usbipd list` reports BUSID 1-1
  as unknown USB device / descriptor-request failure after a USB detach and
  failed reattach. WSL cannot currently access `/dev/ttyACM0`; the Cube AP is
  also not visible, and the sole Ground Station process (PID 391684) is
  retrying TCP. Do not send motor commands. Next action: restore USB
  enumeration, take a fresh full-flash backup if possible, flash the corrected
  all-axis image only at `0x20000`, then verify `wheel_indices:[1,2,3]`, live
  battery and fresh feedback, Wi-Fi/TCP reconnection, and the same single GS
  process before resuming the pending Z 1 s and 2 s runs.

## Corrected all-axis flash and boot-mode recovery — 2026-12-06 16:00 UTC

- Windows USB enumeration recovered after the operator rebooted the Cube. The
  operator supplied `303a:1001` / BUSID 1-1 in Shared state (not attached); WSL
  attached it successfully and saw `/dev/ttyACM0`.
- Captured a new full-flash backup immediately before the corrected flash:
  `chat_outputs/all-axis-motor-controls-2026-12-06/cube-full-flash-before-corrected-flash.bin`,
  8,388,608 bytes, SHA-256
  `cff43defaa01adea212672b0915bacf7fdcbb74873b97a3313af1b2e6add185b`.
- Corrected full-runtime image was flashed at `0x20000`. Esptool v5.7.0 wrote
  1,198,624 bytes and reported `Hash of data verified`. No erase/write of NVS,
  bootloader, partition table, or OTA slots was requested. Image SHA-256:
  `8c09c103a117da16a8408ea8422179fb41f3eec7b60ea8f782c722f1279d03c2`.
- Read-only `tools/usb_tmtc_probe.py` ran after the flash but received no TMTC
  messages. Its captured boot log says `rst:0x15 (USB_UART_CHIP_RESET),boot:0x1
  (DOWNLOAD(USB/UART0))` and `waiting for download`. This confirms the ESP is
  still in ROM download mode; it does not yet verify the flashed application
  or all-axis capability. No motor commands were sent.
- Next action: with BOOT released, tap RESET once to leave ROM download mode
  and boot the flashed app. Then rerun the read-only probe; require
  `wheel_indices:[1,2,3]`, live safe battery, valid motor feedback, and a
  Wi-Fi/TCP reconnect in the sole Ground Station process before any motor run.

## All-axis app booted; post-reset battery and telemetry verified — 2026-12-06

- After the operator tapped RESET with BOOT released, USB disappeared from
  WSL until the valid `303a:1001` device was attached again. The read-only
  probe then received the full application stream: IMU, MAG, battery, motor
  speed/diagnostics, status, and camera frame chunks. All four capability
  replies advertised `wheel_indices:[1,2,3]`, `SET_WHEEL_RPM`, a ±3,000 RPM
  target range, and `link_loss_action:"STOP"`.
- The first post-reset battery sample was 7.27 V with critical latched. The
  operator clarified that the battery had been unplugged. A subsequent
  read-only capture, after battery reconnection, measured pack 25.182 V and
  average 4.197 V/cell; `low_warning=false`, `critical_shutdown=false`.
  All three controllers reported mode 0/fault 0; each had 129/129 replies,
  zero timeouts/errors in that 13 s probe window. All three speed channels
  were valid for 130/130 samples. Camera telemetry produced 203 chunks.
- The sole Ground Station process remains PID 391684. Windows is connected
  to `Cube-ADCS-XCheck`; WSL `ss` shows its established TCP socket
  `192.168.4.2 -> 192.168.4.1:5000`. The UI capability source therefore now
  advertises all three wheel indices. No post-flash motor command has been
  sent. Before continuing to the pending Z 1 s check, refresh the Ground
  Station preflight and obtain a fresh operator readiness/clear-wheel
  confirmation.
- Read-only probe files:
  `chat_outputs/all-axis-motor-controls-2026-12-06/usb-post-reset-probe.txt`
  SHA-256 `d08425aa690c63af8d7aaca97d5352cfc30ac397da5153b703756b4423d5ca3e`;
  `usb-battery-recheck.txt` SHA-256
  `d850261ef663c38fb7fa23d5a1996ac330ca05cc85c66f0af5391c5c1f60e476`.

## Z +1,200 RPM / 1-second attempt — stop not confirmed — 2026-12-06 16:30 UTC

- With the corrected all-axis image active, the operator confirmed being beside
  the Cube, the Z wheel clear, and readiness for this run. The selected Z
  target field showed 1,200 RPM. A named countdown was given, and the Ground
  Station's normal Z `RUN 1s` control was used. The operator reports that
  physical Wheel Z moved and is now stopped.
- The Ground Station did **not** confirm the stop from telemetry. Its Control
  tab ended with the explicit status `STOP UNCONFIRMED after 15 s; further
  movement is inhibited.` The latest visible Z RPM was marked `STALE 0.5s`;
  the per-axis timed controls were disabled. This run is therefore recorded
  as physical motion observed, but **not a completed/verified motor check**.
  The event-log screenshots retained only repeated `GET_STATUS` traffic and
  do not preserve a `SET_WHEEL_RPM`/STOP ACK sequence, so exact command and
  acknowledgement timestamps are unavailable.
- Post-run Diagnostics screenshot
  `chat_outputs/all-axis-motor-controls-2026-12-06/ground-station-post-run-diagnostics.png`
  (SHA-256
  `fac6ba71dc61c51e45ef181367ea623718bc2b1c0d243c819bf051b7fba5046e`)
  showed battery 25.187 V, no warning/critical lock; all modes 0/faults 0;
  X/Y near zero RPM; Z +0.1 RPM with measured Q-current −1.00 A. The existing
  stop-settled gate requires absolute current <=0.6 A, so this diagnostic did
  not satisfy its measured settled condition. Z's cumulative CAN count at
  screenshot time was 5,862/6,487 replies, 581 timeouts, 43 errors. These
  counters are cumulative since boot, not only this run.
- A read-only USB TMTC probe (GET_CAPABILITIES / GET_STATUS only; no motor
  commands) was preserved at
  `chat_outputs/all-axis-motor-controls-2026-12-06/usb-after-z-1s-readonly-probe.txt`,
  SHA-256 `5d8be713893bfc255b94565b90bc2620f88e0c4c779b4be8051bda2ff6057fef`.
  Battery was 25.165 V, critical false. Over 130 speed packets, X and Y were
  valid 130/130; Z was valid 105/130 (25 invalid). The latest Z speed sample
  was valid at −0.03499 rad/s (about −0.334 RPM), mode 0, fault 0; however the
  same final diagnostic reported Z Q-current −1.002 A. Z counters for this
  capture were 33 accepted replies from 86 queries, 52 timeouts, 9 unmatched
  frames and 1 reply error. A near-zero speed sample and operator observation
  that the rotor is stopped do not make the firmware's current/freshness stop
  condition pass.
- Evidence screenshots and SHA-256: countdown
  `ground-station-z-1s-countdown.png`
  (`90b9ef3d728dbc812ae8751dd00270dad1be30c8a1219684f6a52c69885a9ccb`),
  live attempt `ground-station-z-1s-live.png`
  (`4859f3c127356ff77d8684a645f189502c66916466e8a6153048a13951511b2d`),
  event log `ground-station-z-1s-event-log.png`
  (`29e6277625917046af8d17acdc47ef37d26ccb2d7a79f93494489cf1e7db7372`),
  final event view `ground-station-z-1s-event-final.png`
  (`6c9b2ab27b2dd90612db7cb02bed6f1207e6ccd1839cfb6d6d9ca8f7902f0bec`),
  and Control-tab inhibited state `ground-station-control-run-state-2.png`
  (`e0776c2e84f5b5586b9906ad0ee06a56b434e685b358d29e08c9e3adc7db43a5`).
- **Hold:** Do not run Z for 2 seconds or move another motor. First diagnose why
  the Z Q-current remains near −1 A while mode/fault and RPM indicate idle, and
  why Z CAN reply loss remains high. Preserve the STOP UNCONFIRMED interlock;
  do not restart the Ground Station if doing so would clear that in-memory
  inhibit before stop state is independently resolved. No raw motor command
  was sent during the read-only probe.

## Live USB capability and feedback probe — 2026-12-07 14:01 UTC

- Ran `tools/usb_tmtc_probe.py` over `/dev/ttyACM0`; it sent only
  `GET_CAPABILITIES` and `GET_STATUS`. No motor command or flash operation was
  performed. The Cube is in `STANDBY`, reports battery 24.97 V with critical
  shutdown false, and advertises `SET_WHEEL_RPM`/`STOP_WHEELS` for wheel
  indices 1/2/3 with a −3,000..+3,000 RPM firmware range. Its command list
  does not include Cube-local stabilization. The probe did not identify the
  application image hash or recover the private profile header.
- Across 130 `MOTOR_SPEEDS` packets, X and Y were valid 130/130; Z was valid
  102/130. The final diagnostics had all controllers in mode 0/fault 0 and
  near-zero measured speed/current, but the accumulated Z poll counters were
  42 replies from 87 queries, 44 timeouts, 12 unmatched frames, and 1 reply
  error. This is fresh evidence of intermittent Z feedback loss, not an
  accepted all-axis stop or motor-test pass.
- The Cube therefore already has a three-axis **manual RPM** image installed;
  this does not provide the requested +OX stabilization command. A new
  output-enabled image is not built from reconstructed/guessed output and
  stop values. The last all-axis profile source remains absent, and the Z
  feedback/STOP UNCONFIRMED issue remains open. Do not send motor commands
  until the stop state is independently resolved and the third-axis feedback
  path is qualified.

## Reconstructed all-axis profile and build — 2026-12-07 16:24 UTC

- Following the user's direction to build an all-axis profile from the live
  Cube and tracked profile bases, created a local `make_board_profile()` at
  `chat_outputs/all-axis-profile-reconstruction/board_profile.hpp`. It
  combines the sensor-capture hardware basis with the live all-axis mask,
  RPM ceiling, documented bus/node map, and board-level CAN/pin settings.
- ESP-IDF 6.1.1 build succeeded with runtime, sensing drivers, and motor
  transport enabled. CMake selected the new profile header. The app is
  1,200,624 bytes, fits the `0x280000` factory partition, and has SHA-256
  `3881b579e3969517ee23fdd3b710e2a06b5818699f8007cb865394c7a963822d`.
  Build-local Wi-Fi SSID/password fields were blanked; the profile reuses the
  Cube's saved AP settings from NVS. No credential values were printed.
- This candidate enables the all-axis manual `SET_WHEEL_RPM` path at the
  observed ±3,000 RPM command ceiling and user-approved 0.05 N·m torque
  ceiling. It does not enable the separate sequential-current, single-pulse,
  or attitude-stabilization paths.
- The original private header remains unavailable. SPI clock/mode, positive
  2π-per-turn signs, 50 turns/s² acceleration, 0.1 rad/s stop band, 500 ms
  stop dwell, 5 s stop timeout, and the 21.0–25.2 V input window are explicit
  reconstruction choices, not values recovered from the running image. Their
  provenance and limits are in the private
  `profile-reconstruction.md`.
- The command-capable image is a **build artifact only**: it has not been
  flashed, and no motor command was sent. The existing STOP UNCONFIRMED hold
  and intermittent Z feedback remain; compare the reconstructed stop values
  and signed scales before deployment. A durable private copy of the profile,
  image, and provenance note is in
  `Cube_ADCS_Persistent/All_Axis_Profile_Reconstruction_2026-12-07/`.

## Read-only CAN feedback regression diagnosis — 2026-12-07

- Rechecked the current station candidate through the DTR-low USB TMTC probe
  for 60.017 seconds. It returned 503 `MOTOR_SPEEDS` frames, with 0/503 valid
  samples on X, Y, and Z, and no `MOTOR_DIAGNOSTICS`. Battery, IMU, MAG,
  `SENSOR_STATUS`, and `SYSTEM_STATUS` continued. The Cube stayed in STANDBY;
  latest Wi-Fi `LINK_STATUS` was disconnected. Capture and hash are preserved
  privately at `chat_outputs/recovery/can-diagnostic/live-before-flash.jsonl`.
- The installed profile does not enable MCP SPI probing and the current
  `SENSOR_STATUS` does not expose CAN init results. This leaves two cases
  indistinguishable: some SPI/CAN controller failed to initialize, or the
  poller runs but receives no valid moteus replies.
- Added read-only `SENSOR_STATUS.can` startup-stage/ready-mask/poller fields and
  allowed `MOTOR_POLL_TIMING` to publish counters when diagnostics are missing
  but poll activity exists. Added host regression coverage and updated
  `Shared/protocol/TMTC_ICD.md`.
- Built a private, actuator-disabled station diagnostic image at
  `chat_outputs/recovery/can-diagnostic/build/cube_adcs.bin` (1,203,728 bytes,
  SHA-256 `d18049f2b286a60cef560f14d18355d851d8bcf4cb004c88f682b34d648882be`).
  It keeps the currently installed reconstructed CAN/SPI map to measure startup
  and poll behavior; it does not assert that the map is correct. `SET_WHEEL_RPM`,
  three-axis checks, pulse output, and stabilization output are disabled.
- The focused TMTC session test and `git diff --check` pass. Full host CTest is
  being rerun after the source change. No flash, NVS write, reset, or motor
  command has been issued. A fresh full-flash backup of the current installed
  image is still required; coordinate the bootloader/reset operation before
  taking that backup and flashing the diagnostic app.
- Local search found only generic/example profile sources and reconstructed
  profiles. The current Git checkout is shallow; `gh auth status` reports an
  invalid login, so GitHub history search remains pending. Re-authenticate in
  this environment with `gh auth login -h github.com` if remote history is
  needed. Do not copy secrets into chat or public logs.

## +Ox stop-dwell regression coverage — 2026-12-08

- Strengthened the host-side `MoteusStabilizationOutput` fake-CAN regression:
  each configured X/Y/Z node must independently produce fresh mode-0, fault-0,
  near-zero-speed samples spanning the configured dwell. The test injects an
  out-of-band speed into each node in turn and verifies that any one moving
  wheel prevents stop confirmation. It also checks that the stop transaction
  cannot begin while the shared poller lock is unavailable.
- Focused test passed (`control.moteus_stabilization_output`, 1/1); complete
  native CTest passed (83/83, 66.08 s); `git diff --check` passed.
- Rechecked the source build artifact against the persistent unflashed image:
  both SHA-256 values are
  `2ff8a32cd96f3bfd41e6c4eb3eb018d2c887ca85597bd69c59921cbb4a09f0c3`.
  This regression-only edit does not change the firmware image. The reconstructed
  profile still keeps stabilization output gates closed; host tests and build
  identity do not establish physical stop behavior, speed scale, or CAN health.
- No flash or motor command was issued. Hardware qualification remains pending,
  including the existing intermittent Z feedback issue and STOP UNCONFIRMED
  state documented above.
- Extended the three-axis fail-closed regression coverage: `FeedbackBank`
  now has a stale-only-X, stale-only-Y, and stale-only-Z case (refreshing the
  other two channels before checking the aggregate); the active local
  stabilizer now has separate fault-bit cases for each wheel. Both targeted
  tests passed, followed by another full native CTest pass (83/83, 66.32 s).
  `git diff --check` passes. These are host tests; hardware behavior remains
  unverified.

## +Ox coupled-plant angular momentum refinement — 2026-12-08

- Corrected the synthetic wheel gyroscopic momentum to use absolute rotor
  axial rate (`wheel-relative rate + body-rate component`) per orthogonal wheel
  axis. This addresses a missing contribution when the gimballed body rotates
  while a wheel is spinning. The test still uses axial-only wheel inertia and
  separately specified body inertia; neither is identified for the Cube.
- The focused compiled recovery-plant CTest passed. It reports the existing
  294-point gain search's best worst-case settling at 4.10 s, with no candidate
  meeting the 4 s requirement across the tested nominal/pulse scenarios. Some
  tuned synthetic disturbances remain above 4 s. This result is diagnostic
  only and does not select or authorize a hardware preset.
- No firmware source changed in this model-only refinement; no firmware image
  rebuild, flash, or motor command was performed. Physical parameter
  identification and supervised Cube trials remain required.
- Extended the deterministic plant exploration to all 64 corners formed by
  independently varying X/Y/Z body and wheel axial inertias by ±25%, combined
  with 20 ms actuator lag, rigid-body/wheel coupling, and the synthetic
  three-axis 300 ms pulse. All 64 reached simulated hold; only 6 met 4 s. The
  slowest was 4.25 s at mask 47; peak commanded torque was 0.05 N m and peak
  individual-wheel speed was 24.672 rad/s. Wheel peak now means max absolute
  X/Y/Z component, matching the per-wheel guard; earlier vector-norm figures
  are superseded. These are arbitrary model corners, not measured uncertainty
  or a hardware robustness claim.
- Expanded the gain search to 336 points: Kp 0.40/0.60/0.80/1.00/1.20/1.60/2.00,
  Kd 0.05/0.10/0.15/0.20/0.25/0.30/0.40/0.50, and reference cap
  30/45/60/75/90/120 deg/s. Of these, 165 completed all corners inside the
  simulated torque/per-wheel-speed limits; none met four seconds throughout.
  Best complete point was Kp 1.00, Kd 0.25, 45 deg/s at 4.010 s worst case.
  This is not a global optimum or hardware preset. Focused plant CTest and full
  native CTest passed (83/83); `git diff --check` passed.

## +Ox sustained-disturbance PD sensitivity — 2026-12-08

- Confirmed in source that the Cube-local attitude preset adapter explicitly
  rejects nonzero `Ki`; the documented starting controller is PD. Added a
  30-second compiled-plant sensitivity sweep with a persistent synthetic
  three-axis torque `(b, -0.75b, 0.5b)` and `b = 0, 0.001, 0.005, 0.010,
  0.020 N m`. This is not a measured Cube disturbance.
- At `b=0.001 N m`, the run reaches hold at 4.00 s and finishes at 0.0964° true
  attitude error and zero rate with `Ki=0`. At `b>=0.005 N m`, the synthetic
  wheels reach/slightly exceed their modeled 40 rad/s guard; the controller
  ends RUNNING with large rates despite the 0.05 N m torque command ceiling.
  This points to momentum/speed saturation in this model; integral action alone
  is not assumed to solve it. Do not select or enable an integral term from
  these arbitrary values.
- Added test assertions for low-bias hold and higher-bias loss of hold. Focused
  compiled recovery-plant CTest passed; full native CTest passed (83/83,
  76.49 s), and `git diff --check` passed. No firmware source/image changed,
  no flash or motor command was made.
