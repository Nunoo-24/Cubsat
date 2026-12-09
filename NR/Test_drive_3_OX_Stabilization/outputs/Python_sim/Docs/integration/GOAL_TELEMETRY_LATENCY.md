# Goal prompt: measure and improve telemetry timing

Paste the prompt below into `/goal` to continue the telemetry work.
The baseline, measurements, research, and iteration sequence are in
`TELEMETRY_LATENCY_AND_BANDWIDTH.md`.

```text
/goal Improve the Cube-to-Ground-Station telemetry experience through a
measured, one-variable-at-a-time investigation. Keep the Cube's working motor
check source intact and do not send any motor command during this goal.

TOKEN BOUND
The user explicitly waived the earlier weekly token-percentage limit. Do not
ask for usage percentages and do not apply the former 50%-remaining stop rule.

PROJECT
<snapshot-root>

CURRENT VERIFIED STATE — 2026-12-06
- The active Cube image is the telemetry timing candidate documented in
  Docs/integration/TELEMETRY_LATENCY_AND_BANDWIDTH.md. It is built from the
  preserved X-only profile; no actuator command was sent during telemetry work.
- The 350ms candidate has been rejected and the 250ms app image restored and
  independently verified at 0x20000. The full pre-rollback backup is preserved.
- A post-rollback read-only Wi-Fi capture confirmed about 3.95 camera fps,
  baseline-like gyro cadence/age, 100% X/Y feedback validity, and 94.39% Z
  feedback validity. The 250ms rate is a provisional improvement; it does not
  solve the intermittent Z response. The 350ms window showed much worse Z and
  a stalled MAG stream, without proving camera timing caused those events.
- Windows had to reconnect to saved Cube-ADCS-XCheck after each firmware reset;
  after a delay the AP reappeared and the Ground Station reconnected over
  192.168.4.1:5000. The Wi-Fi link reported 150 Mbps while measured selected
  receive traffic was about 420 kb/s, so link capacity is not the apparent
  bottleneck.
- A 4 ms shared sensor-poll candidate was tested in two 60-second read-only
  windows and rolled back. Delivered gyro timing stayed baseline-like; internal
  IMU-ready counts were about 1.5–1.8% below the earlier 1 ms reading. Z
  validity was 74.19% in the second window, below the earlier 1 ms window range,
  though per-wheel counters show Z misses already occurred at 1 ms. The two
  4 ms windows do not prove the slower sensor poll caused Z loss; camera
  transfer varied across the 250 ms/1 ms captures too. The saved 250 ms-camera /
  1 ms-polling image is restored, with fresh full-flash backup and verification
  recorded in the telemetry results document.
- After rollback, Windows `netsh wlan show interfaces` reported Wi-Fi
  disconnected. The TCP window to `192.168.4.1:5000` therefore had no records;
  a clearly labeled 60-second USB comparison confirmed the app booted and
  telemetry resumed, with 3.938 camera fps, 100% X/Y and 93.36% Z speed-valid
  samples. Do not interpret the empty TCP window as a Cube telemetry failure.
- Per-wheel poll counters show X/Y each received about 9.87–9.90 queries/s with
  100% replies across the captures. Z ranged from 4.77–9.02 queries/s and
  32.4–90.3% accepted replies; Z-only drained/unmatched-frame counts were
  present, while all buses reported zero driver RX errors and overflows. This
  Z issue persisted at 1 ms and 4 ms and after USB rollback, so the 4 ms trial
  is not established as its cause. The poller’s 75 ms response timeout and
  quiet-drain/retry path are documented in the telemetry report.
- A CBOR size model on the 60.202 s post-rollback Wi-Fi record estimates a
  25.9% reduction in selected message bytes (416 to 309 kb/s), using float64,
  the same text keys/envelope, a four-byte TCP length prefix, and binary JPEG
  chunks. This is not a measured latency/CPU gain; the measured 420 kb/s
  application stream is not close to the reported 150 Mb/s Wi-Fi PHY capacity.
- A corrected 60.191 s read-only Wi-Fi integrity window recorded 5,231 incoming
  messages with zero sequence gaps, zero camera frame-ID gaps, and zero
  incomplete frames. Camera remained at 3.944 fps and gyro telemetry at about
  9.78 Hz with 7.854/15.867 ms median/p95 sample age. X/Y feedback was 100%
  valid; Z fell to 67.35% in this window. This confirms Z is variable even when
  the shared receive stream and camera chunks are complete. Full evidence and
  capture hash are in `TELEMETRY_LATENCY_AND_BANDWIDTH.md`.
- The first motor latency probe added arrays to `MOTOR_DIAGNOSTICS` and exceeded
  the 1,024-byte TMTC message limit. It was rejected, and the known-good 250 ms
  image was restored and reverified. A separate `MOTOR_POLL_TIMING` frame now
  carries the timing data; largest observed frame was 699 bytes, while the
  largest `MOTOR_DIAGNOSTICS` remained 904 bytes.
- The active timing candidate was built with ESP-IDF 6.1.1 from the same
  X-only profile and flashed only at `0x20000` after a fresh verified 8 MiB
  backup. No NVS erase/write, controller/CAN change, output enable change, or
  motor command occurred. Image SHA-256 is
  `4b63cfda0cffdab44ce04975bc70a4a0eaffd5bf03c2d64408d5d56610eea718`; the
  independent flash digest verification passed.
- Three 60 s read-only Wi-Fi Ground Station windows on the candidate had no
  protocol sequence gaps or camera chunk loss. Camera was 3.925–3.937 fps;
  IMU was 587–589 messages (~9.8 Hz), with p95 sample age 14.9–15.9 ms. X/Y
  motor validity was 100% in every window; Z was 99.15–100%, but its poller
  still logged 11–31 timeouts per window. Z mean accepted-reply latency was
  16.2–16.9 ms and lifetime max 74.0 ms; no CAN driver RX errors/overflows
  occurred. This is diagnostic progress, not proof the physical Z issue is
  fixed.
- The live observation counters now establish actual task cadence: about
  397 starts/s despite a requested 1,000 µs period, roughly 582–585 skipped
  periods/s and 332–339 overruns/s. IMU accepted about 199.5 ready samples/s;
  magnetometer about 77.0/s; no sensor bus errors/invalid samples occurred.
  Keep the 1 ms request because the 4 ms candidate missed a small fraction of
  the internal 200 Hz IMU-ready samples and showed worse camera transfer and
  variable Z. The 1 ms setting is not a 1 kHz executed loop.
- Current telemetry choice: retain the 250 ms camera interval, 1 ms requested
  observation period, 100 ms motor polling, and NDJSON/TCP. Three candidate
  windows show the camera improvement without gyro/X/Y regression; protocol
  bandwidth remains modest (~0.43 Mb/s versus reported 150 Mb/s Wi-Fi PHY).
  Do not lower motor polling or change CAN settings until powered Y/Z checks
  and Z hardware diagnosis are complete. No motor command is permitted in this
  telemetry goal.

PRESERVE THE KNOWN-GOOD CHECKPOINT
- The tested X motor check is complete: three consecutive supervised runs of
  X at +1,200 RPM for 1.0 s, followed by measured stop confirmation.
- Preserve commit cddad30, local/remote tag Snapshot_6.12.26, branch
  snapshot-6.12.26, the local Git bundle, the current full-flash backup, the
  flashed image, and all raw motor-check captures.
- Work on local branch feature/telemetry-latency-study. Do not reset the
  worktree, delete chat_outputs, modify the Python virtual environment, or
  move/retag Snapshot_6.12.26.
- The tested image was built from the user's X-only motor profile. Do not
  enable Y/Z motor output or alter controller/CAN configuration in this goal.
- Do not publish telemetry changes to GitHub unless the user separately asks.

ORDER OF IMPORTANCE
1. Keep delivered gyro readings at least as good as the current display.
2. Modestly increase camera refresh rate.
3. Keep motor speed/diagnostic freshness good; report each axis separately.
4. Magnetometer, then accelerometer.

MEASURED BASELINE
Read Docs/integration/TELEMETRY_LATENCY_AND_BANDWIDTH.md first. A 30.268 s
read-only USB probe on 2026-12-06 recorded about 9.1 IMU/MAG updates/s, motor
speed updates about every 100.7 ms, and 56 complete camera frames at 1.99 fps.
Mean JPEG size was 2,075.7 bytes and mean chunk transfer was 78.4 ms. Selected
NDJSON traffic was about 223 kb/s. The live motor stream was fresh for X/Y in
all speed frames but for Z in only 137/275; diagnostics were fresh for Z in
133/268. Do not alter motor polling to hide the Z gaps. The raw capture is
chat_outputs/telemetry-baseline-2026-12-06.jsonl with the SHA recorded in the
plan document.

CURRENT SOURCE FACTS TO VERIFY BEFORE CHANGING ANY RATE
- MPU6500 output rate is configured as 200 Hz (sample divider 4 with DLPF).
- LIS3MDL rate is configured as 80 Hz.
- Observation owner requests data-ready readings on a 1 ms periodic schedule.
- TMTC sensor and motor speed publication is nominally every 100 ms (~10 Hz).
- Camera capture uses QQVGA JPEG and the active candidate waits 250 ms after
  each frame. The 500 ms interval is the measured baseline.
- The Ground Station tick is 50 ms; sensor charts render every other tick.
- Cube sample times and host receive timestamps are different clocks. The GS
  reader can assign one host timestamp to multiple NDJSON lines returned in a
  single recv(4096); do not infer sample cadence from those repeated host
  timestamps. Use Cube timestamps for sample gaps and record TCP/serial receive
  batching separately.

PHASE A — BASELINE ON THE INTENDED LINK
1. Verify branch, worktree, snapshot tag and raw evidence hashes.
2. Read the full telemetry plan and current C++/Python transport, acquisition,
   publication, camera assembly, validation, and UI render paths.
3. Keep the existing X-only firmware and motor parameters unchanged.
4. If Cube Wi-Fi is reachable, run tools/ground_station_telemetry_watch.py in
   read-only TCP mode for at least 60 seconds with the Ground Station visible.
   Send only GET_STATUS/GET_CAPABILITIES. Never send motor, calibration,
   battery, or configuration-changing commands. If Wi-Fi is unavailable,
   record the route/connection failure and use a read-only USB probe only as a
   clearly labeled comparison; do not silently call it a Wi-Fi result.
5. Record per-topic Cube sample intervals, ages, invalid/stale fractions,
   receive batching, frame size/chunk count/complete-frame rate/transfer time,
   query RTT, missing sequence/frame counts, and bytes/s. Hash the capture.

PHASE B — CAMERA-ONLY RATE ITERATION (250 MS CANDIDATE TESTED)
1. Do not change IMU/MAG ODR, Observation timing, TMTC publication period,
   motor polling, diagnostic payloads, Ground Station polling/render cadence,
   protocol, resolution, or JPEG quality in this phase.
2. The 500 ms to 250 ms change has been built, flashed, measured, and retained
   provisionally. A 350 ms alternative was measured once and rejected; see the
   telemetry results document for raw capture hashes and exact metrics.
3. Run native/Python regression checks and build the firmware with the exact
   current local X-only profile. Record image size and SHA-256.
4. Before flashing, ensure the serial port is free, read the Cube identity,
   take a fresh full-flash backup, verify exact 8 MiB size and SHA-256, and
   record rollback steps. Flash only the app region at 0x20000; do not erase
   flash or NVS. A firmware flash for telemetry is not permission to move a
   motor.
5. Verify boot, firmware identity, idle battery status, and read-only Ground
   Station telemetry before measuring. Do not send actuator commands.
6. Four initial 60-second windows plus a post-rollback 59.65-second window
   were collected at 250 ms. Camera approached 4 fps and gyro/X/Y remained
   stable; Z varied, including degraded windows. Treat 250 ms as provisional,
   retain it for now, and investigate scheduling/CAN behavior before another
   interval change. Do not silently attribute the Z variation to the camera.

PHASE C — SENSOR POLLING (4 MS CANDIDATE TESTED AND REJECTED)
1. Do not change sensor ODR. The current firmware reports actual
   observation-loop starts, lateness, skipped periods, work duration, I2C
   transaction duration, and samples/not_ready/bus_errors.
2. The measured 1 ms-requested period executed at about 397 starts/s with
   582–585 skipped periods/s and 332–339 overruns/s. The configured 1 ms is not
   proof that the task executes at 1 kHz.
3. The 4 ms candidate reduced readiness attempts from about 415/s to about
   246/s, while the delivered gyro remained near 10 Hz and no sensor bus errors
   appeared. It did not preserve all internal 200 Hz IMU-ready samples (about
   196/s measured), and Z validity fell to 74.19% in one window; camera transfer
   latency also worsened. It was rolled back. Do not retest it until CAN/Z
   scheduling has been independently investigated.
4. Keep motor CAN polling at 100 ms until the user's separate powered Y/Z
   checks and Z bus-dropout investigation are complete.

PHASE D — PROTOCOL OPTIONS
Compare measured data, not assumptions. Keep NDJSON/TCP unless measurements
show it is a bottleneck. Estimate CBOR or compact binary gains from captured
sensor payloads. Treat a binary camera stream over a separate UDP/RTP channel
as a future prototype only if the camera still waits behind other data after
the capture interval is fixed. WebSocket over TCP does not eliminate TCP
ordering. MAVLink rate control is useful precedent, but do not migrate this ICD
without demonstrated need and a separate compatibility plan.

STOP AND ROLLBACK CONDITIONS
- Any output enable change, motion, controller fault, battery warning/critical
  state, stale X/Y motor feedback, newly degraded motor freshness, worsening
  gyro gaps, incomplete camera reassembly, task starvation, or link instability.
- Never command a motor in this goal. If firmware state is ambiguous, stop and
  use read-only verification.
- Do not test battery thresholds by discharging the pack. Preserve the current
  awake behavior at critical battery; do not reintroduce deep sleep.
- After the telemetry candidate was flashed, Windows Wi-Fi disconnected on
  reset. Reconnecting to the saved `Cube-ADCS-XCheck` profile restored the
  `192.168.4.1:5000` route; Ethernet remained connected.

RECORD AND DELIVER
Append dated results, changes, exact commands, build/image hashes, backup
details, raw capture paths/hashes, and rollback outcomes to
Docs/integration/TELEMETRY_LATENCY_AND_BANDWIDTH.md. Keep sensor sample time
separate from host receive time and do not invent or interpolate samples.

Final report: baseline vs each accepted/reverted iteration; gyro quality;
camera fps, frame size and transfer latency; X/Y/Z valid fractions and sample
ages; measured bandwidth and RTT; protocol recommendation; tests/build/flash
evidence; remaining limits; and the next safe action. The 2026-12-06 snapshot
must remain recoverable and untouched.
```
