# Telemetry latency and bandwidth plan

## Objective and priority

Keep the gyro display quality at its current level, modestly improve camera
refresh, and preserve motor feedback quality. Priority is gyro, camera, motors,
magnetometer, then accelerometer. Treat samples as time-stamped data; do not
make all sources sample at one rate when their sensors and jobs have different
natural rates.

## Baseline captured 2026-12-06

The initial normal Ground Station run lasted 30.268 seconds in **read-only USB
probe mode**. It sent only status/capability queries. No motor command was
sent and no firmware was flashed. The raw capture is local and ignored by Git:

`chat_outputs/telemetry-baseline-2026-12-06.jsonl`

SHA-256: `c717fa6d644ec621a93be1d5c1beb7dcb06604fce517c17b70926b351b680b5e`

Measured results:

| Stream | Count in 30.268 s | Cube-timestamp interval | Payload observations |
|---|---:|---:|---|
| IMU | 276 | median 100.0 ms; p95 105.0 ms | About 9.1 updates/s |
| Magnetometer | 276 | median 103.0 ms; p95 105.0 ms | About 9.1 updates/s |
| Motor speed | 275 | median 100.69 ms; p95 101.21 ms | X/Y valid in 275/275; Z in 137/275 |
| Motor diagnostics | 268 | median 101 ms; p95 120 ms | X/Y valid in 268/268; Z in 133/268 |
| Camera | 56 complete frames | median frame interval 506.18 ms | 1.99 fps; mean JPEG 2,075.7 B; 1,424–2,103 B; mean chunk transfer 78.4 ms |

The selected NDJSON records totalled about 845 kB, or approximately 223 kb/s
over the 30.268 s window. This is a measured USB-probe figure, not a Wi-Fi
capacity measurement. It includes JSON and base64 camera framing, but excludes
USB/TCP/IP lower-layer framing and messages omitted from the probe logger.

The Cube-timestamp motor sample age in `MOTOR_SPEEDS` was X median/p95/max
59/99/108 ms, Y 59/101/116 ms, and Z 169/439/495 ms. The raw capture confirms
that the Z stream still has substantial gaps; keep the previously accepted
X-only test result separate from the pending powered Y/Z checks. Do not mask
Z gaps by repeating old samples or by increasing its display refresh rate.

### Wi-Fi hotspot baseline — 2026-12-06

Windows was connected to the Cube's own `Cube-ADCS-XCheck` hotspot at
192.168.4.2, signal 99%; TCP/5000 was reachable from both Windows and WSL. The
normal Ground Station then ran read-only over TCP for 60.162 seconds. No motor
or configuration command was sent, and no firmware was flashed. Raw capture:

`chat_outputs/telemetry-wifi-baseline-2026-12-06.jsonl`

SHA-256: `fe20c3ce882f5ed9bce2f7b48d590f91dcc0a4aef5f0479963ec4b88352925e0`
The observed selected-message stream was about 248.42 kb/s. This confirms that
bandwidth is not the reason for the camera's present 2 fps.

- IMU: 592 records; Cube sample interval median/p95 100.001/110.003 ms;
  sample age at publication median/p95 7.922/13.920 ms.
- Magnetometer: 592 records; interval 103.004/115.003 ms; publication age
  11.916/21.913 ms.
- Motor speeds: 591 records. X and Y were valid in 591/591 (100%); Z was valid
  in 547/591 (92.6%). Diagnostics were valid for X/Y in 573/573 and Z in
  533/573 (93.0%). This Wi-Fi window is better for Z than the USB window;
  retain both captures and continue reporting the transport and axis.
- Camera: 120 complete frames, 2.001 fps, mean JPEG 2,083.7 bytes, maximum
  2,322 bytes. Chunk transfer averaged 30.109 ms (maximum 95.949 ms), far less
  than the frame age.
- The camera frame timestamp is from the ESP camera driver's “since boot”
  clock (`esp_camera.h` / `cam_hal.c`), which shares the Cube's monotonic
  uptime base used by TMTC `t_ms`. Excluding the first already-old frame on
  session startup, first-chunk camera age was median 479.5 ms/p95 500.3 ms;
  last-chunk age was median 503.2 ms/p95 528.3 ms. This measured ~500 ms age
  matches the 500 ms capture-task wait. The link's 30 ms transfer time shows
  capture/publication cadence, rather than Wi-Fi throughput, is the main
  camera latency candidate.

The sensor code configures the MPU6500 for 200 Hz (sample divider 4 with the
DLPF enabled) and the LIS3MDL for 80 Hz. The observation owner checks the
data-ready flags from a 1 ms periodic loop, while the link publishes telemetry
on a 100 ms cadence. `SENSOR_STATUS` deltas during this capture showed roughly
180–247 new IMU samples/s plus 289–437 not-ready checks/s, and 69–95 new MAG
samples/s plus 402–589 not-ready checks/s. This suggests repeated readiness
polls, but does not prove that the 1 ms requested period is the actual task
execution period. Instrument actual task starts and I²C read duration before
reducing it.

The camera has a clear software limiter: `camera_capture.cpp` captures at
QQVGA JPEG and waits 500 ms after each capture. In this baseline, the received
rate was 1.99 fps. The images are small, and the total observed application
traffic is only about 0.22 Mb/s, so link capacity is not currently proven to
be the limiting factor. The fixed capture delay is the first camera-rate
experiment to test.

The Ground Station reader timestamps every line from one `recv(4096)` chunk
with the same host receive time. Several lines therefore arrive in batches and
share a timestamp. Cube sample timestamps remain regularly spaced, so rate
comparisons must use those timestamps; host-side latency work should record
read-call boundaries and a request/ACK round trip rather than treating each
line's shared receive time as a unique sample time.

## Bounded iteration plan

Run one variable at a time. Preserve the 2026-12-06 snapshot tag and current
motor-check source as the rollback point. All changes begin on a separate
telemetry branch.

1. **Baseline repeat over the intended Wi-Fi path.** Start the Ground Station
   read-only and capture at least 60 seconds. Record actual Cube sample times,
   host receive chunks, status-query/ACK RTT, camera frame ids/bytes/chunk
   completion, motor valid/stale ratios per axis, and missing sequence/frame
   counts. Keep the 2026-12-06 USB probe as a separate transport comparison.
2. **Camera-only experiment.** Change the capture interval from 500 ms to
   250 ms, targeting about 4 fps. Keep image resolution, JPEG quality, sensor
   sampling, telemetry publication, CAN polling, and Ground Station rendering
   unchanged. Measure complete-frame interval and transfer time, image size,
   missing chunks, CPU/task timing, IMU sample interval, motor freshness, and
   event-loop latency. Roll back if gyro or motor quality degrades, frames are
   incomplete, or latency gets worse.
3. **Acquisition-loop experiment only after camera settles.** Instrument
   actual observation-loop starts, duration, skipped periods, I²C transaction
   times, and sensor `samples/not_ready/bus_errors`. Do not change the IMU or
   magnetometer ODR. Test one slower readiness-check period at a time; keep it
   only if every available IMU sample is still published at the baseline
   cadence and there are no new bus errors, invalid samples, or missed gyro
   intervals. Restore the 1 ms setting on any regression.
4. **Motor feedback remains unchanged during these sensor experiments.** Keep
   the existing 100 ms motor poll/publication settings until the Y/Z powered
   checks and Z bus diagnosis are complete. Baseline Z was near 50% valid;
   later windows range widely (45.7% in one 350 ms window, 94.39% after
   restoring 250 ms), so preserve per-axis validity and diagnose bus timing
   before changing the poll rate.
5. **Repeat and compare.** Capture at least three 60-second windows per
   retained candidate, at the same link, with identical Ground Station and
   Cube conditions. Compare median and p95 sample gaps, stale fraction, age,
   frame rate/completion, query RTT, and total bytes/s. Retain a change only
   when it improves the intended metric without degrading higher-priority
   streams. Archive raw capture paths and SHA-256 values.

### Acceptance checks

- Gyro: keep the current approximately 10 Hz delivered cadence, with no
  increase in gaps, invalid samples, or I²C errors. Higher internal ODR does
  not count as a better display unless samples reach the Ground Station.
- Camera: target approximately 4 fps with complete frames; compare image
  capture-to-receive and frame-to-frame timing, not the UI's “live” label.
- Motor: do not worsen X/Y freshness; separately report Z valid ratio and
  sample age. No stale value may be presented as a fresh sample.
- Link: report actual received bytes/s and query RTT. The post-change selected
  stream was about 0.42 Mb/s; do not rewrite the protocol solely on a bandwidth
  assumption when the measured Wi-Fi PHY rate is 150 Mb/s.

## Protocol review

- **Keep the current NDJSON/TCP TMTC for now.** It is readable, already
  implemented in both Ground Station and Cube, and the measured traffic is
  modest. WebSocket would still run over TCP and would not remove TCP's ordered
  delivery behavior; it would add another framing layer. It does not address
  the camera sensor's acquisition interval.
- **CBOR is a possible versioned telemetry encoding.** RFC 8949 specifies a
  compact binary format with byte-string support and constrained-device goals.
  An uncompressed size estimate was calculated from the exact per-record JSON
  byte counts in
  `chat_outputs/telemetry-camera-250ms-post-rollback-wifi-2026-12-06.jsonl`
  (60.202 s, 3,132,751 selected wire bytes). The estimate keeps the same
  version/sequence/message-id/time/data envelope and text keys, represents
  JSON floats as CBOR float64, adds a four-byte TCP record-length prefix, and
  represents each JPEG chunk as a CBOR byte string instead of base64 text. It
  yields about 2,322,548 bytes, a modeled 25.9% reduction (about 416 to 309
  kb/s); the camera chunks alone model 25.5% smaller. This is a byte-size
  estimate, not a CPU or latency benchmark, and does not include Wi-Fi/TCP
  headers. Even before reduction, measured application traffic is only about
  0.28% of the reported 150 Mb/s Wi-Fi PHY rate. Do not migrate until measured
  serialization CPU or link congestion is shown to be a bottleneck. A versioned
  ICD, Python/C++ interoperability tests, and a text diagnostic mode would be
  required.
- **A separate camera datagram/RTP stream is a future option, not the first
  fix.** Dropping an old frame can be preferable to delaying a newer preview,
  but UDP/RTP needs frame sequencing, loss handling, reassembly, endpoint
  discovery, and separate security/configuration. Current QQVGA JPEGs are only
  about 4.1 kB in the post-change scene. At 3.946 fps, raw JPEG payload is
  about 16.1 kB/s (129 kb/s); chunked NDJSON camera data was about 237 kb/s,
  and all selected received topics were about 420 kb/s. Against a reported
  150 Mb/s Wi-Fi PHY rate, neither JSON wire volume nor raw link capacity
  justifies a protocol migration. Keep commands and critical sensor/motor
  telemetry on the existing reliable channel.
- **MAVLink is informative but not a direct migration recommendation.** Its
  message-rate command demonstrates per-topic rate management, but replacing
  this Cube's current ICD would add compatibility work without a demonstrated
  performance need.

Research links:

- [Espressif camera pipeline notes](https://docs.espressif.com/projects/esp-techpedia/en/latest/esp-friends/solution-introduction/camera/dvp-mipi-csi-camera-solution.html) describe how camera frame rate depends on output format, resolution, clock, and idle interval.
- [RFC 8949: CBOR](https://www.rfc-editor.org/rfc/rfc8949.html) specifies the compact binary data format and its design goals.
- [MAVLink message-rate control](https://mavlink.io/en/guide/message_rates.html) documents changing rates per telemetry message.
- [RFC 9293: TCP](https://www.rfc-editor.org/rfc/rfc9293.html) specifies TCP's ordered byte-stream service.

### Sensor observation polling trial — 4 ms candidate rejected (2026-12-06)

The candidate changed only the shared data-ready observation period from
1,000 µs to 4,000 µs. IMU/MAG output rates, camera interval (250 ms),
publication periods, motor polling, and controller/profile settings were left
unchanged. The candidate image was built from the same X-only profile and had
SHA-256
`031c1e464696e0c878034d2ded6a6a6a5369fb72a98c6cc1005df0c183864274`.
No motor command or configuration write was sent.

Two read-only 60-second windows were collected over the Cube's own
`Cube-ADCS-XCheck` hotspot at `192.168.4.1:5000` with the Ground Station in
read-only mode:

| Measure | 4 ms window 1 | 4 ms window 2 | 250 ms / 1 ms reference window |
|---|---:|---:|---:|
| Complete camera frames/s | 3.897 | 3.922 | 3.946 |
| Mean JPEG bytes | 4,086.4 | 4,085.3 | 4,087.5 |
| Mean chunk transfer | 122.475 ms | 119.613 ms | 80.702 ms |
| p95 chunk transfer | 166.808 ms | 164.077 ms | 123.765 ms |
| IMU delivered Cube gap median/p95 | 100.010/111.998 ms | 100.005/112.006 ms | 100.006/113.977 ms |
| IMU sample age median/p95 | 8.831/14.855 ms | 7.853/14.850 ms | 7.864/15.847 ms |
| Motor speed valid X/Y/Z | 100/100/99.66% | 100/100/74.19% | 100/100/94.39% |
| Motor diagnostic valid X/Y/Z | 100/100/99.83% | 100/100/74.64% | 100/100/95.10%* |
| Selected receive traffic | 420.89 kb/s | 420.44 kb/s | about 420 kb/s |
| Read-query RTT median/p95 | 17.520/52.330 ms | 31.922/74.148 ms | not listed here |

*The reference diagnostic validity was X/Y 100%, Z 95.10%.

The candidate's `SENSOR_STATUS` counter deltas measured 246.26 and 246.77
read attempts/s per sensor, down from about 415/s on the 1 ms candidate. IMU
ready samples were 195.92 and 196.35/s, about 1.5–1.8% below the earlier
~199.4/s 1 ms reading; magnetometer ready samples were 77.04/s in both
windows. No bus errors or invalid sensor reads were counted.
The Ground Station still received gyro at about 9.8 Hz with unchanged
approximately 100 ms sample spacing and ~15 ms p95 age. The 4 ms candidate
therefore reduced redundant readiness polling without a detectable delivered
gyro regression in these two windows. Internal IMU-ready counts were about
2% below the configured 200 Hz ODR and should not be described as preserving
every internal sample.

Instrumented `observation_timing` reported 4,000 µs configured period,
`clock_fault=false`, and at the final status snapshot 93,926 starts, 537
skipped periods, 5,206 overruns, maximum lateness 19,682 µs, maximum total
observation duration 18,542 µs, maximum IMU read duration 16,844 µs, and
maximum magnetometer read duration 4,663 µs. These are cumulative since boot,
not counts limited to window 2. They show that a nominal 4 ms schedule is not
executed as a strict 250 Hz periodic loop under current task load.

The second window's Z speed validity fell to 74.19%, with Z p95 age 428.854
ms and maximum age 494.830 ms; diagnostic validity was 74.64%. This was below
the lowest of the four earlier 1 ms/250 ms Wi-Fi windows (79.05%), so the
candidate was rolled back under the freshness stop rule. Later per-wheel
counters show similarly poor Z reply ratios also occurred at 1 ms; they do not
establish that 4 ms caused the Z behavior. The lower internal IMU-ready count
is a separate small regression against the 1 ms observation and also means
the candidate does not yet satisfy the “preserve every available gyro sample”
criterion. The previous 250 ms-camera / 1 ms-observation application was
restored to `0x20000` only. Fresh rollback backup:

- `chat_outputs/telemetry-sensor-4ms-build-2026-12-06/pre-rollback-4ms-full-8MiB.bin`
- size 8,388,608 bytes; SHA-256
  `b0e78dd0e687d3943e1d8fdfea9a7941effdc48285f8ec6c4e8f340e49c65454`
- the backup app region matched the 4 ms candidate image SHA above.

Rollback image:
`chat_outputs/telemetry-sensor-4ms-build-2026-12-06/cube_adcs-250ms-reference.bin`,
1,191,248 bytes, SHA-256
`976bee4ec7eb9d59c9d8a6a8cc2b8e5e7914dcd57d208bfff366f8c2831d2d96`.
It was written with ESP32-S3 esptool v4.14.0 at `0x20000`, using `--verify`;
the subsequent independent `verify_flash` digest matched. No flash erase,
NVS write, bootloader write, or partition-table write was performed. The
source constant was returned to 1,000 µs; the experimental timing
instrumentation remains in the local source for later analysis, while the
currently flashed reference image predates that instrumentation.

Raw capture files and SHA-256:

- `chat_outputs/telemetry-sensor-4ms-wifi-1-2026-12-06.jsonl` —
  `c8ef44cbc4bfc744b6056c2cc3921cb1dea5a262dfb7cbb6c8db0d27f8e1efce`
- `chat_outputs/telemetry-sensor-4ms-wifi-2-2026-12-06.jsonl` —
  `8ae0eea4a78f4586a65e8770f47aacbca229afadbcd148ea889e17a0e7660762`

The two windows do not prove that the 4 ms poll caused the Z loss: Z was already
intermittent at 1 ms and varied widely in earlier trials. The 4 ms candidate
was rolled back because the second window fell below the observed 1 ms Z
validity range and the internal IMU-ready count was slightly lower. Camera
transfer does not show a consistent regression: the two 4 ms means were
119.6–122.5 ms, below the four initial 250 ms/1 ms Wi-Fi means of
136.1–138.9 ms but above one later 80.7 ms window. These captures show
substantial window-to-window variation; they cannot attribute that variation
to the sensor period. Continue from the verified 1 ms reference and investigate
CAN query/reply scheduling separately before another sensor-period trial.

Post-rollback verification on 2026-12-06:

- The requested Wi-Fi check used endpoint `192.168.4.1:5000` but recorded no
  received records in 60.188 s. Capture SHA-256:
  `28a6f461f34b9285a121efa207645a63ad3af8664711d2dfe466e251e1a549c3`.
  A read-only Windows `netsh wlan show interfaces` check reported the Wi-Fi
  adapter `State: disconnected`; the agent environment's Ethernet address was
  `192.168.1.234/24`, so this empty window is a network-link failure, not
  evidence of missing Cube telemetry.
- The goal's read-only USB fallback ran for 60.18 s. It received 228 complete
  camera frames (3.938 fps), 4,000-byte mean JPEGs, 123.413 ms mean and
  223.814 ms p95 chunk transfer. IMU Cube-gap median/p95 was
  100.002/105.023 ms, with 3.867/6.868 ms median/p95 age. X/Y motor speed
  validity was 100%; Z was 93.36% (534/572), with Z p95 age 393.843 ms and
  maximum 496.854 ms. All motor controller faults and modes were zero. Pack
  voltage ranged from 24.504 to 24.565 V, with no low or critical warning.
  This is a USB comparison, not a Wi-Fi result.
- USB Ground Station access reset the Cube during startup, consistent with the
  previously observed USB-UART chip reset behavior. The restored image booted
  into STANDBY and telemetry resumed; no motor command was sent.
- USB capture:
  `chat_outputs/telemetry-camera-250ms-post-4ms-rollback-usb-2026-12-06.jsonl`,
  SHA-256
  `74dfd740f621859a711c1d10a1f57c16f498bfe65f1051f84977a3fb1f483822`.
- After restoring the source period to 1,000 µs, the native build completed,
  CTest passed 82/82, Python unittest discovery passed 513 tests (88 skipped),
  Python byte-compilation passed for the telemetry watcher/tests, and
  `git diff --check` passed.

The first post-rollback Wi-Fi verification attempt occurred while Windows was
disconnected; it returned no records and was not a firmware regression. The
connection was restored and a valid capture followed, as recorded below.

Post-reconnect verification — 2026-12-06:

- Windows reconnected to the saved `Cube-ADCS-XCheck` profile at 99% signal
  and 150 Mb/s reported PHY rate. It received `192.168.4.2/24` with gateway
  `192.168.4.1`; Ethernet remained connected at `192.168.1.234/24`. WSL TCP
  connect to `192.168.4.1:5000` succeeded.
- The visible, read-only Ground Station capture lasted 60.224 s and recorded
  235 complete camera frames (3.924 fps), mean JPEG 4,091.8 bytes, mean/p95
  chunk transfer 81.231/123.791 ms, and first/last-chunk sample age
  median/p95 232.432/252.627 ms and 297.300/331.950 ms.
- IMU delivered 589 records (~9.78 Hz); Cube gap median/p95 was
  100.003/112.023 ms and sample age median/p95 7.867/15.865 ms. The sensor
  status counter rates were 414.88 IMU read attempts/s and 199.78 ready
  samples/s, plus 414.89 MAG attempts/s and 77.04 MAG samples/s, with no
  sensor bus errors or invalid samples.
- Motor speed validity was X/Y/Z 100/100/93.88%; corresponding p95 sample age
  was 102.866/105.858/277.841 ms, with a Z maximum of 495.868 ms. The first-
  to-last poll-stat delta was X/Y 9.89 queries/s with 100% accepted replies;
  Z 8.76 queries/s with 447/522 (85.6%) accepted, 71 timeouts, and 54 drained
  plus 7 unmatched frames. All three CAN buses reported zero receive errors
  and zero overflows in this window. This supports the earlier conclusion
  that Z is variable and bus-specific; it does not identify a physical cause.
- Pack voltage ranged 24.490–24.579 V (mean 24.538 V), with no low/critical
  warning. All controller modes and faults were zero. Selected application
  traffic was about 424.9 kb/s. Read-query RTT median/p95 was 30.625/81.600 ms.
- Raw capture:
  `chat_outputs/telemetry-camera-250ms-post-4ms-rollback-wifi-reconnect-2026-12-06.jsonl`,
  SHA-256
  `c574c77d2604b21f96da8966c5f13e6490b584071cb5c7117439e850da0df149`.
  It confirms the previously restored reference image is live over Wi-Fi.

### Z-bus poller evidence from existing captures

I compared first-to-last `MOTOR_DIAGNOSTICS.poll_stats` deltas across the
four 250 ms/1 ms Wi-Fi windows, the 350 ms window, both 4 ms windows, and the
post-rollback 1 ms USB window. X and Y each received about 9.87–9.90 queries/s
and every issued query had an accepted reply. Z behaved differently at both
sensor periods and on USB:

| Capture | Z queries/s | Replies accepted / queries | Z timeouts | Z drained / unmatched frames |
|---|---:|---:|---:|---:|
| 250 ms / 1 ms Wi-Fi 1 | 8.61 | 82.8% | 84 | 50 / 13 |
| 250 ms / 1 ms Wi-Fi 2 | 8.72 | 83.0% | 79 | 54 / 10 |
| 250 ms / 1 ms Wi-Fi 3 | 6.89 | 53.4% | 184 | 82 / 35 |
| 250 ms / 1 ms Wi-Fi 4 | 7.40 | 62.5% | 157 | 95 / 28 |
| 350 ms / 1 ms Wi-Fi | 4.77 | 32.4% | 191 | 75 / 29 |
| 250 ms / 4 ms Wi-Fi 1 | 9.02 | 90.3% | 45 | 34 / 9 |
| 250 ms / 4 ms Wi-Fi 2 | 6.93 | 58.4% | 165 | 89 / 24 |
| 250 ms / 1 ms USB after rollback | 7.98 | 72.6% | 122 | 85 / 13 |

All listed windows had zero CAN driver receive errors and zero RX overflows on
all three buses. The 4 ms Z results overlap the existing 1 ms range, and Z
degradation also appeared in the post-rollback USB capture. Therefore the
captures do not establish that the sensor observation period caused the Z
problem. They do establish that the issue is isolated to the Z poll path in
these runs, not to the shared Ground Station receive stream: X/Y query and
reply rates stayed stable while Z query opportunities and accepted replies
fell.

The current profile sets three separate buses, node 1 on each, host 0, a
100 ms query period, 75 ms reply timeout, and 100 ms timeout-retry delay. In
`components/adcs_runtime/src/tasks/motor_poll.cpp`, each bus is polled
independently. After a timeout the poller enters a quiet-drain state, discards
late frames while draining, then retries; frames that do not match a pending
node-to-host response are counted as unmatched. This behavior protects against
accepting a late response as the next sample. The Z-only drained/unmatched
counts are consistent with a delayed or mismatched response path, but do not
identify whether the cause is controller response timing, MCP2518FD/CAN
configuration, wiring, or task/driver scheduling. The next useful evidence is
timestamped per-bus query-to-reply latency plus late-frame timing, captured
without changing the 100 ms poll, 75 ms timeout, or retry behavior.

## Current iteration status

- Local telemetry branch: `feature/telemetry-latency-study`.
- Read-only baseline captures completed over both USB and the Cube hotspot on
  2026-12-06.
- The camera-only 250 ms candidate is now flashed and restored as the active
  image. It uses the X-only profile unchanged; no motor commands were sent.
- The 250 ms candidate doubled observed camera cadence from about 1.995 fps to
  about 3.8–3.95 fps. Across the four initial windows, gyro cadence and sample
  age stayed near baseline, and X/Y feedback stayed fresh. Z remained
  intermittent (roughly 79–96% valid across those windows), so the camera
  change is provisional rather than a fix for Z.
- A 350 ms candidate was tested for one 60-second window and rejected. Camera
  cadence was 2.798 fps, gyro remained steady, X/Y were fresh, but Z speed
  validity fell to 45.7% (397 reply timeouts) and MAG produced only one sample.
  This single window does not prove that the camera interval caused either
  failure; it is sufficient reason not to keep that candidate.
- After rollback, a 59.65-second read-only Wi-Fi capture confirmed the 250 ms
  image was active: 3.946 complete camera frames/s; IMU median/p95 Cube gap
  100.006/113.977 ms and median/p95 sample age 7.864/15.847 ms; X/Y speed
  valid 100%, Z 94.39%; X/Y diagnostic valid 100%, Z 95.10%. Z p95 speed sample
  age was 324.864 ms and maximum 477.757 ms. Magnetometer updates resumed at
  about 10 Hz. Battery stayed near 24.57 V with no warning/critical state and
  all reported controller modes/faults remained zero.
- In that post-rollback window, average JPEG size was 4,087.5 bytes and mean
  transfer time 80.702 ms (p95 123.765 ms); first-chunk camera sample age was
  224.061 ms median / 251.336 ms p95, and last-chunk age 295.370 / 328.184 ms.
  Selected receive rate was about 420 kb/s, approximately 0.28% of the reported
  150 Mb/s Wi-Fi PHY rate. JPEG payload alone was roughly 129 kb/s. The scene
  affects JPEG size, so the baseline's smaller ~2.1 kB frames are not a
  same-scene compression comparison.
- The post-rollback read-only capture is
  `chat_outputs/telemetry-camera-250ms-post-rollback-wifi-2026-12-06.jsonl`,
  SHA-256 `bd89c9745a658f875a35212790072327618227ab645cc41a1c748296f6502b9e`.
  Its raw selected receive traffic was about 420 kb/s, including camera
  chunks, against the Windows Wi-Fi link's reported 150 Mb/s PHY rate. That
  large margin indicates raw Wi-Fi bandwidth is not the limiting factor in
  this test; scheduling, capture/serialization, batching, or CAN response
  behavior are more plausible areas to instrument.
- The 350 ms current-image backup taken before rollback is
  `chat_outputs/telemetry-camera-350ms-build-2026-12-06/pre-rollback-current-8MiB.bin`,
  exactly 8,388,608 bytes, SHA-256
  `0186784441a2494a5e07837c1da92143904d4f6d61c90297d9fb9f67712c9ed8`.
  Its app region matched the 350 ms image (`17d8e478…82a77444`).
- The restored 250 ms image is
  `chat_outputs/telemetry-camera-250ms-build-2026-12-06/cube_adcs.bin`,
  1,191,248 bytes, SHA-256
  `976bee4ec7eb9d59c9d8a6a8cc2b8e5e7914dcd57d208bfff366f8c2831d2d96`.
  It was written only at `0x20000`; esptool write verification and an
  independent `verify-flash` digest check both passed. The earlier full-flash
  pre-write backup is
  `chat_outputs/telemetry-camera-250ms-build-2026-12-06/preflash-full-8MiB.bin`,
  SHA-256 `7211db58f3be9d11aaeffef660735ffe69c35c5a86983d3f384a80a389f7ad3f`.
- Source `camera_capture.cpp` remains at 250 ms and the observation-period
  constant is back at 1,000 µs. Timing instrumentation remains in the local
  source but is not in the currently flashed reference image. The most recent
  post-rollback Wi-Fi attempt had no records because Windows Wi-Fi was
  disconnected; the USB fallback is recorded above.
- Verification on the updated worktree: `.venv/bin/python -m unittest
  discover -s Tests -p 'test_*.py'` passed 513 tests (88 skipped);
  `python3 -m py_compile` passed for the telemetry logger and related tests;
  `git diff --check` passed. Native CTest had passed 82/82 earlier in this
  iteration; firmware changes since that run only set the camera wait back to
  the already-built and flashed 250 ms value.
- The 2026-12-06 tested-source checkpoint is preserved locally as commit
  `cddad30`, tag `Snapshot_6.12.26`, and a verified local Git bundle. The
  snapshot branch and tag have been pushed to `Simons-3/cube-adcs-2026`.
- The user has explicitly waived the earlier weekly token-percentage limit.
  Continue the telemetry investigation without that percentage stop condition.
- Next safe iteration: reconnect Windows to `Cube-ADCS-XCheck`, verify a live
  read-only TCP window, then analyze per-wheel CAN query/reply timing for Z
  before changing another rate. Keep motor polling at 100 ms and sensor ODRs
  unchanged. Do not retry the rejected 4 ms sensor period until the Z behavior
  is separately understood.

### Receive-integrity capture — 2026-12-06

The watcher was extended to count incoming protocol sequence gaps, camera
frame-ID gaps, incomplete frames at capture end, and missing chunk indices. A
first attempt exposed a summarizer bug because sequence-counter records were
grouped as full telemetry records. That partial log is preserved at
`chat_outputs/telemetry-camera-250ms-integrity-wifi-2026-12-06.jsonl` (SHA-256
`978d02527b1f1a67612e936fa40060f7f9ba609eabf43149b9f28b9279d322cc`); it is
not used for performance conclusions. A regression test now covers the
counter calculation and verifies sequence records are excluded from payload
statistics.

The corrected read-only 60.191-second capture is
`chat_outputs/telemetry-camera-250ms-integrity-wifi-2-2026-12-06.jsonl`, SHA-256
`005e49b5965c03b379f755e5873dafcd91562493f7f249c95affcc900b36c530`. It
observed 5,231 incoming messages with no sequence gaps or out-of-order/reset
events. All 236 observed camera frame IDs were consecutive; there were no
incomplete observed frames at capture end, missing chunk indices, or duplicate
chunks. This establishes that Wi-Fi/TMTC delivery and camera chunk assembly
were clean during this window; it does not rule out losses outside the capture.

The same window measured 3.944 complete camera frames/s, 4,078.8-byte mean
JPEG, 80.172 ms mean / 127.252 ms p95 chunk transfer, and first-chunk camera
age 231.339 ms median / 250.544 ms p95. Last-chunk age was 298.132 / 330.405
ms. IMU publication stayed at 588 samples in 60.191 s (~9.78 Hz); Cube sample
gap median/p95 was 100.006/113.998 ms and sample age median/p95 was
7.854/15.867 ms. Internal sensor counters recorded 199.71 ready IMU samples/s
and 77.03 MAG samples/s, with zero bus errors/invalid samples. Thus the active
250 ms camera / 1 ms observation configuration preserved delivered gyro
cadence and improved camera cadence versus the ~2 fps baseline.

X/Y motor speed and diagnostic validity were 588/588 (100%) each. Z speed and
diagnostic validity were 396/588 (67.35%); Z p95 sample age was 439.847 ms,
maximum 493.843 ms. This is materially worse than the immediately preceding
post-rollback 60.224 s Wi-Fi window (Z speed 93.88%). Motor-speed publication
cadence remained about 100 ms, and the camera stream had no missing chunks or
sequence gaps, so this run does not support a shared Wi-Fi bandwidth or camera
reassembly explanation for the Z degradation. Z remains variable and is not
considered adequate/solved. Keep the 100 ms motor poll and 1 ms sensor
observation cadence unchanged while investigating the per-bus Z query/reply
path; do not infer that the camera or sensor period caused this one-window
change.

The capture's measured read-query RTT was 20.728 ms median / 63.361 ms p95.
Selected message rates sum to about 424 kb/s, still far below the reported
150 Mb/s Wi-Fi PHY rate. A CBOR/binary protocol migration is therefore not
justified to address observed latency; the earlier 25.9% CBOR size estimate
remains an estimate and not a measured latency improvement. Retain the existing
NDJSON/TCP protocol and prioritize Z poller timing evidence. External protocol
references and implications are listed in the protocol-options section above.

The corrected watcher changes are covered by the targeted unit test. The full
Python suite passed 514 tests (88 skipped), `py_compile` passed for the watcher
and its test, and `git diff --check` passed. No firmware source or image changed
in this integrity-counter step; no flash or actuator command was issued.

### Motor-poller timing probe and verified telemetry candidate — 2026-12-06

The Z-bus investigation needed query-to-reply latency, but the first
instrumentation draft added five arrays to `MOTOR_DIAGNOSTICS`. Its frame
crossed the TMTC 1,024-byte limit, so the Ground Station lost normal telemetry
(about 0.85 IMU updates/s and 0.67 camera fps, with missing motor topics). That
candidate was rejected immediately. Its binary is preserved as
`chat_outputs/telemetry-z-reply-latency-build-2026-12-06/cube_adcs-motor-diagnostics-oversize.bin`,
SHA-256 `cc34864e30973c350422f9e03313e729f3afb3030e097add7aa6e7bf13e963b3`.
It is not the active firmware.

The Cube was restored to the known-good camera-250ms/X-only image
`chat_outputs/telemetry-camera-250ms-build-2026-12-06/cube_adcs.bin` (SHA-256
`976bee4ec7eb9d59c9d8a6a8cc2b8e5e7914dcd57d208bfff366f8c2831d2d96`) at
application offset `0x20000`; write and independent verification passed. A
fresh 60.196 s post-rollback Wi-Fi Ground Station window then confirmed
recovery: 5,195 received messages, no sequence gaps/out-of-order events, 235
complete frames at 3.936 fps, gyro 588 samples (~9.77 Hz), X/Y speed feedback
100%, and Z speed feedback 95.41%. The raw capture is
`chat_outputs/telemetry-post-rollback-wifi-verify-2026-12-06.jsonl`, SHA-256
recorded alongside that file below in the raw evidence ledger.

The fixed design leaves `MOTOR_DIAGNOSTICS` unchanged and emits a separate
read-only `MOTOR_POLL_TIMING` message at 1 Hz. Its largest observed serialized
record was 699 bytes (well below 1,024); maximum `MOTOR_DIAGNOSTICS` was 904
bytes, `SENSOR_STATUS` 908 bytes, and camera chunk records 909 bytes. The new
record includes cumulative per-wheel query/reply/timeout/error counters,
poller-observed reply count/sum/min/max/last, and CAN receive/drain/unmatched
counters. The timestamp measures when the poll owner processed an accepted
response after its query; it is not a hardware CAN timestamp. The Ground
Station now validates the message and shows per-axis mean/max reply latency and
poll outcomes under Cube Diagnostics. It also validates and displays the
existing observation-schedule/read-duration diagnostics in that tab. Neither
change sends or enables a motor command.

Before flashing, a fresh full-flash read was saved at
`chat_outputs/telemetry-z-reply-latency-build-2026-12-06/preflash-full-8MiB-v2.bin`;
it is exactly 8,388,608 bytes, SHA-256
`57bf751c7168f28db098c1a43a0b3c77feeeebb9e3a3a96c7dac487fd6b231be`. The
corrected candidate was built with ESP-IDF 6.1.1 from the existing X-only
profile; it did not alter controller/CAN setup, Y/Z output enable, the 100 ms
motor poll, its timeout/retry behavior, sensor ODR, or the 1 ms requested
observation period. Candidate image:
`chat_outputs/telemetry-z-reply-latency-build-2026-12-06/cube_adcs.bin`,
1,197,968 bytes, SHA-256
`4b63cfda0cffdab44ce04975bc70a4a0eaffd5bf03c2d64408d5d56610eea718`. It was
written only at `0x20000`; esptool write verification and an independent
`verify-flash` digest both passed. No blanket erase, NVS write, motor command,
or actuator output change occurred. After reset, Windows was reconnected to the
saved `Cube-ADCS-XCheck` hotspot profile; Ethernet remained connected.

Three 60-second normal Ground Station read-only windows then ran over
`192.168.4.1:5000`. They used only `GET_STATUS` / `GET_CAPABILITIES`; no
actuator, calibration, battery, or configuration-changing commands were sent.
All three had zero incoming sequence gaps/out-of-order events, zero missing or
duplicate camera chunks, and no incomplete observed frames at capture end.

| Measure | Wi-Fi window 1 | Wi-Fi window 2 | Wi-Fi window 3 |
|---|---:|---:|---:|
| Duration | 60.203 s | 60.161 s | 60.173 s |
| Complete camera frames / fps | 235 / 3.937 | 235 / 3.932 | 235 / 3.925 |
| Mean JPEG bytes | 4,087.5 | 4,086.8 | 4,086.6 |
| Mean / p95 chunk transfer | 82.708 / 125.642 ms | 78.022 / 125.148 ms | 79.513 / 125.399 ms |
| First-chunk sample-age median / p95 | 232.058 / 253.563 ms | 234.973 / 254.448 ms | 220.894 / 253.098 ms |
| IMU messages (~10 Hz) | 587 | 589 | 589 |
| IMU Cube-gap median / p95 | 100.004 / 113.013 ms | 100.019 / 110.456 ms | 100.006 / 110.999 ms |
| IMU sample-age median / p95 | 7.904 / 14.905 ms | 9.859 / 15.904 ms | 7.902 / 14.881 ms |
| Motor-speed valid X / Y / Z | 100 / 100 / 99.83% | 100 / 100 / 100% | 100 / 100 / 99.15% |
| Motor-speed sample-age p95 X / Y / Z | 93.890 / 93.886 / 167.884 ms | 107.695 / 107.900 / 119.902 ms | 96.889 / 96.889 / 203.907 ms |
| Poll replies accepted X / Y / Z | 582/582, 582/582, 543/564 | 585/585, 585/585, 563/575 | 581/581, 581/581, 520/553 |
| Z poll mean / max latency | 16.425 / 74.004 ms | 16.181 / 74.019 ms | 16.917 / 74.019 ms |
| Z query timeouts / decode errors | 18 / 3 | 11 / 1 | 31 / 2 |
| CAN driver RX errors / overflow, all buses | 0 / 0 | 0 / 0 | 0 / 0 |
| Read-query RTT median / p95 | 19.997 / 93.419 ms | 23.077 / 49.770 ms | 34.780 / 98.305 ms |

The latest observation counters show that a configured 1,000 µs period is not
an executed 1 kHz loop: per-window starts were 397.18, 397.77, and 396.62/s;
skipped periods were 584.95, 581.87, and 583.13/s, with 332–339 overruns/s.
Across each window, IMU reads accepted about 199.5 ready samples/s and MAG
about 77.0/s; neither had bus errors or invalid samples. Mean measured IMU
read duration was 568–574 µs. The loop checks both devices on each actual
start, while the 200 Hz IMU produces a ready sample on about half the ~397
checks/s. The separate 4 ms candidate previously reduced readiness attempts
and slightly missed the internal IMU sample rate, so do not adopt it. Retain
1 ms requested timing; the counters show its real execution cadence and
overruns explicitly.

Across the three windows, the 250 ms camera candidate retained the expected
~3.93 fps improvement over the ~1.99 fps 500 ms baseline, without worsening
delivered gyro cadence/age, X/Y feedback, or observed Z validity. The 1 Hz
timing frame added about 5.6 kb/s; total selected application traffic was
about 0.43 Mb/s, still only about 0.29% of the reported 150 Mb/s Wi-Fi PHY
rate. The normal NDJSON/TCP protocol remains appropriate; do not migrate to
CBOR or a binary camera stream on current evidence. The Z path still times
out some polls and can approach the 500 ms sample freshness boundary (one
window had a 491.893 ms maximum), so the probe improves diagnosis but does not
repair the underlying Z/CAN response issue. Do not change CAN timing or poll
frequency until the separate powered Y/Z checks and hardware diagnosis are
complete.

Raw evidence and SHA-256:

- Post-rollback recovery window:
  `chat_outputs/telemetry-post-rollback-wifi-verify-2026-12-06.jsonl` — SHA-256
  `509f4ee50c95448a5483a0e65ada6f9541fab31da90c3a39bc6d64d764fedc88`.
- Timing window 1:
  `chat_outputs/telemetry-z-poll-latency-wifi-1-2026-12-06.jsonl` —
  `0c15b81ce61e22f328e7726e6d596dc84dfd65f75b1d36adea4734baed282b6a`.
- Timing window 2:
  `chat_outputs/telemetry-z-poll-latency-wifi-2-2026-12-06.jsonl` —
  `59050c00e0240444b2f016c13fa58714ca6eba274316b8dd0f58e4a8b99591c0`.
- Timing window 3:
  `chat_outputs/telemetry-z-poll-latency-wifi-3-2026-12-06.jsonl` —
  `c1d1e995424aec80df73d2ff56af516ff8afc0c8a67ca2fbe8060a78c9342f7f`.
- Updated Ground Station validator/UI verification (15.163 s):
  `chat_outputs/telemetry-z-poll-latency-gs-verify-2026-12-06.jsonl` —
  `6d6b0131a0301ebdb26cc0347c5c3399274da8043d943989f8843d14956cba2f`.
  It received 15 `MOTOR_POLL_TIMING` and 15 `SENSOR_STATUS` records, 58
  complete frames at 3.937 fps, and no sequence or camera chunk gaps. X/Y/Z
  speed validity was 100% in this short window, though the maximum Z sample
  age was 498.856 ms; this reinforces that a high valid percentage alone does
  not eliminate intermittent long Z age.

The failed full Python discovery attempt used system Python 3.14 and could not
import `PIL` in `test_ground_station_telemetry_source`; the project `.venv`
resolves to that same system interpreter and was left untouched. Excluding
only that Pillow-dependent module, 514 Python tests passed (93 skipped).
Targeted telemetry tests passed 14/14, the native CTest suite passed 82/82,
Python compile checks passed, and `git diff --check` passed. No GitHub update,
commit, tag change, or worktree reset was made.
