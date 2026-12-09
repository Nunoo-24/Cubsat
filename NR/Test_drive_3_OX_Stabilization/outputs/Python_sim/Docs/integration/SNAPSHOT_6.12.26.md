# Snapshot 6.12.26

This is the earlier December 6 X-check note, retained as dated history. It
does not describe the later all-axis manual-control snapshot. Use
[`../../HANDOFF.md`](../../HANDOFF.md) for current implementation/status and
[`COMMISSIONING_KANBAN.md`](COMMISSIONING_KANBAN.md) for remaining work. Its
binary and raw captures stay local and are excluded from the public snapshot.

This snapshot preserves the working Ground Station and Cube firmware source
after the supervised X-axis motor check completed on 2026-12-06. It is a
source checkpoint; it does not claim that Y or Z powered checks are complete.

## Verified state

- The Ground Station target and independently measured RPM traces were visible
  together in the Control tab, as confirmed by the operator.
- Three consecutive supervised X-only runs used +1,200 RPM for 1.0 second.
  The measured peaks were approximately 1,198.20, 1,200.42, and 1,207.51 RPM.
- All three runs stopped and were confirmed settled from fresh measured
  feedback in 2.16, 2.13, and 2.10 seconds. The operator confirmed X moved and
  Y/Z did not move.
- The Ground Station heartbeat/ACK-backlog fix and Cube feedback validation
  changes are included in this source checkpoint. The command lease, stale
  feedback handling, mode/fault checks, RPM bounds, and measured STOP
  confirmation remain in place.

## Firmware and evidence

- Flashed app image: `cube_adcs-target-feedback-2026-12-06.bin`
- App SHA-256: `9b8c55eece882b9982c3ff7eed24b468db33b759d877dbe6c1799d8d934072a9`
- Flash offset: `0x20000`; only the application region was written.
- Verified pre-flash full-flash backup: 8,388,608 bytes,
  SHA-256 `c44ef0f76d449e8aa8d8057bbcbc592cbcc80ef89a18075b1bb12f33d910363e`.
- Firmware image, full-flash backup, and raw run captures are preserved in
  the local ignored `chat_outputs/x-1200-snapshot-race-fix-build-2026-12-06/`
  directory. Their capture hashes and run details are recorded in
  `USB_MOTOR_CHECK_PROGRESS.md`.
- No screenshot was saved. The operator confirmed that both plot traces were
  visible during the successful runs.

## Checks

- `.venv/bin/python -m unittest Tests.test_wheel_rpm_heartbeat Tests.test_timed_motor_run`
  — 30 passed.
- `PYTHONPATH=Tests:. .venv/bin/python -m unittest Tests.test_control_commands`
  — 45 passed, 2 skipped.
- `git diff --check` passed, with only the documented CRLF normalization
  warning for `Cube_Firmware/dependencies.lock`.

## Remaining work

The powered Y and Z checks are planned for a later supervised session. The
3,000 RPM project test ceiling is not verified as a controller-side hardware
clamp. Current/torque values that were previously guessed remain provisional.

The next development objective is read-only telemetry optimization. Preserve
gyro quality first, improve camera update rate modestly, then balance motor
feedback; magnetometer and accelerometer bandwidth are lower priority. Measure
end-to-end age, jitter, loss and UI latency before changing rates or protocol.
