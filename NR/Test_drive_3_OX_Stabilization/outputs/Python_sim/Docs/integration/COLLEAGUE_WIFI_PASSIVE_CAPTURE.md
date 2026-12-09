# Colleague Cube Wi-Fi diagnostics capture

This procedure records the colleague firmware's documented HTTP diagnostics
without sending motor commands. It is a bounded host-side sampler of the Cube's
read-only `GET /info` and `GET /log` endpoints. It is not a packet sniffer, a
CAN analyzer, or a way to inspect firmware-internal function calls.

## What it captures

`tools/cubo_http_capture.py` polls the existing read-only adapter for sanitized
`/info` fields and allowlisted `/log` lines. Each JSONL row includes a UTC
timestamp, monotonic timestamp, sample number, requested paths, and either the
sanitized response or the exception class. Output is created as a new file
with owner-only permissions; an existing path is never overwritten. Raw HTTP
bodies and credential-like fields are deliberately not saved.

The legacy `/log` endpoint has historically exposed selected CAN status,
battery, camera counters, and gyro-bias diagnostics. It has not been shown to
provide raw IMU samples, JPEG image bytes, per-motor speed/current samples, or
the raw CAN frames sent by another client. Empty or absent fields are
unavailable evidence, not zero readings.

## Optional one-frame controller read query

After the AP/HTTP path is working, `tools/cubo_moteus_readonly_probe.py` can
send one fixed moteus diagnostics read query through exactly one documented
bridge port and save the raw TCP reply. It has no argument for arbitrary CAN
IDs or payloads. The fixed request is generated from the source-tested
`motor_transport::query_diagnostics(node=1, host=0)` encoder: extended CAN ID
`0x8001` (decimal `32769`), payload
`11 00 1d 02 11 0f 1e 03 1e 0d 1d 0a`. It requests mode, velocity, fault,
current, voltage, and temperature registers; it does not write a motor setpoint.

The text line sent to the bridge is `can send 32769 11001d02110f1e031e0d1d0a`.
One live run on 2026-12-04 sent this exact line to port 5560 while the operator
confirmed the Cube idle. The bridge returned only `OK\n` (3 bytes), which
confirms text-command acceptance but not a CAN frame or moteus reply. The query
has not established the bridge's receive-frame response contract. The probe
now labels an exact `OK` as `bridge_ack_only` and other bytes as
`reply_bytes_unclassified`; neither result means a controller reply was
verified. It preserves the raw response bytes as base64 in a new owner-only
JSONL file.

Bridge connection can transfer CAN-bus ownership and change the Cube's control
state, so the script requires `--acknowledge-bridge-ownership` and must be used
only with the Cube idle. Run one port at a time; the fixed query does not start,
stop, or repeat a motor pulse.

Example, after Windows is actually connected to the Cube AP:

```bash
.venv/bin/python tools/cubo_moteus_readonly_probe.py \
  --host 192.168.4.1 \
  --cube-port 5560 \
  --timeout 2 \
  --log chat_outputs/usb-single-pulse-evidence/colleague-can-query-5560-YYYY-MM-DD-RUN.jsonl \
  --acknowledge-bridge-ownership
```

Use a unique log name for every run. The source-level encoder has host tests.
The 2026-12-04 run did not produce a controller response, so do not treat it as
proof of node 1 or use it to authorize a pulse. Do not send the historical
current command until the bridge receive path and controller response are
verified.

## Run from WSL

1. Confirm the Cube is running the colleague firmware and that its documented
   Wi-Fi network is available. Join that network from Windows and obtain the
   password from the project owner. The supplied package README documents the
   `EVOLEO@<NAME>` network pattern and `192.168.4.1` status-page address; use
   the actual address shown by the firmware/network if it differs.
2. In Ubuntu WSL, go to the repository root:

   ```bash
   cd <snapshot-root>
   ```

3. Use a new log filename for every run. Example:

   ```bash
   .venv/bin/python tools/cubo_http_capture.py \
     --host 192.168.4.1 \
     --samples 10 \
     --interval 1 \
     --timeout 4 \
     --log chat_outputs/usb-single-pulse-evidence/colleague-wifi-http-2026-12-03-01.jsonl
   ```

   In WSL, the existing adapter uses the Windows PowerShell HTTP bridge when
   available. It restricts the host input and sanitizes `/info` and `/log`
   before returning response data to Python. The command performs 10 snapshots
   of both endpoints, approximately one second apart. Each request is bounded
   by the timeout. The program stops after the requested sample count.

4. Confirm the final summary reports successful samples. Inspect the JSONL
   file without editing it. A successful sample proves only that the HTTP GETs
   returned a response that the adapter accepted. Failed samples record the
   exception type without copying response text into the log.

## Troubleshooting

- **PowerShell bridge unavailable:** confirm WSL can run `powershell.exe` and
  Windows interop is enabled. Run the same script from Windows Python only if
  its environment has the project dependencies; otherwise restore WSL/Windows
  interop rather than installing packages globally.
- **Timeout or connection refused:** verify Windows is joined to the Cube's
  actual Wi-Fi network, verify the Cube IP in Windows, and try that address as
  `--host`. WSL direct networking has previously differed from Windows reachability.
- **`FileExistsError`:** choose a new `--log` filename. The tool intentionally
  refuses to replace earlier evidence.
- **No safe log lines:** the endpoint may be reachable while its response
  contains no lines in the current allowlist. Preserve the result and inspect
  the endpoint with the Ground Station's sanitized read-only view; do not
  broaden logging to credentials or unreviewed content automatically.
- **No motor values:** this endpoint is not a motor telemetry stream. Do not
  interpret that as zero speed/current or use it to authorize a pulse.

## Motor-command visibility limits

This capture records only requests made by this tool and the sanitized HTTP
responses it receives. It does not observe Wi-Fi traffic from another client,
the firmware's internal CAN calls, or motor controller replies unless the
firmware explicitly publishes them in `/log`. The separate TCP ports 5560,
5561, and 5562 are raw-CAN bridges. Do not point this tool at them. The generic
TCP capture proxy can forward arbitrary CAN bytes and can transfer bus
ownership; it is not the harmless HTTP probe described here. If raw CAN frame
visibility is required, use source-level instrumentation or a correctly wired
CAN-FD analyzer in listen-only mode after its electrical connection is
verified.

Before any physical pulse, follow the hardware gates in
`USB_SINGLE_MOTOR_PULSE_PROGRESS.md`: verify a fresh full-flash backup, confirm
the exact firmware and interface, obtain operator readiness and wheel
clearance, display a countdown, and test one motor only. This read-only HTTP
capture does not satisfy those gates.
