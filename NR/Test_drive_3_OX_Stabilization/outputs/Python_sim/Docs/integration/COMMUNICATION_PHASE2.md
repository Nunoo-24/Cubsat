# Phase 2 — Communication and data availability

24 November 2026. Baseline: phase 1 merge `fd4a069`.

## Scope

The Ground Station (GS) uses the common TCP/NDJSON codec for both sending and
receiving. ACK and SYSTEM_STATUS have their required application fields
validated before updating the current state. The adopted firmware interface is
still ICD 0.4: GET_STATUS is its only accepted command. ICD 0.5 remains a
simulator-facing draft. This phase adds no physical motion authority, new wire
messages, board configuration or fabricated feedback.

## Reproducible software acceptance

| Test | Evidence category | Expected result |
| --- | --- | --- |
| GS application and common codec regressions | Local/offline | Valid status and ACK, rejected invalid application data, capability and availability handling |
| `test_ground_station_network.py` | Actual GUI + simulator TCP | Legacy and full telemetry, status during attitude dropout, stale/recovery, manual reconnect, capabilities |
| `control.runtime_tcp` | C++ host runtime TCP/codec | Existing C8 transport regression |
| `control.runtime_ground_station` | Actual GUI + C++ C8 host TCP | Read-only status, negative discovery ACKs, absent attitude/actuator data and reconnect |

Network tests are opt-in, and should not silently pass when network access
or a display is unavailable. To reproduce the simulator GUI checks in an
environment with a Tk display and loopback sockets, set
`ADCS_NETWORK_TESTS=1` and run:

```text
python -B -m unittest discover -s Tests -p "test_ground_station*.py" -v
```

After the host build in [BUILDING.md](../firmware/BUILDING.md), set
`ADCS_GS_TCP_TESTS=1` and run CTest selecting
`control.runtime_ground_station`. Both CI jobs run the opt-in checks with
an explicit virtual Tk display. Host C8 has no producers; its success is
not a calibration or physical-link result.

## Prior physical USB evidence (23 November 2026)

The untracked bench variant and USB-to-TCP bridge produced a recorded test
with 10 GET_STATUS transactions, all ACK accepted and all SYSTEM_STATUS
mode STANDBY. Reported uptime advanced from 43113 to 53392 ms, and the
test log reports a successful manual TCP reconnection. The log's SHA-256
is `465765dffa889b6f5bc0311f3796debfaa206bea21a1713c3fac0be8457c13f7`.
Original local evidence:
`chat_outputs/bench_20261123/attitude-usb-connection-test.log`.
The accompanying bench record identifies a locally flashed diagnostic
image, not the tracked C8 network image. This is physical USB bench evidence;
it does not prove Wi-Fi operation or full attitude telemetry.

## Outstanding physical acceptance

- Identify which exact board image/profile is running; preserve the current
  firmware and configuration unless a reviewed board change is required.
- Confirm the kit is connected and in the observational, non-actuating
  configuration. No motor writes are part of communication commissioning.
- Validate board association and addressing on the intended local network,
  then perform GET_STATUS through the normal GS connection, record ACK
  and status, disconnect/reconnect, and confirm actual data availability.
- Record image/version, link type, sample provenance and timing separately
  from simulator and host tests. Do not substitute USB bridge evidence for
  Wi-Fi evidence, or inferred values for missing wheel/sensor data.

The physical gate remains open until new board/network evidence is
available. Sensor/calibration acceptance (phase 3) follows that gate.
