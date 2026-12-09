# Colleague demo: information needed and live observation plan

> This is a dated investigation of the colleague's separate prebuilt demo. It
> is not the current project Cube firmware. The project Ground Station now
> controls through Wi-Fi/TCP TMTC. The operator later reported that X, Y, and Z
> each physically moved under project manual control; the third encountered a
> current-threshold block, so do not mark every axis test as a clean pass. Z
> telemetry gaps remain an open reliability issue. Current status is in
> [`../../HANDOFF.md`](../../HANDOFF.md).

## Purpose

Establish, from evidence, what the ESP32-S3 colleague demo actually provides
for observing and eventually controlling the three moteus motors. The supplied
package has prebuilt binaries but no firmware source. The generic PDF is design
example material; it is not proof that the demo implements those exact paths.

This procedure separates passive/read-only observations from any future motor
movement. The observer created for this work sends one documented application
`PING` to start/identify the WebSocket session. It sends no motor setpoint,
mode, stop, buzzer, camera-stream or raw CAN command.

## Evidence classes

Use these labels in notes and conclusions:

1. **Package fact** — directly present in the supplied README, batch file,
   binary hash manifest, or PDF.
2. **Static binary clue** — a string or disassembly clue; indicates compiled
   text/code may exist, but does not prove a feature works.
3. **Live observation** — response, record, ACK, or behavior captured from the
   actual Cube while the demo runs.
4. **Physical observation** — operator sees/hears a behavior on the assembled
   Cube. Keep the operator report separate from telemetry.
5. **Inference / unknown** — reasoned interpretation, clearly labelled and
   never promoted to a confirmed capability without additional evidence.

## Big questions, narrowed down

### A. What does “working” mean for this investigation?

- **Broad goal:** identify the demonstrator's real command/feedback path and
  determine what can be reused to implement reliable motor control in our own
  Cube firmware and Ground Station.
- **Questions to settle:**
  - Is the immediate goal only to recover telemetry and command semantics, or
    also to reproduce a physical movement later?
  - Which outputs must be available to our Ground Station: target RPM,
    measured RPM, torque/current, voltage, temperatures, fault, controller
    mode, freshness, and stop/coast-down?
  - What evidence is enough to call each path verified: ACK, decoded live
    telemetry, controller response, or a separately supervised physical run?
- **Current boundary:** this discovery probe is read-only. Any later movement
  requires a separate, named, supervised test plan and countdown.

### B. Which firmware and network service are actually running?

- **Broad goal:** identify the running app and exact Cube endpoint, not merely
  the firmware folder's name.
- **Questions:**
  - Does `/info` report application version `65b2a8f`, ESP-IDF version, IP,
    uptime, and Wi-Fi RSSI?
  - Is the Cube AP named `EVOLEO@<NAME>` and is the status page at
    `http://192.168.4.1/`?
  - Does `/ws` accept a WebSocket upgrade and return a telemetry stream after
    a `CBC1 PING`?
  - What are the actual current TCP services and ports? The recovered page
    identifies `/ws`, and recovered binary strings point to raw-CAN bridges on
    ports 5560, 5561, and 5562; verify reachability without sending bridge
    payloads.
- **Known package facts:** supplied README names version `65b2a8f`, build date
  2026-11-23 12:10, ESP32-S3 8 MB, and four images at offsets 0x0, 0x8000,
  0xf000, 0x20000. It says the AP uses `EVOLEO@<NAME>` and the page is
  `http://192.168.4.1`.
- **Live status at start of this work:** this WSL environment cannot currently
  access `/dev/ttyACM0`; Windows interop also failed with a WSL vsock error.
  Thus firmware identity and the Cube AP have not been rechecked live in this
  run.

### C. How does a PC command reach each motor?

- **Broad goal:** map the complete host-to-controller path and separate the
  web UI protocol from the CAN protocol.
- **Host-to-Cube questions:**
  - What does the demo browser send on WebSocket connect?
  - What exact command frame encodes mode, wheel selection, setpoint, sequence
    number, and units?
  - How often does the browser refresh a nonzero command?
  - What does an ACK prove, and how are rejected commands represented?
  - Does HTTP `/info`, `/log`, or the WebSocket publish the same state?
- **Cube-to-moteus questions:**
  - Which bridge/interface is assigned to X, Y, and Z?
  - What node ID is used on each bus?
  - What CAN-FD ID and payload encodings implement stop, velocity, torque,
    query, and diagnostics?
  - Which component owns a CAN bus while Cube firmware or a PC bridge is
    active? Does opening a TCP bridge transfer ownership or change the control
    mode?
- **Current evidence:** the recovered web page indicates WebSocket
  `ws://192.168.4.1/ws`, `CBC1` commands, `CBA1` ACKs and `CBTM` telemetry.
  These were recovered from page code for the demo. This is stronger than
  binary strings, but the live protocol must be revalidated against this
  packaged image.
- **Hard limit:** a WebSocket observer sees only what the Cube sends to that
  observer. It does not see internal CAN frames, nor other clients' commands.
  The raw-CAN TCP bridge is an active bus interface, not a passive CAN tap.

### D. What physical motor/controller configuration is required?

- **Broad goal:** bind logical axes to physical electrical paths and controller
  identities.
- **Questions, from system to component:**
  1. Which Cube board revision and motor-controller model/firmware are fitted?
  2. How many MCP2518FD Click modules are physically connected?
  3. What are the verified SPI SCK/MISO/MOSI, each CS and INT pin, reset/enable
     pins, and shared-bus arrangement?
  4. What oscillator/jumper is on each Click? The user previously reported
     Right=40 MHz and Left=20 MHz; this needs a per-module inventory.
  5. Which logical wheel is attached to each module/controller? Confirm X, Y,
     and Z independently.
  6. What moteus node ID is stored on each controller? Do not assume node 1
     merely because runtime text says it.
  7. Are CAN-H/CAN-L polarity, reference ground, bus topology and termination
     correct? How many 120-ohm terminations are physically present?
  8. What arbitration and CAN-FD data bitrates, BRS, sample points and
     controller transceiver settings are used?
- **Known generic reference:** official moteus documentation describes CAN-FD
  with 1 Mbit/s nominal and 5 Mbit/s data rate by default. It does not prove
  this Cube's clock source, wiring, termination, per-controller node IDs or
  active configuration.
- **Known conflict to resolve:** prior recovered demo boot logs reported three
  buses at CS GPIO2/3/4, while the supplied board drawing reports one
  MCP2518FD at CS GPIO3 / INT GPIO4 and assigns GPIO2 to buzzer. Treat the live
  assembled board and its authoritative schematic as required evidence.

### E. What does the controller do with each command?

- **Broad goal:** recover the behavior and guards that make a command safe and
  repeatable, without assuming the generic PDF is installed source.
- **Questions:**
  - Which moteus control mode and registers are used for velocity vs torque?
  - What are the external command units and conversion into moteus units?
  - What independent velocity, acceleration, torque/current and voltage limits
    are configured in each controller? Which are factory defaults, which are
    saved values, and which are just browser slider limits?
  - What refresh/deadman/watchdog interval is configured? What happens on a
    stale browser link, malformed packet, controller timeout, or missing CAN
    reply?
  - Does `STOP` mean a zero setpoint, moteus mode 0, brake, or another action?
    How is measured coast-down distinguished from a stop ACK?
  - Are outputs inhibited after battery warning/critical or a fault? What
    latches and what action clears each latch?
- **Unknowns that the WebSocket probe cannot resolve alone:** onboard function
  calls, exact CAN frames, controller NVM configuration, internal watchdog
  implementation, and whether every string-identified service works. These
  require source, a documented internal log/telemetry field, controller-side
  readback, or a listen-only CAN-FD analyzer with verified electrical setup.

### F. What is measured, and how trustworthy/fresh is it?

- **Broad goal:** distinguish commands and ACKs from independent controller
  feedback.
- **Questions:**
  - Does each record contain actual measured shaft speed, and what are the
    units and conversion to RPM?
  - What fields are sampled from each controller: mode, fault, torque, Q
    current, voltage, motor/board temperature?
  - Is each axis marked valid? If no validity bit exists, how are missing
    replies distinguished from zeros or repeated stale values?
  - What are stream rate, sequence/timestamp behavior, maximum sample age,
    dropped-frame counters and bus errors?
  - During idle and after a later authorized movement, do raw measurements
    align with the physical wheel and independent controller readback?
- **Known recovered layout:** `CBTM` was described as a 420-byte record, about
  25 Hz, with pack voltage near offset 132, control/link/wheel mode near
  152–156, three 32-byte wheel records starting at 172, and CAN counters near
  268–276. The old page code reportedly converts velocity in revolutions/s
  to RPM by multiplying by 60. The new observer stores these windows as raw
  hex and saves full records; it deliberately does not invent field widths or
  validity semantics.

### G. What is missing to implement this in our own USB firmware?

- **Broad goal:** translate validated demo behavior into our Cube's separate
  USB/TMTC architecture.
- **Questions:**
  - Which behaviors should match the demo, and which safety rules should be
    stronger or intentionally different?
  - What is the verified board profile and per-axis CAN route?
  - Which telemetry fields and freshness flags must our protocol publish?
  - How will our Cube enforce output limits and stop on stale feedback/link?
  - How will the GS represent target separately from measured RPM, controller
    mode/fault, age, and stop confirmation?
  - What native regression cases, build, backup, flash, and physical evidence
    establish that our USB path works independently from the Wi-Fi demo?
- **Current boundary:** successful colleague-demo Wi-Fi behavior is evidence
  about the colleague firmware only. It is not proof that the current USB
  firmware has the same command path or configuration.

## Probe made for this work

`tools/cubo_demo_observer.py` opens the demo's WebSocket, performs the RFC6455
upgrade, sends one 32-byte `CBC1` PING, and captures incoming server messages
for a bounded duration. For each message it stores UTC and monotonic time,
opcode, size, prefix, SHA-256 and exact payload as base64. For 420-byte `CBTM`
messages it also stores the known offset regions as raw hex. It refuses to
overwrite logs and creates new files with mode 0600.

It does **not**:

- send a motor, mode, stop, buzzer, camera, or CAN command;
- open the raw-CAN bridge;
- observe another browser's WebSocket commands;
- inspect firmware-internal CAN frames or prove a controller reply;
- decode fields whose widths/validity have not been independently verified.

Example after the Cube AP is reachable from WSL:

```bash
cd <snapshot-root>
./.venv/bin/python tools/cubo_demo_observer.py \
  --url ws://192.168.4.1/ws \
  --duration 60 \
  --log chat_outputs/demo-probe-2026-12-05/session-01.jsonl
```

If WSL cannot route to the Cube AP directly, inspect and use the existing
Windows-to-WSL relay in `tools/wsl_cube_wifi_relay.ps1` with a loopback listener
forwarding TCP port 80. The relay transports bytes; it does not decode or
sanitize WebSocket messages. Use a URL pointing to that loopback listener and
retain the default `/ws` path. Do not start a relay to ports 5560–5562 for this
observer.

In parallel, collect safe HTTP diagnostics using the existing
`tools/cubo_http_capture.py`; it requests only `/info` and `/log`. Do not use
`tools/cubo_tcp_capture_proxy.py` as a passive sniffer: it forwards arbitrary
raw-CAN bytes and may transfer bus ownership.

## Safe launch prerequisites for the packaged demo

The WSL host session at the time this note was prepared could not access
`/dev/ttyACM0`, and Windows interop failed with
`UtilBindVsockAnyPort: socket failed 1`. No flash was attempted.

Before a later launch/switch to the demo:

1. Confirm the Cube appears in Windows `usbipd list` as the Espressif
   `303a:1001` device and is Attached to WSL; confirm Ubuntu has both the same
   `lsusb` device and a `/dev/ttyACM*` port.
2. Close the Ground Station/serial monitor so esptool owns the port.
3. Read the **entire 8 MiB flash** to a new file, verify exact size
   8,388,608 bytes and calculate SHA-256. Keep it as a rollback artifact.
4. Verify the four package hashes against the included manifest. The verified
   values are recorded in the sibling package's `firmware/SHA256SUMS.txt`.
5. Flash only the four documented images at 0x0, 0x8000, 0xf000 and 0x20000.
   Do not run erase-flash or write to 0x9000; the README says NVS contains
   Cube name, mounting, gains and battery threshold.
6. Confirm the rebooted app/version and AP, then verify HTTP `/info`, `/log`,
   and WebSocket telemetry before concluding the demo is live.
7. Leave all movement controls untouched during this discovery capture.

If any prerequisite is missing, keep the current firmware unchanged and
continue with static package review and probe development.

## Research references

- [moteus CAN protocol](https://mjbots.github.io/moteus/protocol/can/) —
  official CAN-FD frame format and documented default 1 Mbit/s / 5 Mbit/s
  nominal/data rates.
- [moteus register reference](https://mjbots.github.io/moteus/protocol/registers/) —
  official register meanings, including mode, measured velocity and watchdog.
- [moteus timeout mode 11](https://mjbots.github.io/moteus/troubleshooting/timeout-mode-11/) —
  official watchdog behavior background.
- [moteus software installation](https://mjbots.github.io/moteus/guides/software-installation/) —
  official `moteus_tool` and `tview` tools overview.

These are references for moteus generally, not proof of the Cube demo's exact
configuration.

## Results record

Append each run to this document or a dated follow-up with: demo firmware
identity, AP/IP, probe command and log SHA-256, HTTP result, WebSocket upgrade,
message count/rate/prefixes, record sizes, stream gaps, decoded vs raw-only
fields, and every failed step. Keep operator observations separate from raw
telemetry. Do not label PING or an HTTP success as a motor-controller response.

### Demo reboot and restored controller telemetry — 2026-12-05 20:02 UTC

- After the earlier raw bridge query left the application in MANUAL with CAN
  transmit-queue errors, an HTTP `POST /reiniciar` returned HTTP 200 with
  `ok: restarting`. The first poll during reboot timed out. A later live check
  recovered the Cube without another flash: WSL sees Espressif USB
  `303a:1001` at `/dev/ttyACM0`; Windows Wi-Fi is connected to the Cube's
  2.4 GHz AP; `/info` returns HTTP 200 and identifies `65b2a8f`, ESP-IDF
  v6.1, factory partition, `192.168.4.1`, and one WebSocket client. The
  previously open browser page reconnected (`ws:1`). This HTTP reboot did not
  erase flash or touch NVS.
- The operator confirmed the charged battery is physically connected and on.
  The new 15-second WebSocket capture independently reports pack voltage
  24.672–24.685 V (about 4.112–4.114 V/cell average for 6S), 93.71–93.87%,
  battery limit 22.2 V, and no low-battery flag. `battery_voltage_raw_v` is
  0.0 even while the scaled pack reading is stable; treat that raw/scaled
  distinction as an unresolved telemetry-field meaning, not as evidence of
  absent battery. The six controller bus-voltage readings are around 24.53–
  24.73 V. Do not discharge the battery to investigate this field.
- Capture `chat_outputs/demo-probe-2026-12-05/ws-post-restart-15s.jsonl`
  (SHA-256
  `62d52f4b2e9d9cfd24dbc1f145326f1c83b06d7020be4d606553d78050134049`)
  contains 375 decoded 420-byte CBTM frames at 25.14 Hz, maximum inter-frame
  gap 0.276 s, 90 successful CBA1 acknowledgements, and 149 camera frames.
  The observer sent only its one PING. Zero-valued SET_PWM ACKs in the capture
  came from the already-open browser page, not from the observer; no nonzero
  target or movement command was sent in this capture.
- Across all 375 CBTM frames, CAN TX rose 47,184→51,663 and RX 47,181→51,660;
  CAN drop stayed 0. All three controller slots continuously reported moteus
  mode 10 (position), fault 0, approximately 24.5–24.7 V bus voltage, and
  measured speed centered near zero (X −1.32…+1.44 RPM, Y −1.67…+1.50 RPM,
  Z −2.41…+1.72 RPM). This is live evidence of healthy idle feedback for all
  three wheel slots at capture time. It does not by itself prove a nonzero
  command, physical mapping, or stop/coast-down behavior.
- Five `/info` + `/log` HTTP samples all succeeded. Capture
  `chat_outputs/demo-probe-2026-12-05/http-post-restart-5.jsonl` has SHA-256
  `074ef5f27474c77c2b8975acab280427b46bc56513bc9e62520003fd00bf62c9`.
  Runtime log snippets show gyro calibration and camera processing; the
  captured live telemetry had no CAN drops or controller faults.
- The firmware/page mode fields remained `(internal_mode=4, link_mode=2,
  wheel_mode_raw=256)`. Static served JavaScript labels internal mode 4 as
  `MANUAL`, link mode 2 as `MANUAL`, and the default wheel mode as velocity.
  All command values in CBTM remained zero. Thus MANUAL identifies the
  selected control mode, not a nonzero motor request. The CBTM command fields
  are in control-mode units, not normalized frontend floats. Page
  source gives `WHEEL_MAX_RPM=6000`; its manual path normalizes an RPM value by
  that scale before `SET_PWM`. The intended 600–3,000 RPM targets therefore
  map to 0.1–0.5 only if this current page scaling remains unchanged; this is
  a UI conversion, not a verified independent controller speed cap.
- The earlier port-5560/5561/5562 probes returned `ERR tx full` and left an
  error-passive CAN state. No repeated raw bridge probes were made after the
  reboot. The recovered CAN RX/TX counters show the runtime telemetry path is
  now receiving controller replies again. The bridge's exact command/response
  behavior and whether its query issue was transient remain unresolved.
- No wheel was commanded to move during this checkpoint. The ramp still
  requires the operator to confirm they are beside the Cube, the wheels are
  clear, and they are ready for X at 600 RPM for 0.5 s. Preserve the active
  Wi-Fi page and collect raw telemetry during each step before proceeding.

### First X velocity pulse on the live demo page — 2026-12-05 20:17 UTC

- The operator confirmed they were beside the Cube and requested a small X
  pulse. The live page showed all three setpoints zero, battery 24.54 V, and
  the camera stream at about 10 fps. A longer WebSocket capture was already
  running before the movement, so it includes baseline, command acknowledgments,
  measured response, STOP, and settling.
- The visible X `+` step was clicked once from zero. By the page code this
  increases the velocity value by `WHEEL_MAX_RPM / 10 = 600 RPM`; the visible
  STOP button was clicked 602 ms later. This GUI timing was longer than the
  requested nominal 0.5 s because of the screen automation click delays. The
  Cube accepted `SET_WHEEL_MODES` sequence 10024, `SET_MODE` sequence 10025,
  `SET_PWM` sequences 10026/10027/10029/10030, STOP sequence 10031 and
  `SET_MODE` sequence 10032; every captured status was 0. The independent
  observer's own PINGs account for the unrelated command-1 acknowledgments.
  The observer did not send any movement or stop command.
- CBTM's command field at offset 76 reported `10.0` in velocity mode. The live
  page labels this field `Command sent` and multiplies it by 60 to display RPM,
  so it represents 10 rev/s = 600 RPM. Correction to an earlier observer
  decoder: the key name `normalized_wheel_command` was wrong; offset 76 is not
  the browser's normalized float. `tools/cubo_demo_observer.py` now reports
  the raw per-wheel command value and its mode-dependent units/derived RPM.
  The preserved raw frame remains authoritative.
- Capture
  `chat_outputs/demo-probe-2026-12-05/ws-x-pulse-demo-2017.jsonl` has SHA-256
  `79855ded65ae0ae1c83b4f874dc824a18720302060d001bf3c9b7f8d2a0df65c`.
  It spans 60.04 s with 1,500 CBTM frames (25.02 Hz), maximum CBTM gap 0.170 s,
  69 CBA1 acknowledgments, and 601 received camera frames. CAN drops remained
  zero; TX advanced 316,422→334,413 and RX 316,419→334,410. Battery stayed
  24.537–24.546 V, all controller faults remained 0, and the two unselected
  wheel targets remained zero.
- Independent X feedback rose from idle (pre-pulse X −0.6…+1.1 RPM) to a peak
  594.4 RPM on the 600 RPM target. It first crossed 90% of target about 0.276 s
  after the first nonzero command telemetry and did not exceed the target. Y
  remained within −1.3…+1.4 RPM during the command; Z within −3.8…+1.8 RPM.
  During the target interval the controller slots reported mode 10 and fault
  0. Operator confirmation of the physical wheel and direction is still needed
  before using this as the axis-mapping result.
- STOP ACK status was 0 at 20:17:38.111 UTC; the following telemetry reported
  zero target and then moteus mode 0. X fell below 10 RPM by 20:17:38.695
  (about 0.58 s after STOP ACK), below 2 RPM by 20:17:38.809 (about 0.70 s
  after ACK), and remained near zero in the remainder of capture. One sample
  reached −30.8 RPM during coast-down before settling; treat this as an
  observed reversal/measurement excursion that needs review, not as stopped
  speed. After 1 s, X readings stayed within −1.3…+0.9 RPM. No new movement
  command was issued after STOP.
- Q-current telemetry showed nonzero idle offsets in this capture (roughly
  X −0.49 A, Y +0.38 A, Z −0.34 A before the pulse); X peaked at +1.38 A and
  returned near −0.51 A after settling. Because the packet has no per-wheel
  sample-valid bit and the idle values do not return to zero, preserve these
  as reported values, but do not claim calibrated zero-current behavior.
- The 60 s camera counters advanced by 600 captures and 600 sends, with zero
  capture failures and 1,738,265 bytes sent (about 29.0 kB/s); the browser
  received 601 CBJ1 frames at 10 fps. This confirms the camera remained live
  during the wheel pulse capture.
- Derived chart and full decoded table are saved as
  `chat_outputs/demo-probe-2026-12-05/x-pulse-600rpm-target-measured-2026-12-05.png`
  (SHA-256
  `79ed7b45686cface139c221ab7b924a5ab3778734a4d610660921a55f62503a8`)
  and `x-pulse-600rpm-telemetry-2026-12-05.csv` (SHA-256
  `54296efd309c92be95a43e0a582b3d6f4beff0ec94b6b485e61abbdaacb72c90`).
- The post-STOP desktop capture
  `chat_outputs/demo-probe-2026-12-05/desktop-post-x-pulse-2026-12-05.png`
  (SHA-256
  `5dc8f5469a7e8c02667bb3711f3b90f6543451b84a1596f2d24f4f846f2e33e4`)
  shows the live page connected at 26 Hz, camera at about 10.5 fps, UI in
  IDLE, all three target fields at zero, and moteus status `stopped`. It also
  shows nonzero idle Q-current display values: X −0.51 A, Y +0.38 A, Z −0.48 A.
- An earlier UI click attempt at 20:16 had a capture that ended before the
  click; it is not counted as a measured run. This recorded 20:17 pulse is the
  first valid measured X demonstration. The formal X 600 RPM / 0.5 s ramp step
  is not yet complete as specified because this measured target lasted about
  0.59 s. Before the next step, confirm which physical motor moved and its
  direction. Adjust click timing or use a UI timer for future nominal 0.5 s
  runs, then record actual ACK/telemetry times.

## Manual wheel control: exact page code and evidence limits

The saved HTML is the byte-for-byte page source fetched from the running demo
at `chat_outputs/demo-probe-2026-12-05/demo-served-index-2026-12-05.html`.
It is the complete available frontend code, not the Cube's C/C++ source. Its
wheel-control path is:

```js
const WHEEL_MAX_RPM = 6000, WHEEL_MAX_NM = 0.5;
const CMD = { SET_MODE: 2, SET_PWM: 5, STOP: 8, SET_WHEEL_MODES: 17 };
const roda = [0, 1, 2].map(() => ({ modo: 0, valor: 0 }));

function envia(id, args = []) {
  if (!ws || ws.readyState !== 1) return false;
  const b = new ArrayBuffer(32), d = new DataView(b);
  'CBC1'.split('').forEach((c, i) => d.setUint8(i, c.charCodeAt(0)));
  const s = seq++ & 0xffff;
  d.setUint16(4, id, true); d.setUint16(6, s, true);
  for (let i = 0; i < 6; i++) d.setFloat32(8 + 4 * i, +(args[i] ?? 0), true);
  pendentes.set(s, { t: performance.now(), id });
  ws.send(b);
  return true;
}

function liga() {
  ws = new WebSocket(`ws://${HOST}/ws`);
  ws.binaryType = 'arraybuffer';
  ws.onopen = () => { ligado = true; envia(CMD.PING); pedeImagem(); leInfo(); };
  ws.onclose = () => { ligado = false; motoresParados(); setTimeout(liga, 1500); };
  ws.onmessage = (ev) => recebe(ev.data);
}

function define(i, v) {
  const m = maxRoda(i);
  roda[i].valor = Math.max(-m, Math.min(m, Number.isFinite(v) ? v : 0));
  escala(i);
  if (roda[i].valor !== 0) sessao = true;
  enviaRodas(true);
}

const maxRoda = (i) => (roda[i].modo ? WHEEL_MAX_NM : WHEEL_MAX_RPM);
const passoRoda = (i) => maxRoda(i) / 10;
// The '+' button calls define(i, roda[i].valor + passoRoda(i));

function enviaRodas(forca) {
  if (!sessao || !ligado) return;
  const modos = roda.map((r) => r.modo);
  if (forca || !modosEnviados || modos.join() !== modosEnviados.join())
    envia(CMD.SET_WHEEL_MODES, modos);
  if (!est.tm || est.tm.linkMode !== 2) envia(CMD.SET_MODE, [2]);
  envia(CMD.SET_PWM, roda.map((r, i) => r.valor / maxRoda(i)));
}

function paraTudo() {
  motoresParados();
  envia(CMD.STOP); envia(CMD.SET_MODE, [0]);
}

setInterval(() => enviaRodas(false), 200);
```

The wheel UI's first axis is X, then Y, then Z. Its per-wheel toggle uses
`0=Velocity` and `1=Torque`. A numeric field or slider calls `define`; in
velocity selection it is RPM, clamped by the UI to ±6,000 RPM, then divided by
6,000 before sending. In torque selection it is N·m, clamped to ±0.50 N·m,
then divided by 0.50. `SET_PWM` is therefore a legacy/misleading command name:
the page does not send a raw PWM duty-cycle or GPIO signal. For the requested
velocity ramp, page values 600/1,200/1,800/2,400/3,000 RPM correspond to
normalized values 0.1/0.2/0.3/0.4/0.5. This proves the frontend conversion,
not an independent Cube or controller speed clamp.

`define()` sends the three wheel modes if they changed, requests link MANUAL
with `SET_MODE [2]` when telemetry does not say link mode 2, and sends all
three normalized targets in `SET_PWM` (non-selected wheels stay at zero). The
page refreshes a live session every 200 ms. Its status line claims the Cube
releases wheels within 1.5 s after a lost connection/page close; firmware
strings separately report “MANUAL without setpoint” falling back to IDLE.
Those are demo claims/static binary clues; the exact Cube timer and controller
watchdog command timing have not been read from source or verified by a link
loss test. The browser's normal STOP path sends `STOP` command 8 followed by
`SET_MODE [0]`. It displays “stopped (IDLE)” after a click but does not itself
wait for measured RPM to reach zero. The test procedure must therefore keep
watching fresh controller RPM after STOP.

Wire format from the live page: `CBC1`, exactly 32 bytes; uint16 little-endian
command ID at byte 4, uint16 sequence at byte 6, six little-endian float32
arguments from byte 8. `CBA1` ACK is 12 bytes; the page matches sequence at
byte 6 and reads status at byte 8 (0=OK, 1=invalid argument, 2=unknown
command, 3=wrong mode). The frontend suppresses a status-3 warning for
`SET_PWM`, which can hide an important rejection from the operator. During a
run, retain ACK statuses from the capture and compare them with the effective
per-wheel command values in CBTM; do not treat ACK alone as proof of movement.

The moteus status register in each CBTM wheel slot reported mode 10 during
idle. The page labels moteus mode 10 “position,” while its own wheel UI mode
is “Velocity.” These labels refer to different layers. Official moteus docs
define mode 10 as position mode and allow a commanded velocity register in
that mode, so the two observations are compatible with a velocity-request UI.
However, with no demo firmware source or decoded outgoing CAN-FD capture, the
exact command registers/values and any Cube-side RPM-to-Hz conversion remain
unverified. [Official moteus register reference](https://mjbots.github.io/moteus/protocol/registers/)
describes the controller mode and velocity command semantics.

### What the live demo measures

CBTM is 420 bytes at roughly 25 Hz. Live page decoder and capture expose:

- attitude quaternion, gyro, accelerometer and magnetometer values;
- `rpmEst` (a separate Cube estimate) and three per-controller records:
  shaft position in revolutions, measured velocity in rev/s (page multiplies
  by 60 for RPM), torque, bus voltage, Q-current, temperature, fault code and
  moteus mode;
- per-wheel command values (rev/s for velocity, N·m for torque), wheel mode
  selection, internal/link mode, control flags, battery pack voltage/raw
  field/percentage/threshold;
- CAN TX/RX/drop counters; loop period/worst period and control values;
- camera captured/failed/sent frame counters, bytes, capture/JPEG time, image
  luminance; vision target, processing time, angle and centroid fields;
- buzzer state, focus state and block availability flags.

It does **not** include a per-wheel freshness/validity flag or per-wheel sample
age in the 420-byte packet. It also does not expose raw CAN frames, controller
configuration readback, controller serial/firmware, or an independently
verified speed/acceleration/torque ceiling. The separate `rpmEst` should not
be substituted for the controller's measured velocity. The charts are
user-configurable; a live value in a table does not mean it is already plotted.
In this page, measured RPM is numeric and can be added to a chart, but the
`Command sent` rows are explicitly registered as non-numeric (`num=false`), so
the stock page cannot plot target and measured RPM together. The saved offline
plot for the X pulse reconstructs target RPM from the CBTM command field.

### Why the camera looks fast

On the post-restart 15-second stream, 149 `CBJ1` frames arrived: about 9.97
frames/s, average inter-frame gap 100 ms, maximum observed gap 305 ms. Frames
were 160×120 and averaged about 3,093 bytes including the 8-byte frame header
(about 3.08 kB JPEG payload). The CBTM counters advanced by 149 captured, 149
sent, zero failed, and 459,601 bytes sent—about 30.6 kB/s. Average reported
JPEG time was 28.5 ms. During the 60-second X pulse capture the browser stream
remained about 10 fps; camera counters advanced 600 captures and 600 sends,
zero failures, and 1,738,265 bytes sent (about 29.0 kB/s). Thus the fast
looking feed is consistent with small low-resolution JPEGs and an adequate
local Wi-Fi link; these measurements do not prove Wi-Fi is inherently faster
than USB or that network bandwidth alone caused earlier USB Ground Station
gaps.

The page asks for its camera stream with `SET_STREAM [1,1,1,60]`, receives
`CBJ1` width/height plus JPEG data over the same WebSocket, and decodes each
frame with browser `createImageBitmap`. It overlays the latest vision window
and target centroid. If a prior frame is still decoding, it skips the next
image rather than building a backlog. This bounded “latest frame” behavior,
small JPEGs and async browser decode explain responsiveness; exact camera
sensor, JPEG quality/codec settings and Wi-Fi throughput are not exposed by
the frontend.

### USB vs Wi-Fi interpretation

The current demo's all-axis telemetry is fresh over Wi-Fi while its controller
feedback path is healthy. This is evidence that the demo's Wi-Fi+firmware path
works now. It does not show that USB's electrical or throughput capability is
the limiting factor: a 420-byte record at 25 Hz is only about 10.5 kB/s.
Older USB Ground Station results used different firmware and its own
polling/framing/CAN schedule. Application scheduling, host buffering, serial
ownership, framing, or protocol freshness could explain stale USB display data;
the available captures do not isolate the cause. Espressif documents the
ESP32-S3 USB Serial/JTAG port as a bidirectional console/flashing/debug
interface and notes host/application buffering behavior, so the current
evidence supports using Wi-Fi for routine telemetry per operator preference,
but it does not prove that the USB link itself is too weak. See [Espressif's
USB Serial/JTAG guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-guides/usb-serial-jtag-console.html).

The operator's current transport preference is recorded: use Cube Wi-Fi for
Ground Station, command and telemetry; use USB only for flashing and
diagnostic probes. Continue through the Cube's existing Wi-Fi access point for
this session. A PC-hosted hotspot route is a future setup to evaluate so the
operator need not keep Ethernet connected.

## Live Wi-Fi recheck and idle telemetry audit — 2026-12-05 20:32–20:34 UTC

- Rechecked the running Cube with the existing sanitized read-only HTTP
  capture. Two consecutive `GET /info` + `GET /log` snapshots succeeded. Both
  identified app `65b2a8f`, ESP-IDF `v6.1`, IP `192.168.4.1`; uptime advanced
  from 1969 to 1970 seconds. `/info` reports RSSI `0`, which is not a plausible
  link-strength reading and is treated as an unverified/sentinel value. The
  allowlisted `/log` continued to report vision counters increasing with zero
  reported camera failures and periodic raw gyro stillness diagnostics around
  (+1.06, +0.94, −1.06) deg/s. This endpoint did not expose raw IMU samples or
  motor telemetry.
- HTTP evidence is
  `chat_outputs/demo-probe-2026-12-05/http-readonly-recheck-2026-12-05-utc.jsonl`,
  SHA-256 `fbfc47ce833d47e17afa785a151ec20ba22d9bb39042730c5b253c296671a4ad`.
  It stores only sanitized `/info` keys and allowlisted diagnostics.
- A new 60-second WebSocket observer capture connected to
  `ws://192.168.4.1/ws`, validated the RFC6455 upgrade, sent one 32-byte
  `CBC1` PING, and otherwise only received data. It sent no motor, mode, STOP,
  buzzer, camera-stream or raw-CAN command. The capture contains 1,498 `CBTM`
  records, 595 `CBJ1` camera frames, and 61 `CBA1` acknowledgements, totaling
  2,348,225 server bytes over 59.849 seconds. The acknowledgements observed
  were command ID 1/status 0 only. Because the observer sends one PING but
  other connected page clients may also emit PINGs, the other acknowledgements
  cannot be attributed to this observer or used as evidence of hidden motor
  commands.
- `CBTM` rate was 25.013 records/s. The largest recorded inter-record gap was
  0.414 s. The packet has no per-wheel validity bit or sample-age field, so
  these parsed records do not independently prove freshness at the controller
  sampling layer. Each of the 1,498 records did contain three numeric wheel
  records. All wheel targets were 0 RPM; each controller reported mode 0 and
  fault 0 throughout. The per-controller measured RPM ranges were X −1.50 to
  +1.38, Y −1.65 to +1.72, and Z −1.41 to +1.35. All reported samples were
  within ±2 RPM. CAN drops stayed at 0; CAN TX and RX each advanced by 17,973.
- Pack voltage ranged 24.496–24.505 V (median 24.500 V), equivalent to about
  4.083 V/cell for six series cells; the raw battery-voltage field remained
  `0.0` and its meaning is not verified. Reported Q-current means were X
  −0.530 A, Y +0.385 A, and Z −0.485 A, with all three nonzero while stopped.
  These are recorded as controller-reported values, not corrected zero-current
  measurements. Temperatures remained around 20–21 °C.
- The separate `estimated_wheel_rpm` field did not agree with the controller
  measured-speed fields at idle. Its ranges were X −90.2 to +82.8 RPM, Y −98.9
  to +103.2 RPM, and Z −84.7 to +81.2 RPM, while controller feedback stayed
  within ±2 RPM. The median absolute estimator values were about 17.6–20.7
  RPM. This estimator is not validated as shaft speed and must not replace the
  per-controller velocity measurement in the Ground Station or motor analysis.
- The observer received 595 camera frames (160×120), about 9.90 fps, average
  2,888 bytes per complete frame, with a largest inter-frame gap of 0.566 s.
  The WebSocket remained active while this telemetry capture ran. This confirms
  that the Cube's camera frames are small JPEG messages on the Wi-Fi page, but
  does not measure peak Wi-Fi bandwidth or compare it against USB.
- Raw capture:
  `chat_outputs/demo-probe-2026-12-05/ws-readonly-followup-2033.jsonl`, SHA-256
  `e6e2f734231abca6d21dffcee18c45f9172f7d962cf2750c77ea4082409da8ff`.
  Decoded row-per-`CBTM` CSV:
  `chat_outputs/demo-probe-2026-12-05/ws-readonly-followup-2033-decoded.csv`,
  SHA-256 `baee8149b8a5fbafa910f85f26506d70f6edf68aa5ea5211cef45a8678633f47`.
  Machine-readable summary:
  `chat_outputs/demo-probe-2026-12-05/ws-readonly-followup-2033-summary.json`,
  SHA-256 `cad52d1ec98ff6e4a44cc74a798d0ff85876347cc7ce2ecb8c24dabcc5a16df2`.
- Firmware package hashes were checked against its `SHA256SUMS.txt`; all four
  files matched. The previously captured pre-demo full-flash backup remains
  8,388,608 bytes with SHA-256
  `898bd7bff227ab1bb0439ba5f1ed4b8cbd2896f5a9bb2460cb59c55e2e399dee` at
  `chat_outputs/demo-probe-2026-12-05/pre-demo-full-8MiB-2026-12-05.bin`.
  No new flash, erase, NVS write, restart, or motor command was made in this
  recheck. To roll back, re-enter the ESP32-S3 ROM downloader and write this
  exact full 8 MiB backup at offset `0x0`; verify the resulting full-flash
  readback against the recorded digest. The backup has been restricted to
  owner read/write because it includes the preserved NVS region.

## Evidence-based comparison: demo and our USB/TMTC implementation

| Area | Colleague demo (evidence) | Project Wi-Fi/TCP TMTC (source and later operator report) |
| --- | --- | --- |
| Command layer | Served page maps wheel `+`/slider values to `SET_WHEEL_MODES`, `SET_MODE` and repeated `SET_PWM`; velocity UI max is 6,000 RPM and torque UI max 0.5 N·m. These are page limits, not verified controller limits. | Local GS sends direct `SET_WHEEL_RPM` requests; Cube-side output profile and guards apply. Current demo session does not run this firmware. |
| moteus semantics | Live telemetry reported controller mode 10. Official moteus docs define 10 as position mode; velocity is a command field in Hz within position mode. Page velocity values are displayed as RPM. Exact on-wire CAN-FD frame from demo firmware remains unavailable. | Uses the same moteus mode/register semantics in the local CAN transport; source is inspectable, but hardware results from the separate demo cannot validate the USB path. |
| Refresh and deadman | Served page resends setpoints every 200 ms; STOP sends command 8 followed by mode 0. Page text/binary strings describe idle fallback after link loss, but its exact firmware timer and trigger behavior were not source-verified or deliberately fault-injected here. moteus documentation says register-mode commands default to a 100 ms timeout, so the 200 ms browser refresh cannot be assumed to be the CAN refresh interval; the Cube may refresh internally, but that is not visible in this capture. | Cube-side refreshed command/watchdog, stale feedback inhibit and stop confirmation are implemented in local source and covered in prior native tests; this image is not active and physical USB command path remains a separate verification. |
| Measured feedback | CBTM includes per-controller velocity, torque, bus voltage, Q-current, temperature, fault and mode. This capture showed all modes/faults zero and values near zero. No per-wheel validity/sample age is published; the separate estimated RPM field is noisy at idle. | Project TMTC publishes per-wheel validity/freshness, diagnostics, and separate target/measured traces. The operator later reported that X/Y/Z all moved with project manual control; the third hit a current-threshold block. This was not a completed clean three-axis acceptance sequence. Z freshness is less reliable than X/Y. |
| Output/battery safeguards | Browser slider allows up to ±6,000 RPM; there is no evidence here of a Cube/controller clamp at 3,000 RPM. The package says default battery warning is 22.2 V; battery warning/critical output behavior was not tested. No loss-link or low-battery output test was performed. | Local profile sets a 3,000 RPM test envelope and has battery warning at 22.8 V pack (3.8 V/cell average) and critical inhibit at 21.0 V pack per project requirements. Deep sleep is excluded by current objective; source/profile selection must still be checked before flashing. |
| CAN configuration | Live page proves the three logical slots are reporting mode/fault/measurement fields with no drops in this capture. It does not disclose each bus clock, bitrate, BRS, termination, node ID or controller NVM limits. | CAN mapping is explicit in the candidate local board profile and source, but wiring/clock/controller configuration are not fully established by demo telemetry. |

**Conclusion:** the colleague demo and the project firmware have different
firmware and network command paths; protocol details from one are not
interchangeable with the other. The colleague demo's reported X movement and
the later project operator report are separate evidence. Project-side physical
movement has been reported for X, Y, and Z, but the third-axis threshold block
and Z telemetry reliability remain unresolved. Neither motor movement nor
software guards by themselves establish an independent verified
3,000 RPM controller-side limit. Do not equate the demo page's 6,000 RPM
maximum with controller capability or treat the local USB firmware as active
while the Cube boots the demo.

## External technical sources reviewed for this continuation

- Official [moteus register reference](https://mjbots.github.io/moteus/protocol/registers/): mode 10 is position; measured velocity register 0x002 is output-shaft Hz; velocity command register 0x021 is Hz in position mode; Q-current register 0x004 is amperes. This supports unit interpretation only, not the demo's hidden CAN frame.
- Official [moteus raw CAN-FD integration guide](https://mjbots.github.io/moteus/integration/can-fd/): 1 Mbps arbitration, 5 Mbps data timing, sample point 0.666, and a recommended method to capture/decode frames. These are controller communication requirements, not proof our three buses use them correctly.
- Official [moteus configuration guide](https://mjbots.github.io/moteus/guides/configuration/): each controller on a bus requires a unique CAN-FD ID; controller parameters may need an explicit `conf write` to persist. This does not identify the Cube's current node IDs/settings.
- Official [moteus timeout-mode guide](https://mjbots.github.io/moteus/troubleshooting/timeout-mode-11/) and [no-motion troubleshooting guide](https://mjbots.github.io/moteus/troubleshooting/no-motion/): register-mode commands normally need to arrive at least every 100 ms or the controller enters timeout mode 11, which requires a stop command to leave. This is controller-family behavior, not proof of the demo's configured timeout or actual CAN-FD command interval. The browser's 200 ms UI refresh cannot by itself establish what rate the Cube sends to CAN.
- Official [moteus hardware specifications](https://mjbots.github.io/moteus/reference/hardware/): the moteus product family has materially different voltage, power and current ratings across c1/r4/r5/x1/n1. The demo files and telemetry do not identify which exact model is installed, so these model-specific ratings cannot be applied to this Cube.
- Public third-party [Crest-Robotics moteus STM32 library](https://github.com/Crest-Robotics/moteus_stm32): publishes an independent CAN-FD/BRS implementation with stop, query, position and torque APIs and multi-motor support. Its sample-point and bitrate settings illustrate the importance of exact timing, but it uses STM32 HAL and is not the Cube demo source or proof of this board's wiring.
- Public [ESP32 CubeSat ADCS example](https://github.com/Sarveswaran-A/CubeSat-Attitude-Control-Reaction-Wheel-Stabilization-System): documents ESP32, Wi-Fi ground station and attitude telemetry, but its README describes servo/BLDC as a prototype and lists reaction-wheel BLDC and multi-axis stabilization as future work. It is not evidence for moteus control and does not provide a reusable verified implementation for this Cube.

## Fresh read-only movement preflight — 2026-12-05 20:45 UTC

- Confirmed the live demo WebSocket remained available and captured a new
  14.887-second stream before any further movement. The observer sent one
  session PING only. It received 375 `CBTM` records (25.12 Hz, maximum gap
  0.151 s), 151 `CBJ1` camera frames (10.00 fps, maximum gap 0.167 s), and 16
  PING acknowledgements. No motor/mode/STOP/buzzer/camera-stream/raw-CAN
  command was sent.
- All three targets were zero, all controller modes and faults were zero, and
  CAN drops did not increase. Measured RPM ranges were X −1.465…+1.562, Y
  −1.635…+1.655, and Z −1.237…+1.173; latest values were respectively
  +0.105, +1.211, and −0.420 RPM. Pack voltage was 24.472…24.478 V. CAN TX
  and RX each advanced by 4,488. This is a read-only baseline; the packet
  still lacks per-wheel sample-age/validity metadata.
- Raw capture:
  `chat_outputs/demo-probe-2026-12-05/ws-preflight-2045.jsonl`, SHA-256
  `c1d0b8d7f8704323c2a52db42ba79dd477f4d0c2678a5cccccced3627728ccc0`.
  Summary:
  `chat_outputs/demo-probe-2026-12-05/ws-preflight-2045-summary.json`, SHA-256
  `4111a27367f03ebbfc4ae868ab3fcabec7e1edf65a8e3e256f9e05be969e6290`.
- This confirms live connectivity and an idle baseline only. It does not
  establish operator presence/readiness for another movement, identify which
  physical motor moved during the earlier X pulse, or complete any additional
  ramp step. The next physical run remains pending the operator's current
  readiness and X-wheel direction identification.

## Formal demo ramp ledger

The requested test is X, then Y, then Z; five separate 0.5-second velocity
targets per axis; stop and confirm measured settling between each. The 20:17 X
pulse lasted about 0.58 seconds from target telemetry to STOP acknowledgement
and does **not** count as the formal X/600 step. The test ceiling stays at
3,000 RPM. A dash means not run, not zero motion.

| Logical axis | 600 RPM | 1,200 RPM | 1,800 RPM | 2,400 RPM | 3,000 RPM | Physical axis/direction |
| --- | --- | --- | --- | --- | --- | --- |
| X | Recorded, 595.3 RPM peak; physical X positive | Recorded, 1,188.2 RPM peak | Recorded, 1,094.9 RPM during target; 1,373.8 RPM peak after STOP | — | — | Physical X positive, confirmed by operator |
| Y | — | — | — | — | — | Not yet identified on demo |
| Z | — | — | — | — | — | Not yet identified on demo |

Expected live demo scaling from the served page is:

| Requested RPM | Browser normalized `SET_PWM` value | Expected CBTM command in rev/s | Evidence status |
| ---: | ---: | ---: | --- |
| 600 | 0.1 | 10 | Observed once during the X demo pulse |
| 1,200 | 0.2 | 20 | Linear page-scale derivation; not physically tested |
| 1,800 | 0.3 | 30 | Linear page-scale derivation; not physically tested |
| 2,400 | 0.4 | 40 | Linear page-scale derivation; not physically tested |
| 3,000 | 0.5 | 50 | Linear page-scale derivation; not physically tested |

For all rows, the other two wheels must remain at zero. The normalized values
above are browser command arguments, not CAN payloads and not a verified
controller-side speed limit. The supported linear relation from the served
page is 6,000 RPM at normalized 1.0; only its 0.1 point has been matched to
live CBTM command telemetry so far. The internal firmware conversion and
controller clamp remain unknown without demo source/configuration or a CAN-FD
trace. Before each row, record the command and STOP acknowledgements, target
and controller measured RPM, mode/fault, current, bus voltage, temperature,
CAN counters, and settled time. Stop if selected-axis measurement becomes
stale/contradictory or the operator requests it. At the time this pre-test
ledger was drafted, no formal step had been run; the later run record below
supersedes that status.

## Demo page reopened and visible pre-test baseline — 2026-12-05 20:53–20:58 UTC

- A fresh Windows process check found that Edge had closed; I reopened
  `http://192.168.4.1`, dismissed the Edge restore-pages overlay, maximized the
  window and checked the live view. The page header showed `connected ·
  192.168.4.1`, app `demo (golden)`, state `IDLE`, and battery about 24.46 V /
  91%. The camera was on and reported about 10.5 fps. The screenshot
  `chat_outputs/demo-probe-2026-12-05/desktop-demo-visible-2057.png` (SHA-256
  `0bfa106fd3d0db4a1b12f699dd247c2cbb603a52df36679d0eeaf5c57752977b`)
  preserves this visible state.
- Scrolled to the manual control panel and visually checked all three wheel
  target fields at 0 RPM. X/Y/Z telemetry read 0 RPM, `stopped`, and `no
  fault`; live charts continued updating. Screenshot
  `chat_outputs/demo-probe-2026-12-05/desktop-demo-controls-scrolled-2058.png`
  SHA-256 `06633449dc34124299b578e82c50d261d588eeec5f545bd779dc43fa7861592f`.
- A concurrent read-only 15-second WebSocket trace recorded 375 `CBTM`
  records (25.07 Hz, max gap 0.156 s), 151 `CBJ1` frames (10.02 fps, max gap
  0.177 s), and 26 command-1/status-0 acknowledgements. All wheel targets,
  modes and faults remained zero; CAN-drop delta was 0 and TX/RX each advanced
  4,491. Pack voltage was 24.447–24.453 V. The observer sent one PING only;
  the page may send its own keepalive PINGs, so do not attribute every ID-1 ACK
  to the observer.
- Raw trace:
  `chat_outputs/demo-probe-2026-12-05/ws-preflight-visible-2057.jsonl`, SHA-256
  `7fd09d178e34fcf97d86bfffe954d531250d482a60715f48827e4975b5060070`.
  Summary:
  `chat_outputs/demo-probe-2026-12-05/ws-preflight-visible-2057-summary.json`,
  SHA-256 `8429fcaa6ea1c43bd9b57b5ddcf80d82779dd0051edaa0de1e7e87b9d78e0204`.
- This verifies that the page and idle feedback are visible and live at
  20:58 UTC. It does not confirm the operator is still beside the Cube or
  establish the physical wheel/direction corresponding to the earlier X
  pulse. No movement command was sent in this interval.

## Fresh Wi-Fi idle audit and visible page — 2026-12-05 21:02–21:05 UTC

- The live WebSocket observer completed a new 60-second read-only capture at
  `ws://192.168.4.1/ws`. It sent its single documented `CBC1` PING, then
  recorded 2,201 server messages totaling 2,367,653 protocol bytes. The socket
  remained open for the capture. There were 1,497 `CBTM` records at 25.067 Hz
  (largest inter-record gap 0.189 s), 601 `CBJ1` camera frames at 10.029 fps
  (largest frame gap 0.222 s), and 103 `CBA1` acknowledgements. All 103 ACKs
  were command 1/status 0 keepalive responses; no motor, mode, STOP, buzzer,
  camera-stream or raw-CAN command was sent.
- All three wheel command values remained zero. The controller-reported
  measured-speed ranges were X −1.452…+1.611 RPM, Y −1.542…+1.851 RPM, and Z
  −1.619…+1.540 RPM; final samples were X +0.343, Y +0.201 and Z −0.132 RPM.
  Each reported controller fault and mode stayed 0. CAN-drop count increased
  by 0 while TX and RX each increased by 17,946. Battery pack telemetry ranged
  24.436–24.444 V. These are idle observations, not movement or motor-command
  tests. CBTM does not publish per-axis measurement age/validity, so its record
  cadence does not prove each controller's internal sampling freshness.
- Camera frames were 160×120 JPEG; full WebSocket messages ranged 2,863–2,923
  bytes (median 2,891; mean 2,891.3). This confirms sustained low-resolution
  streaming at about 10 fps in this run, not peak throughput or a USB/Wi-Fi
  bandwidth comparison.
- The row-per-wheel decoded CSV contains 4,491 rows, one for each axis in each
  CBTM record. It retains timestamps, sequence, target, measured velocity,
  current, torque, bus voltage, temperature, fault, controller mode and CAN
  counters. No samples were interpolated through gaps.
- Three read-only HTTP pairs (GET `/info` and GET `/log`) succeeded. `/info`
  identified app `65b2a8f`, ESP-IDF `v6.1`, IP `192.168.4.1`, and uptime
  3,874–3,876 seconds. RSSI was returned as 0 and remains untrusted. Sanitized
  `/log` entries showed the camera processing counter increasing with 0
  failures and increasing sent-frame count; the stationary-gyro diagnostic
  was about (+1.08,+0.95,−1.06) deg/s raw. These are firmware diagnostic
  reports, not a calibrated gyro-bias measurement.
- A Windows desktop capture at 21:05 showed the Edge demo page connected to
  `192.168.4.1`, `IDLE`, with battery 24.44 V / 91%, all manual target fields
  at 0 RPM, all three wheel panels stopped/no-fault, and the live motor charts
  updating near zero. The browser displayed its page limits of ±6,000 RPM and
  ±0.50 N·m; these are UI limits, not verified controller-side limits. The
  screenshot is `chat_outputs/demo-probe-2026-12-05/desktop-demo-visible-2105.png`,
  SHA-256 `7453f5264bcaa34d2e02ee5a84bc9f460a880b995d3cc311ac12354ebd095cd5`.
- Evidence files and SHA-256:
  - Raw WebSocket capture:
    `chat_outputs/demo-probe-2026-12-05/ws-followup-current2-60s.jsonl`,
    `68a071b0dc85345fab523bf117a3116955ceca15d4f3271f41303eb936d69ed9`.
  - Decoded CSV:
    `chat_outputs/demo-probe-2026-12-05/ws-followup-current2-60s-decoded.csv`,
    `b7a45e0c86c4494b290a0fd573109a5249d3cdf980e7dafb508f0501700915b0`.
  - Machine summary:
    `chat_outputs/demo-probe-2026-12-05/ws-followup-current2-60s-summary.json`,
    `fc1fddc3893e89d9ca2e78b57054e50ad9c5997f75b4dfd24d69e0b470170f9e`.
  - HTTP `/info` and `/log` snapshots:
    `chat_outputs/demo-probe-2026-12-05/http-followup-current.jsonl`,
    `0c4e2bc3029c3ff03cb12aadf7a7372dd9e08ad5ab23dc8cb7cc09f51515d1f0`.
- No flash or movement command was made. This confirms current network/page
  visibility, sustained telemetry, camera delivery and an idle baseline only.
  The formal X/Y/Z five-level ramp remains not run. Before its first move,
  obtain fresh operator confirmation that they are beside the Cube, the wheels
  are clear, and they are ready; then announce the axis, 600 RPM target,
  0.5-second duration and stop method before countdown.

## Latest selected-wheel preflight — 2026-12-05 21:11 UTC

- A new 14.9-second read-only WebSocket capture completed while waiting for
  current operator readiness. It received 374 CBTM frames (25.13 Hz, maximum
  gap 0.268 s), 149 camera frames (9.97 fps, maximum gap 0.290 s), and 26
  command-1/status-0 ACKs. Only one observer PING was sent; no motor command
  or mode/STOP command was sent.
- All axis targets, controller modes and faults remained 0. Controller speed
  ranges were X −1.517…+1.688 RPM (last +0.233), Y −1.282…+1.492 RPM (last
  +0.051), Z −1.039…+1.186 RPM (last +0.123). Pack voltage ranged
  24.412–24.419 V; CAN-drop delta was 0 and TX/RX each advanced by 4,476.
  This is fresh idle feedback only, and the same lack of per-wheel sample-age
  metadata applies.
- Raw capture:
  `chat_outputs/demo-probe-2026-12-05/ws-preflight-2111.jsonl`, SHA-256
  `b4ed67a9c36f48e8df8c36a81803c5e95dcfdfec2e8785ae1b3b7e70e67a8f30`.
  File size is 1,826,688 bytes; mode 0600. It is not overwritten.
- No movement began because current operator readiness has not yet been
  confirmed. The first formal test remains X at 600 RPM for 0.5 seconds, then
  STOP and measured coast-down.

## First formal motor step: X at 600 RPM — 2026-12-05 21:23 UTC

- The operator confirmed they were beside the Cube with the wheel clear and
  ready. The first GUI click attempt did not operate the demo: a later desktop
  screenshot showed the terminal in front of Edge. The accompanying capture
  contained only zero wheel targets, so no motor command was sent in that
  attempt. Edge was then explicitly activated, and the foreground title was
  checked as `EVOLEO@Cygnus - Pessoal - Microsoft Edge` before retrying.
- After the named countdown, the page's X `+` control was clicked once from
  zero; the target was held for the timed interval, then the visible STOP
  control was clicked. The other two wheels were not commanded above zero.
  PowerShell recorded 534.45 ms from the X click to STOP click. The first
  CBTM sample showing a 600 RPM X target was at 21:23:24.044 UTC; the first
  zero-target sample followed at 21:23:24.517 UTC. Thus the reported-target
  span was 473 ms, affected by the ~25 Hz telemetry sampling and transport
  delay. The page request used normalized `SET_PWM` 0.1 (600/6000); this
  conversion is grounded in the served page and live target field.
- The first X target sample reported 0 RPM in enable transition; measured
  speed reached 90% of target 198 ms after that first target sample (306 ms
  after the UI click). Peak measured X speed was 595.29 RPM (99.22% of target)
  at 21:23:24.426 UTC. It did not overshoot 600 RPM. Controller mode moved
  through 0, 3 (enabling) and 10 (position mode); fault remained 0. Reported X
  Q-current over the full capture ranged −0.619…+1.161 A; battery pack voltage
  ranged 24.357…24.366 V. CAN-drop delta was 0; CAN TX/RX each advanced 4,494.
- The page returned status-0 ACKs for `SET_WHEEL_MODES` (17), `SET_MODE` (2),
  `SET_PWM` (5), `STOP` (8), and `SET_MODE` after STOP. STOP ACK sequence 1720
  arrived at 21:23:24.506 UTC. The controller's measured speed was still
  592 RPM in mode 0 at 21:23:24.542; therefore mode 0/STOP ACK alone did not
  mean the wheel had stopped. Measured speed first fell below 2 RPM 569 ms
  after the STOP click and remained below 2 RPM for the rest of the 15-second
  capture. No interpolated samples were used.
- The operator observed and confirmed: **physical X motor moved in the
  positive direction**. This confirms the demo's X mapping for this Cube.
  Y stayed within −2.37…+1.46 RPM in this capture; Z showed a brief range
  −11.69…+9.75 RPM despite a zero target, with no reported fault. These are
  recorded as non-selected-axis telemetry context, not evidence that Y or Z
  were commanded or physically moved.
- The live capture had 375 CBTM records (25.087 Hz, max gap 0.121 s), 150
  camera frames (about 10 fps), and 25 ACKs. Raw file:
  `chat_outputs/demo-probe-2026-12-05/ws-x-600rpm-0.5s-run1.jsonl`, SHA-256
  `085fd3945bba835a77d2dfeae3f23222e0bfea8181ef6c1a294af31833106b57`.
  Decoded per-frame/per-axis CSV:
  `chat_outputs/demo-probe-2026-12-05/ws-x-600rpm-run1-decoded.csv`, SHA-256
  `cf2917c038ad6e09409df1ba87394b0c6fe61ffcf0ebaab00acdcbafb1c7834b`.
  Summary and ACK list:
  `chat_outputs/demo-probe-2026-12-05/ws-x-600rpm-run1-summary.json`, SHA-256
  `ed725f3ab2b01e433ef1a5c7b6fb82f1c83d26f6501f5a0b630883ca0b966a5a`.
  Target/measured chart:
  `chat_outputs/demo-probe-2026-12-05/x-600rpm-first-formal-step-target-measured.svg`,
  SHA-256 `ab610e3ec58352e651fa98cd40e2b2a6a2d25e36a17594255d72e9631f286719`.
  Post-STOP visible page screenshot:
  `chat_outputs/demo-probe-2026-12-05/desktop-after-x600-2124.png`, SHA-256
  `720c5df52653dc5ba5f4ee18f3487bdceff4d75bf002bf7cb4583a5559c9b439`.
- Result: **X/600 RPM passed as the first formal step**; STOP was acknowledged
  and measured settling below 2 RPM was observed. This does not complete the
  X ramp or any Y/Z steps. The operator has now requested continuation through
  3,000 RPM on all three wheels. The next step is X/1,200 RPM for 0.5 s, with
  a fresh countdown and the same measured STOP/coast-down check.

## X at 1,200 RPM — 2026-12-05 21:31 UTC

- The live page remained foregrounded and the X numeric field was changed from
  0 to 1,200 RPM (normalized browser value 0.2). The page held the request for
  532.60 ms by UI-event timestamps, then the STOP control was clicked. Y and Z
  target values remained zero. `SET_WHEEL_MODES`, `SET_MODE`, all `SET_PWM`
  refreshes, STOP, and the post-STOP `SET_MODE` received status-0 ACKs.
- CBTM reported a 1,200 RPM target and measured X speed peaked at
  **1,188.22 RPM** (99.0% of target). It crossed 90% 339 ms after the first
  target telemetry sample. The selected controller fault remained 0, modes
  were 0/10, and X Q-current ranged −0.419…+1.837 A. Pack voltage was
  24.301–24.311 V; CAN-drop delta was 0; TX and RX each advanced 4,479.
- STOP ACK sequence 2229/status 0 arrived at 21:31:45.324 UTC. Fresh X speed
  first fell below 2 RPM 1.095 s after the UI STOP click and remained below 2
  RPM for the rest of the 15-second capture. This again uses measured speed,
  not the stop acknowledgement, to declare settled. Y ranged −1.97…+1.16 RPM;
  Z ranged −6.87…+9.23 RPM while both targets remained 0.
- Raw trace:
  `chat_outputs/demo-probe-2026-12-05/ws-x-1200rpm-0.5s-run1.jsonl`, SHA-256
  `36aa1a3210016a49b5e7904224b3f27cd7b8fb59615b85014bd8185b1fe85dc7`.
  The all-axis decoded CSV, summary/ACK list and target/measured SVG are
  `ws-x-1200rpm-0.5s-run1-decoded.csv` (SHA-256
  `fcd5dc4b74b3487990cd724d2ca268797548481dd1d583d3ee298b5fb3665715`),
  `ws-x-1200rpm-0.5s-run1-decoded-summary.json` (SHA-256
  `b26bcbcd164e4705636004e08d32a604723d6270cfce26977f5b22e956ee56d3`), and
  `ws-x-1200rpm-0.5s-run1-decoded.svg` (SHA-256
  `dfb4d7d0b9bc43a0acc6e09de4854d381d17550bffbf8f3d1fd6eadbcfd7fad5`).
- The physical wheel mapping remains the operator-confirmed X-positive mapping
  from the first X movement. The check is recorded as movement and STOP
  observed; no controller-side speed clamp is inferred.

## X at 1,800 RPM — 2026-12-05 21:35–21:37 UTC

- A first setup attempt at 21:35 did not reach the page because Edge
  activation failed. Its read-only capture showed all three targets 0, modes
  0, faults 0 and no command ACK other than PING; no movement occurred. Edge
  was restored using its window handle and `SetForegroundWindow`, and a fresh
  screenshot verified the actual side-by-side layout before retrying. This
  prevents treating a UI/control-focus failure as a Cube or Wi-Fi fault.
- After a new named countdown, the X numeric field was set to 1,800 RPM
  (normalized value 0.3) and STOP was clicked 549.52 ms later. Y and Z targets
  stayed at zero. The SET_WHEEL_MODES, SET_MODE, SET_PWM refreshes, STOP and
  post-STOP SET_MODE all returned status 0. The SET_PWM target visible in CBTM
  was 1,800.0001 RPM due to float32 encoding.
- X reached **1,094.91 RPM while the 1,800 RPM target was active** (60.8% of
  target); it did not reach 90% during the short test. Speed continued to rise
  after STOP, peaking at **1,373.81 RPM** 72 ms after the STOP click, then
  coasted down. This is measured feedback and shows why a STOP ACK or mode 0
  must not be interpreted as instant zero speed. X fault stayed 0, modes were
  0/10, and Q-current ranged −0.535…+1.343 A. Pack voltage was
  24.254–24.262 V; CAN-drop delta 0; TX/RX each advanced 4,500.
- STOP ACK sequence 2577/status 0 arrived at 21:37:22.639 UTC. Fresh measured
  X speed first fell below 2 RPM 1.130 s after the UI STOP click and stayed
  below 2 RPM through the rest of the 15-second capture. Y ranged
  −1.575…+1.606 RPM and Z −10.224…+6.876 RPM at zero target, with no reported
  faults. CBTM rate was 25.13 Hz and its largest recorded gap was 0.208 s.
- Raw trace:
  `chat_outputs/demo-probe-2026-12-05/ws-x-1800rpm-0.5s-run1-retry.jsonl`,
  SHA-256 `33fa9483f90702e1bcd050e82804860b27b2b8ec0b57d384cf934a7bbbff99fe`.
  Analysis outputs:
  `ws-x-1800rpm-0.5s-run1-retry-decoded.csv` (SHA-256
  `cbd042d21e2c439817d94502ac37bedb84d9e39cfb8f818aca659f93ee5bc0b9`),
  `ws-x-1800rpm-0.5s-run1-retry-decoded-summary.json` (SHA-256
  `fd09cfe5d8da7143a8c1e085cb541f7bed64295cadd3755b63f852e01798cf96`), and
  `ws-x-1800rpm-0.5s-run1-retry-decoded.svg` (SHA-256
  `a3d43b94441ad68224af9d6299718793a28206930d620a831a82d6a5076682b6`).
- The X/1,800 run is recorded as a successful command/STOP/coast-down exercise,
  with **target tracking incomplete within 0.5 s**. It did not exceed the
  requested 1,800 RPM target or the 3,000 RPM physical test ceiling. The next
  step is X/2,400 RPM for 0.5 s; wait for fresh measured settling after STOP.

## Browser-to-Cube command probe and remaining firmware unknowns — 2026-12-05

### A five-minute idle capture

- The requested manual-check observer ran from 21:54:42.935 through
  21:59:43.009 UTC. It saved 10,787 server messages, including 7,498 420-byte
  CBTM records, and sent one PING only. No motor-control command was sent by
  the observer.
- Across the capture all three requested RPM values stayed at zero, controller
  modes stayed at 0, faults stayed at 0, and CAN-drop count stayed at 0. This
  capture contains no manual movement. Pack voltage ranged 24.067–24.112 V.
- Raw trace:
  `chat_outputs/demo-probe-2026-12-05/ws-manual-check-session-2026-12-05.jsonl`,
  SHA-256 `c61b2a9c2f60f9803534e07e9bc8555559d43f13550756d54bf3d0f5affcc541`.

### Corrected web-page input semantics

- The live page source confirms that the number field's `change` event calls
  `define(axis, value)`, which sends the value after clamping and normalizing it.
  Pressing Enter commits that field. Leaving the field also commits it.
- The `+` and `−` buttons change the current target by 10% of the mode's full
  scale. In velocity mode this is 600 RPM; in torque mode it is 0.05 N·m. They
  are adjustment buttons, not a generic “send” action. Automation must enter a
  value and commit by Enter/blur without clicking `+` or `−` afterward.
- One attempted extended X run typed 1,800 RPM and then clicked `+`, producing
  an actual target sequence of 1,800 then 2,400 RPM. All recorded control ACKs
  were status 0; X peaked at 2,391.10 RPM, fault 0, and settled below 2 RPM for
  over 10 seconds by the end of the trace. Because it was a mixed-target run,
  it is not counted as a clean 1,800 RPM test. The complete raw trace is
  `chat_outputs/demo-probe-2026-12-05/ws-x-1800rpm-extended-run2.jsonl`,
  SHA-256 `94bde42d456df550339a7d824f64209260dad2b3fc25bbf3d6951edef13385ad`.

### Exact browser command capture

`tools/cubo_demo_browser_command_probe.js` is a read-only DevTools-console
snippet. It wraps the existing page's `WebSocket.send` method and records each
outgoing CBC1 frame with timestamp, exact bytes, sequence, command ID and all
six little-endian float32 arguments. It sends nothing and does not change the
payload. Install it by pasting its contents in the Edge DevTools Console; it
works with the current page connection and does not require a reload. After a
manual run, call `__cuboDemoCommandProbe.download()` in that console. Keep the
observer connected during the same interval. Example offline correlation after
downloading the browser JSON:

```bash
python3 tools/cubo_demo_trace_merge.py \
  --browser-tx /mnt/c/Users/nunot/Downloads/cubo-demo-browser-tx-TIMESTAMP.json \
  --server-log chat_outputs/demo-probe-2026-12-05/manual-session.jsonl \
  --output-prefix chat_outputs/demo-probe-2026-12-05/manual-session-correlated
```

Pair the downloaded JSON with the concurrent
`tools/cubo_demo_observer.py` JSONL log using
`tools/cubo_demo_trace_merge.py`. The offline merger matches browser commands
to CBA1 ACKs by command ID/sequence, derives the page's RPM or torque value from
the wheel mode and normalized arguments, and attaches the first following CBTM
sample. The server log retains exact incoming Cube frames and independent
measured telemetry. A matching ACK establishes Cube receipt/acceptance status;
CBTM shows the effective target and controller feedback.

### Information still unavailable from the supplied demo image

The browser-side capture plus the server-side observer expose the external
protocol and outcomes. They do **not** reveal the demo firmware's internal
function calls or CAN-FD transactions. The demo folder available here contains
prebuilt firmware without its matching C/C++ source. A same-build source tree
or an instrumented rebuild is needed to establish:

1. How the Cube parses CBC1 commands, validates the normalized values, and
   dispatches each command; the exact Cube-side clamp and mode transition.
2. The per-axis CAN bus, node ID, CAN-FD arbitration/data bitrate, BRS, frame
   fields/registers, and transmit result for each controller command.
3. Whether RPM is forwarded directly, converted to output turns/s, or passed
   through another trajectory/acceleration limit; the active controller-side
   speed, torque/current and watchdog settings.
4. The exact source/registers for CBTM measured velocity and whether the
   reported shaft/output speed includes any gearing conversion.
5. The internal stop path (zero target, mode 0, brake/coast, or combination),
   feedback-confirmation logic, connection-loss watchdog timing, and the
   reason a wheel can continue accelerating briefly after the browser clicks
   STOP.
6. How controller replies are matched to axes and how missing, stale, or
   invalid replies are represented before CBTM is published.

The next evidence sources, in order, are the exact demo firmware source/build
configuration, its existing documented diagnostic/log interface, read-only
controller configuration/register readback, and (if still needed) a verified
listen-only CAN-FD capture. The raw-CAN TCP bridge is an active interface, not
a passive tap; this probe does not open it. Never claim these internal details
from strings, ACKs or telemetry alone.

This browser command tap is not a firmware probe. To observe internal firmware
stages, the matching demo source must add structured trace events for command
receive/validation, target conversion, CAN transmit, controller reply/decode,
STOP/watchdog and telemetry publication. A trace added to our separate Cube
firmware would instrument only our implementation; it would not explain the
colleague's prebuilt demo image.

## Manual X-wheel telemetry capture — 2026-12-05 22:13–22:21 UTC

- A five-minute passive WebSocket capture ran from 22:13:33.790 through
  22:18:33.840 UTC. It received 10,753 Cube messages, including 7,492 CBTM
  records and 273 CBA1 acknowledgements. The observer sent one PING only. The
  browser command tap was not installed, so exact client-side CBC1 payload
  bytes were not captured; Cube ACKs and effective targets from CBTM were.
- All nonzero targets in this capture were on logical Wheel X. The observed
  target sequence was +1,180 RPM briefly, +3,280 RPM briefly, +3,330 RPM for
  about 2.28 s, then −2,960, −3,120 and −3,170 RPM. Y and Z targets remained
  zero. Each observed non-PING ACK returned status 0: SET_WHEEL_MODES (22),
  SET_MODE (1), and SET_PWM (51). No STOP ACK was present in the capture; its
  final telemetry still reported an X target of −3,170 RPM.
- X measured speed ranged **−3,160.87 to +3,321.60 RPM**. The requested and
  measured speeds therefore crossed the previously specified 3,000 RPM test
  ceiling in both sign/direction cases. This is recorded as an operator-run
  manual check, not as an authorized 3,000 RPM capped test. Do not repeat this
  range until the target/limit procedure is reviewed. X maximum absolute Q
  current was 1.886 A. Y measured −1.86…+1.66 RPM; Z measured −5.55…+4.52 RPM.
  All controller faults were zero, CAN-drop count stayed zero, and pack voltage
  ranged 23.919–23.980 V. Wheel X was in moteus mode 10 during its command; that
  mode is distinct from the browser's Velocity selector.
- Raw capture:
  `chat_outputs/demo-probe-2026-12-05/ws-manual-check-session-2026-12-05-02.jsonl`,
  SHA-256 `4aee98da4669223e19583822971c5cd34383b9fb25caf9903780f6b6f85d48ea`.
  The offline decoder produced:
  `ws-manual-check-session-2026-12-05-02-decoded-telemetry.csv` (SHA-256
  `600dd9edbce6f1698b0c3c0586686f0086b4f90122ed02ef8b1fdf0b8a4a4db1dc`),
  `ws-manual-check-session-2026-12-05-02-decoded-acks.csv` (SHA-256
  `8286d8b63f596eeab3bfcb4a009edfdd7453f6d333b75e9ab040dc8e316209bd`), and
  `ws-manual-check-session-2026-12-05-02-decoded-summary.json` (SHA-256
  `6c7c07aa4fb93bfd1a73c21293db867245ffb7c9f47b7be9fc6109020df796a4`).
- A later six-second read-only capture from 22:20:50.856–22:20:56.800 UTC
  showed all targets zero, all controllers mode 0, faults zero, X/Y/Z speed ranges were −1.39…+1.50, −1.04…+1.54 and
  −1.97…+2.20 RPM, respectively, and zero CAN drops. Pack voltage was 23.921–23.922 V.
  This verifies the Cube was back at measured idle after the manual check.
  Evidence:
  `chat_outputs/demo-probe-2026-12-05/ws-after-manual-stop-check.jsonl`,
  SHA-256 `7bd079ab0467dbece7fb46e560d43ed9f9eaf48f35ac45e7e6045c8d2cf6dcab`.

The operator previously identified positive logical X as the physical X wheel.
This capture did not include a new visual wheel/direction confirmation. The
capture establishes the controller-reported target and measured-speed path;
it still does not expose firmware-internal CAN frames or the demo's hidden
command/watchdog implementation.
