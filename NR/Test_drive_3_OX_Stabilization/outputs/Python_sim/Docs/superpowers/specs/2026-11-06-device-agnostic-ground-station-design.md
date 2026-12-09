# Device-agnostic Ground Station - design (ICD 0.5 revision)

Date: 2026-11-06. Status: **draft for user review**. Scope: Ground Station (GS), simulator, `tmtc_commands.py`,
ICD 0.5 (still a draft, edited in place), tests. ICD 0.2 and 0.3 stay unchanged.

## 1. Intent and confirmed decisions

Goal: the GS drives the REAL cube over Wi-Fi exactly as it drives the simulator. The GS carries no command that
manipulates the simulation; it only commands the cube's own movement and control.

| Decision | Source |
|---|---|
| Movements: turn by an angle, spin at a rate about an axis, return to zero, emergency stop (plus existing hold, search, gains) | user |
| Sensor: magnetometer only. Absolute reference = magnetic north (yaw). "Zero" = magnetic north | user |
| Camera: the device sends only the detected point position (`CAMERA_DATA`). No video, no camera build-out | user |
| `GET_CAPABILITIES`: yes. The GS adapts to what the device reports | user |
| Link: Wi-Fi only. The cube (ESP32-S3) is the TCP server, the existing TCP/NDJSON protocol is used as is. No bridge program | user |
| `STOP` latches (see 4.1) and does not brake | assistant proposal, confirmed scope message |

Out of scope: firmware implementation (this repo only has the C1 startup skeleton; the simulator is the reference
implementation), camera/video, serial or radio transports, real-hardware tuning of presets.

## 2. Removed from the GS and the ICD

* Commands `RESET_SIMULATION`, `PLACE_POINT`, `CLEAR_POINT`: removed from `tmtc_commands.py`, ICD 0.5, GS
  (`app.py`, `control_panel.py`, `README`), simulator dispatch and tests. A client sending them gets
  `ACK accepted=false` (unknown ID) like any other unknown command.
* Fields `point_placed` in `CONTROL_STATUS` and `CAMERA_DATA`: removed (a real cube cannot know a point was
  "placed"). `point_visible` stays.
* GS wording "simulator" becomes "cube / device" wherever the device may be real. Where the text is only true for
  the simulator (preset provenance), it says so.

Scene control moves to the simulator only (section 7).

## 3. Message vocabulary (additions and changes)

All payloads are JSON objects with exactly the listed fields; 1024-byte frame limit applies. Single source of truth:
`tmtc_commands.py`.

### 3.1 New commands (GS -> device)

| msg_id | fields | meaning |
|---|---|---|
| `STOP` | `{}` | Emergency stop. Command zero torque on all wheels and enter mode `STOPPED` (latched, 4.1). |
| `TURN_BY` | `axis` (`YAW`/`PITCH`/`ROLL`), `delta_deg` (-180..180, nonzero), `rate_deg_s` (1..90, default 20) | Rotate by `delta_deg` about the body axis (YAW = body Z, PITCH = body Y, ROLL = body X) relative to the current attitude, slew at most `rate_deg_s`. On completion the mode becomes `HOLD`. |
| `SPIN` | `axis`, `rate_deg_s` (-90..90, \|rate\| >= 1) | Rotate continuously at a body rate about the axis until `STOP`, `HOLD` or another motion command. Rate is clamped to 80 % of the slew limit (same rule as `SEARCH_START`); `detail` shows the applied rate. |
| `RETURN_TO_ZERO` | `{}` | Slew to the zero attitude: yaw = magnetic north (heading 0), roll and pitch = the device's level reference. On completion `HOLD`. |
| `GET_CAPABILITIES` | `{}` | Device answers `ACK` then `CAPABILITIES`. |

`POINT_AT`, `SEARCH_START`, `SEARCH_STOP`, `HOLD`, `SET_CONTROL_GAINS`, `SET_CONTROL_TELEMETRY` keep their current
payloads. `POINT_AT` stays in the vocabulary; a device that cannot do it (the real cube, which has no tilt
reference) omits it from its capabilities.

`ACK accepted=true` still means "applied", never "finished". Progress comes from `CONTROL_STATUS`.

### 3.2 New downlink messages (device -> GS)

`CAPABILITIES` (answer to `GET_CAPABILITIES`, always sent, no opt-in needed because only 0.4 clients ask):

```json
{"device":"SIMULATOR","icd":"0.5","commands":["STOP","TURN_BY","SPIN","RETURN_TO_ZERO","POINT_AT","SEARCH_START",
 "SEARCH_STOP","HOLD","SET_CONTROL_GAINS","SET_CONTROL_TELEMETRY","GET_CAPABILITIES"],
 "limits":{"delta_deg":[-180,180],"spin_rate_deg_s":[-72,72],"turn_rate_deg_s":[1,90],"kp_nm_rad":[0.005,1.0]},
 "sensors":["MAGNETOMETER"],"zero_reference":"MAGNETIC_NORTH","camera":"POINT_ONLY",
 "link_loss_action":"HOLD"}
```

* `device`: `SIMULATOR` or `CUBE`. `limits`: only the ranges the device narrows below the ICD defaults; the GS
  falls back to the ICD range for any limit not listed. Must fit 1024 bytes (tested).
* `commands` may name commands this GS does not know (a newer device); the GS ignores unknown names. The simulator
  derives `spin_rate_deg_s` and `turn_rate_deg_s` from its current gains (spin <= 80 % of the slew limit, turn <= the
  slew limit, both capped at 90 deg/s); the GS asks again after an accepted `SET_CONTROL_GAINS`.
* A device that answers `GET_CAPABILITIES` with `ACK accepted=false` is treated as `device = UNKNOWN` with the
  full ICD ranges and all 0.5 commands enabled (it will reject what it cannot do).

`COMMAND_REJECTED`: sent right after every `ACK accepted=false` of a 0.4 command (not for `GET_STATUS` or unknown IDs):

```json
{"ref_seq":17,"reason":"OUT_OF_RANGE","detail":"delta_deg must be in [-180, 180]"}
```

`reason` in `UNSUPPORTED` (device cannot do it), `BAD_PAYLOAD` (missing, extra or wrongly typed field),
`OUT_OF_RANGE`, `NOT_ALLOWED_NOW` (latched stop, 4.1). `detail` <= 80 chars. The ICD 0.2 `ACK` is unchanged.

### 3.3 `CONTROL_STATUS` change

`mode` gains `TURN`, `SPIN`, `RETURN`, `STOPPED` (existing: `EXTERNAL`, `HOLD`, `POINT`, `SEARCH`, `LOCKED`).
`point_placed` is removed. Since 0.5 is an unadopted draft and the stream is opt-in per session, no compatibility
shim is kept.

### 3.4 Both new downlink IDs are reserved

Sending `CAPABILITIES` or `COMMAND_REJECTED` in the command direction closes the session, like the other reserved IDs.

## 4. Behaviour (reference implementation in `Simulator/pointing3d.py`)

### 4.1 Emergency stop
`STOP` zeroes the applied wheel torques every tick and sets mode `STOPPED`. It does **not** brake: the body
keeps its angular velocity (momentum is conserved), `HOLD` is the braking command. While `STOPPED` the device
rejects `TURN_BY`, `SPIN`, `RETURN_TO_ZERO`, `POINT_AT`, `SEARCH_START` with `COMMAND_REJECTED NOT_ALLOWED_NOW`.
`SEARCH_STOP` is accepted as a no-op (the latch stays). `HOLD` clears the latch and actively holds the attitude;
`SET_CONTROL_*` and `GET_CAPABILITIES` are always accepted. `STOP` is accepted in every mode, including `EXTERNAL`.

### 4.2 Turn / spin / return
* Each is a reference-trajectory generator feeding the existing rate-limited PID (same architecture as the search
  legs); the integral term is reset on every motion command (existing rule).
* `TURN_BY`: reference = current attitude composed with the rotation about the named body axis. Mode `TURN` until
  the attitude error is below 2 degrees and body rate is small, then `HOLD` ("turn complete").
* `SPIN`: reference advances at the applied rate; `wheel_limited` is reported if a wheel saturates.
* `RETURN_TO_ZERO`: mode `RETURN` until within 2 degrees, then `HOLD`. In the simulator, zero = identity quaternion
  (heading world +X, level), documented as the simulated magnetic north.
* A new motion command replaces the running one. `SEARCH_STOP` and `HOLD` end any of them.

### 4.3 Link loss
When the TCP session closes while the device is in `SPIN`, `TURN`, `RETURN` or `SEARCH`, it enters `HOLD`
(`link_loss_action: "HOLD"`). Wi-Fi drops are expected and a spinning cube must not run away. Implemented in the
simulator now; the capability field lets the firmware report its own action.

## 5. Ground Station

* **Connect flow:** after connecting, the GS sends `SET_CONTROL_TELEMETRY enabled=true` then `GET_CAPABILITIES`.
  The result lives in one pure module (`Ground_Station/ground_station/capabilities.py`, no Tk): device kind, enabled commands,
  effective limits.
* **MOTION panel** (replaces the POINT IN THE WORLD / SIMULATION blocks of the CONTROL tab): axis choice, delta
  entry + `TURN BY`, rate entry + `SPIN`, `RETURN TO ZERO`, `HOLD`, search block as today. Controls of commands
  not in the capabilities are disabled with a tooltip text; entry fields and sliders use the effective limits.
* **STOP** is a large red button always visible in the window header (not only on the CONTROL tab) and bound to the
  Escape key. It sends `STOP` immediately with no confirmation dialog and works whenever the session is connected.
* **Rejection feedback:** `COMMAND_REJECTED` is shown in the event log and the MOTION panel note, with the reason.
* **Status:** the zero reference and device kind are shown in the panel header. If `zero_reference` is
  `MAGNETIC_NORTH` the panel carries the note "heading follows the magnetometer; metal and mains wiring can shift it".
* **Presets:** built-ins keep their numbers but are labelled "measured on the simulator only". User presets: save the
  current slider values under a name and load them; stored as JSON in the user's home directory
  (`~/.cube_adcs_presets.json`), validated against the effective limits on load, a bad file is ignored with a log line.
  The file logic is pure (testable without Tk).
* README: control vocabulary list updated, the "no invented commands" paragraph rewritten to point at ICD 0.5.

## 6. ICD 0.5 document

Edit `Docs/TMTC_ICD_v0.5.md` in place: section 1 scope becomes "any device implementing the command set; the
simulator `webcam3d` profile is the reference"; section 2 table updated (3.1); new sections for `CAPABILITIES`,
`COMMAND_REJECTED`, stop/turn/spin semantics, link loss; compatibility section states that removing the three
simulation commands and `point_placed` is a draft revision.

## 7. Simulator-only scene control (outside the ICD)

The scene (dark point, reset) is edited only from the simulator's local page and command line:

* `ScenarioInbox` gets actions `scene_point`, `scene_clear`, `scene_reset` with strict validation, delivered through
  the same bounded queue as the webcam events, never by TMTC. Same-origin rules of the dashboard apply.
* New POST routes `/api/scene/point`, `/api/scene/clear`, `/api/scene/reset` and a small SCENE block on the page
  (azimuth/elevation entries, buttons) in `Simulator/web`.
* Command-line flag `--scene-point AZ,EL` places a point at start.
* Scenario handling reuses the logic of the removed `PLACE_POINT`/`CLEAR_POINT`/`RESET_SIMULATION` branches.
* Simulator files keep CRLF line endings.

## 8. Testing

* Baseline: 204 tests pass today (30 skipped network tests need `ADCS_NETWORK_TESTS=1`). All existing tests keep
  passing except those that referenced the removed commands/field; those are rewritten, not deleted silently.
* `tmtc_commands`: validation of the five new commands (ranges, axis enum, nonzero delta, spin sign), removed
  commands rejected as unknown, `CAPABILITIES` and `COMMAND_REJECTED` payload validators, `CAPABILITIES` <= 1024 bytes.
* Reason mapping: `validate_command` raises a `ValueError` subclass carrying the reason code.
* Simulator behaviour: `TURN_BY` ends within 2 degrees of the expected attitude, `SPIN` reaches the applied rate,
  `RETURN_TO_ZERO` reaches identity, `STOP` keeps body rate while applied torque is zero, latch rejects motion and
  `HOLD` clears it, link loss ends in `HOLD`.
* Endpoint/session: ACK order, `COMMAND_REJECTED` follows ACK false, reserved-ID closure, `GET_CAPABILITIES`.
* GS (stubbed tkinter as today, plus pure modules): capabilities parsing and fallback, preset save/load, STOP always sent.
* Scene control: inbox validation, routes, flag; the GS no longer exposes the three removed calls.
* The real Tkinter window was never run (no Tkinter in the sandbox); layout stays unverified and is stated as such
  in the delivery note.

## 9. Delivery order (for the implementation plan)

1. `tmtc_commands.py` + ICD 0.5 text + reason codes (tests first).
2. Simulator: new commands, stop latch, link loss, `CAPABILITIES`/`COMMAND_REJECTED`, removal of the three commands.
3. Simulator-local scene control (inbox, routes, page, flag).
4. GS: capabilities module, MOTION panel, STOP button, rejection feedback, wording, presets save/load, README.
5. Full test run, update documentation (`Simulator/README.md`, `Docs/Simulator/WEBCAM_3D.md`).

## 10. Risks and open points

* Magnetometer-only heading can be off by tens of degrees indoors; the GS only warns, it cannot correct it.
* Without a tilt reference the real cube cannot know roll and pitch absolutely; `RETURN_TO_ZERO` for those axes is
  relative to the device's own level reference, to be defined by the firmware team.
* `STOP` does not brake and latches; if the user wants a braking emergency stop or a non-latching one, only
  section 4.1 changes.
