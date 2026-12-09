# Device-agnostic Ground Station Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The Ground Station (GS) drives a real cube over Wi-Fi exactly as it drives the simulator: it sends only the cube's own movement and control commands, and adapts to what the device reports.

**Architecture:** `tmtc_commands.py` stays the single command vocabulary. The simulator (`Simulator/pointing3d.py`, `Simulator/endpoint.py`) is the reference implementation of the new commands (`STOP`, `TURN_BY`, `SPIN`, `RETURN_TO_ZERO`, `GET_CAPABILITIES`) and of two new downlink messages (`CAPABILITIES`, `COMMAND_REJECTED`). Scene editing (point, reset) moves out of the protocol into the simulator's local web page. The GS gets a pure `capabilities` module, a MOTION panel and an always-visible STOP button.

**Tech Stack:** Python 3.10+ standard library only (Tkinter for the GS), `unittest`, plain JS for the simulator page.

**Spec:** `Docs/superpowers/specs/2026-11-06-device-agnostic-ground-station-design.md`

## Global Constraints

- Run all tests from the repo root: `python3 -m unittest discover -s Tests` (baseline: 204 tests, OK, skipped=30). Network tests need `ADCS_NETWORK_TESTS=1`.
- ICD 0.2 and 0.3 and the ACK payload (`{"ref_seq","accepted"}`) stay unchanged. ICD 0.5 (`Docs/TMTC_ICD_v0.5.md`) is edited in place; it is a draft.
- Frame limit: 1024 JSON bytes per message (`tmtc_protocol`).
- `ACK accepted=true` means applied, never finished. Progress comes from `CONTROL_STATUS`.
- Simulator files under `Simulator/` use CRLF line endings: keep them (check with `file <path>` after editing; Python files must still say "CRLF"). GS, tests and docs are LF. Check each file's existing endings before editing.
- GS is Tkinter + standard library only; code, docs and UI text are English.
- Tkinter 8.6 is available on this machine. GS app tests must skip (not fail) when `tkinter.Tk()` raises `TclError`.
- The project is not a git repository: every task ends with a full-suite run instead of a commit. If git is initialised later, commit per task.
- No abbreviation without explanation in docs and UI hints (user preference): spell out ICD, ACK, PID, GS where first used in each doc.

## Review Focus

Inputs the spec implies but its main flow does not exercise; each has a test in the named task.

1. `TURN_BY` with `delta_deg` 0 (rejected) and exactly ±180 (accepted, reaches the opposite heading) - Task 3.
2. `STOP` sent twice, from `EXTERNAL`, and from every motion mode: idempotent, always accepted, torque stays zero - Task 3.
3. Wi-Fi drop during `SPIN`, then reconnect: the cube is in `HOLD`, the new session does not resume motion and telemetry opt-in is off - Task 4.
4. Device answers `GET_CAPABILITIES` with garbage, with `ACK accepted=false`, with an unknown command name, or never: GS stays usable (`UNKNOWN`, full ICD ranges), no exception - Task 6.
5. `SPIN` that saturates a wheel: `wheel_limited` is reported, telemetry stays finite and valid - Task 3.

## File Structure

| File | Responsibility |
|---|---|
| `tmtc_commands.py` (modify) | vocabulary, `CommandError` + reason codes, validators for `CAPABILITIES` and `COMMAND_REJECTED` |
| `Simulator/pointing3d.py` (modify) | turn/spin/return/stop behaviour, scene methods, `capabilities()`, `link_lost()` |
| `Simulator/endpoint.py` (modify) | `GET_CAPABILITIES`, `COMMAND_REJECTED`, reserved IDs, reason mapping |
| `Simulator/server.py` (modify) | call `scenario.link_lost()` on disconnect; `--scene-point`; inbox with scene enabled |
| `Simulator/scenario_input.py`, `Simulator/dashboard.py` (modify), `Simulator/web/scene.js` (create), `Simulator/web/index.html`, `Simulator/web/dashboard.css` (modify) | simulator-local scene control |
| `Ground_Station/ground_station/capabilities.py` (create) | pure device-capability model |
| `Ground_Station/ground_station/control.py` (modify) | presets: provenance label, user presets save/load |
| `Ground_Station/ground_station/app.py`, `Ground_Station/ground_station/control_panel.py` (modify) | command API, connect flow, MOTION panel, STOP button, wording |
| `Docs/TMTC_ICD_v0.5.md`, `Ground_Station/ground_station/README.md`, `Simulator/README.md`, `Docs/Simulator/WEBCAM_3D.md` (modify) | documentation |
| `Tests/test_tmtc_commands.py`, `Tests/test_control_commands.py` (modify); `Tests/test_scene_control.py`, `Tests/test_ground_station_device.py`, `Tests/test_ground_station_app.py` (create) | tests |

---

### Task 1: Vocabulary additions and reason codes (additive)

**Files:**
- Modify: `tmtc_commands.py`
- Test: `Tests/test_tmtc_commands.py`

**Interfaces:**
- Produces:
  - `REASONS = ("UNKNOWN_COMMAND", "BAD_PAYLOAD", "OUT_OF_RANGE", "UNSUPPORTED", "NOT_ALLOWED_NOW")`
  - `class CommandError(ValueError)` with `__init__(self, reason: str, message: str)` and attribute `.reason`
  - `AXES = ("YAW", "PITCH", "ROLL")`; `MOTION_COMMANDS = ("TURN_BY", "SPIN", "RETURN_TO_ZERO", "POINT_AT", "SEARCH_START")`
  - `CONTROL_MODES` extended with `"TURN", "SPIN", "RETURN", "STOPPED"` (keep existing five)
  - New `COMMANDS` entries (payloads per spec 3.1): `STOP {}`, `TURN_BY {axis, delta_deg -180..180 min_abs 1e-6 required, rate_deg_s 1..90 default 20}`, `SPIN {axis, rate_deg_s -90..90 min_abs 1.0 required}`, `RETURN_TO_ZERO {}`, `GET_CAPABILITIES {}`; each with a valid `example`
  - `Field` gains `min_abs: float | None = None`; `_number(...)` accepts `min_abs=`
  - `validate_command` raises `CommandError`: unknown ID -> `UNKNOWN_COMMAND`; non-object, missing, extra, wrong type, NaN/inf, bool-as-number, bad enum -> `BAD_PAYLOAD`; outside range or below `min_abs` -> `OUT_OF_RANGE`
  - `DEVICES = ("SIMULATOR", "CUBE")`, `ZERO_REFERENCES = ("MAGNETIC_NORTH", "POWER_ON", "NONE")`, `CAMERA_KINDS = ("POINT_ONLY", "NONE")`, `LINK_LOSS_ACTIONS = ("HOLD", "STOP", "NONE")`
  - `validate_capabilities(data) -> True` (exact keys `device, icd, commands, limits, sensors, zero_reference, camera, link_loss_action`; `commands` = list of at most 40 strings, unknown names allowed; `limits` = dict of str -> `[lo, hi]` finite numbers with lo <= hi; `sensors` = list of strings; enums as above)
  - `validate_command_rejected(data) -> True` (exact keys `ref_seq` non-negative int, `reason` in `REASONS`, `detail` str of 1..80 chars)
  - `RESPONSES = ("CONTROL_STATUS", "CAMERA_DATA", "CAPABILITIES", "COMMAND_REJECTED")`
- Old commands, `point_placed` and the old validators' behaviour stay as they are in this task.

- [ ] **Step 1: Write failing tests** in `Tests/test_tmtc_commands.py`: `test_new_commands_have_valid_examples` (the existing example test already covers it once entries exist), `test_turn_by_and_spin_ranges` (accept `TURN_BY {"axis":"YAW","delta_deg":180}` and `-180`; reject delta `0`, `181`, axis `"X"`, `rate_deg_s` `0.5`; accept `SPIN {"axis":"ROLL","rate_deg_s":-90}`; reject spin rate `0`, `0.5`, `91`), `test_reason_codes` (assert `.reason` for: `NOPE` -> `UNKNOWN_COMMAND`; `HOLD` with `{"x":1}` -> `BAD_PAYLOAD`; `SET_CONTROL_GAINS` `{"kp_nm_rad": True}` -> `BAD_PAYLOAD`; `TURN_BY` delta `0` -> `OUT_OF_RANGE`; `POINT_AT` elevation `91` -> `OUT_OF_RANGE`), `test_capabilities_validator` (a valid payload as in spec 3.2 passes and encodes under 1024 bytes via `tmtc_protocol.encode_message`; rejects: extra key, `device:"ROVER"`, limits `[5,1]`, a non-list `commands`, 41 commands; accepts an unknown command name), `test_command_rejected_validator` (reject reason `"NOPE"`, empty detail, detail of 81 chars, negative `ref_seq`).
- [ ] **Step 2: Run** `python3 -m unittest tests.test_tmtc_commands -v` -> new tests FAIL (names undefined).
- [ ] **Step 3: Implement** the interfaces above in `tmtc_commands.py`. Approach: raise `CommandError` at each existing `raise ValueError` site with the reason from the Interfaces list; implement `min_abs` as an extra check after the range check.
- [ ] **Step 4: Run** `python3 -m unittest discover -s Tests` -> all pass (204 old + new; nothing else changed).

---

### Task 2: Simulator-local scene control

**Files:**
- Modify: `Simulator/pointing3d.py`, `Simulator/scenario_input.py`, `Simulator/dashboard.py`, `Simulator/server.py`, `Simulator/web/index.html`, `Simulator/web/dashboard.css`
- Create: `Simulator/web/scene.js`
- Test: `Tests/test_scene_control.py` (create)

**Interfaces:**
- Produces:
  - `ThreeAxisTrackingScenario.scene_place_point(azimuth_deg: float, elevation_deg: float) -> None` (same effect as the current `PLACE_POINT` branch, including the hand-over to `HOLD` when `_cmd_mode is None`; validates ranges -180..180 / -90..90, raises `ValueError`)
  - `ThreeAxisTrackingScenario.scene_clear_point() -> None` (current `CLEAR_POINT` branch)
  - `ThreeAxisTrackingScenario.scene_reset() -> None` (calls `self.reset()`; afterwards `control_status()["mode"] == "EXTERNAL"`)
  - `ScenarioInbox(..., scene_enabled: bool = False)`; `submit("scene_point", {"azimuth_deg","elevation_deg"})`, `submit("scene_clear", {})`, `submit("scene_reset", {})` produce `Observation` events of the same `kind`; with `scene_enabled=False` they raise `InputError(..., 404)`; bad numbers raise `InputError`
  - `ThreeAxisTrackingScenario._accept_events` handles kinds `scene_point/scene_clear/scene_reset` before the `_cmd_mode is not None` skip, so they apply in every control mode
  - Dashboard POST routes `/api/scene/point`, `/api/scene/clear`, `/api/scene/reset` (same-origin and body rules as `/api/scenario/*`); server creates `ScenarioInbox(scene_enabled=True)` only for profile `webcam3d`
  - CLI `--scene-point AZ,EL` (webcam3d only; other profiles exit with a clear argparse error)
  - A hidden-by-default SCENE panel in `index.html` (azimuth and elevation entries, PLACE POINT, CLEAR POINT, RESET SIMULATION), unhidden by `scene.js` when `/api/state` reports `dimensions === 3`; `scene.js` registered like the other assets in `dashboard.py` `ASSETS`

- [ ] **Step 1: Write failing tests** in `Tests/test_scene_control.py`: `test_scene_place_point_makes_the_cube_hold_and_camera_sees_it` (place at az 0 el 0: `control_status()["mode"] == "HOLD"`, after 1 s of `step(10_000)` x100 `camera_data()["point"]` is not None); `test_scene_clear_while_locked_holds`; `test_scene_reset_returns_to_external_and_keeps_gains` (set gains kp .2 first); `test_inbox_scene_actions_are_validated` (kp 200 az rejected, NaN rejected, non-dict rejected, disabled inbox gives status 404); `test_scene_events_apply_in_commanded_mode` (put the scenario in `POINT`, enqueue a `scene_point` event through `scenario.enqueue(inbox.drain(), process_origin_ns=0)`, step, assert the point exists); `test_dashboard_scene_routes` (follow the pattern of the existing `/api/scenario` POST tests in `Tests/test_dashboard.py` / `Tests/test_dashboard_network.py`: accepted 202 for valid body, 403 without same-origin, 404 route when inbox lacks scene); `test_scene_point_flag_parses` (argparse helper accepts `"120,10"`, rejects `"x"`, `"200,0"`).
- [ ] **Step 2: Run** `python3 -m unittest tests.test_scene_control -v` -> FAIL.
- [ ] **Step 3: Implement** the scenario methods by moving the logic out of the `PLACE_POINT`/`CLEAR_POINT` branches in `apply_command` (leave those branches in place until Task 5). `scene_reset` is applied at the start of the next `step`: check that `step()` keeps no stale locals across `reset()` (it replaces `__dict__`, which also drops queued events: acceptable, say so in a comment).
- [ ] **Step 4: Implement** inbox actions, dashboard routes, server wiring and flag, `scene.js` and the HTML/CSS panel (match the existing panel markup and CSS tokens; no inline script, the CSP only allows `script-src 'self'`). Page text: "SIMULATOR SCENE · local only, not sent over TMTC (the telemetry/telecommand protocol)".
- [ ] **Step 5: Run** the full suite -> OK. Manual check: `python3 -m Simulator --profile webcam3d --gui --no-browser`, open the printed URL, place a point, confirm `curl -s localhost:8000/api/state` shows `target_direction_world` set (run with a free port as in `Docs/Simulator/WEBCAM_3D.md`).

---

### Task 3: Simulator motion behaviour

**Files:**
- Modify: `Simulator/pointing3d.py`
- Test: `Tests/test_control_commands.py`

**Interfaces:**
- Consumes: `validate_command`, `CommandError`, `AXES`, `MOTION_COMMANDS` (Task 1).
- Produces:
  - Module constants `COMPLETE_TOLERANCE_RAD = math.radians(2.)`, `COMPLETE_RATE_RAD_S = .02`, `AXIS_VECTORS = {"YAW": (0., 0., 1.), "PITCH": (0., 1., 0.), "ROLL": (1., 0., 0.)}` (body axes, right-hand rotation)
  - `quaternion_multiply(a, b) -> tuple` (Hamilton wxyz) and `rotate_about_body_axis(q, axis: str, angle_rad: float) -> tuple` (= `q * rotation(axis, angle)`, normalised)
  - `apply_command` handles `STOP`, `TURN_BY`, `SPIN`, `RETURN_TO_ZERO`; modes `TURN`, `SPIN`, `RETURN`, `STOPPED` appear in `control_status()["mode"]`
  - `_slew_reference(self, desired, limit_rad_s=None)` (optional per-command limit, default controller limit)
  - `capabilities(self) -> dict` valid for `validate_capabilities`: `device "SIMULATOR"`, `icd "0.4"`, `commands` = every name in `COMMANDS` that the simulator executes (all of them), `limits` = `{"spin_rate_deg_s": [-s, s], "turn_rate_deg_s": [1.0, t]}` with `s = min(90, .8*slew_deg_s)`, `t = min(90, slew_deg_s)`, `sensors ["MAGNETOMETER"]`, `zero_reference "MAGNETIC_NORTH"`, `camera "POINT_ONLY"`, `link_loss_action "HOLD"`
  - `link_lost(self) -> None`

Rules (spec 4): `TURN_BY` goal = `rotate_about_body_axis(current reference-or-attitude, axis, radians(delta))`, slewed at `min(rate, controller limit)`; completes to `HOLD` ("Turn complete") when attitude error < `COMPLETE_TOLERANCE_RAD` and `|body rate| < COMPLETE_RATE_RAD_S`. `SPIN` advances the reference by `rate*dt` about the body axis each 10 ms tick, rate clamped to `.8*slew limit` keeping its sign, `detail` states the applied rate (<= 80 chars). `RETURN_TO_ZERO` goal = identity quaternion, same completion rule, mode `RETURN`. `STOP` sets mode `STOPPED`, zero requested torque in `_control_commanded`, clears `_search` and `_integral`; accepted in every mode incl. `EXTERNAL`. While `STOPPED`: `TURN_BY/SPIN/RETURN_TO_ZERO/POINT_AT/SEARCH_START` raise `CommandError("NOT_ALLOWED_NOW", ...)`, `SEARCH_STOP` returns `True` and keeps the latch, `HOLD` clears it, `SET_CONTROL_GAINS` works. `link_lost()`: modes `TURN/SPIN/RETURN/SEARCH/POINT/LOCKED` -> `HOLD`; `STOPPED`, `HOLD`, `EXTERNAL` unchanged.

- [ ] **Step 1: Write failing tests** (new class `MotionCommandTests`, helpers `run` and `pointing_error_deg` already exist): `test_turn_by_yaw_90_ends_in_hold_facing_world_plus_y` (after 20 s forward vector within 2 degrees of `(0,1,0)`, mode `HOLD`, `"complete"` in detail); `test_two_turns_compose_relative_to_the_current_attitude` (+45 twice -> 90); `test_turn_by_respects_its_rate` (90 degrees at 10 deg/s: after 4 s mode `TURN` and less than 45 degrees turned); `test_turn_by_zero_is_rejected_and_180_both_ways_work` (delta 0 -> `CommandError.reason == "OUT_OF_RANGE"`; +180 and -180 both end facing world -X within 2 degrees); `test_spin_reaches_the_requested_rate` (15 deg/s about YAW; after 12 s the mean body rate z over the next 3 s is within 10 % of 0.2618 rad/s; if default wheel limits saturate, raise `max_wheel_rad_s` with `SET_CONTROL_GAINS` in the test and say so in a comment); `test_spin_rate_is_clamped_and_reported` (slew 20 deg/s, spin 60 -> `"16.0"` in detail); `test_spin_that_saturates_a_wheel_reports_it_and_stays_valid` (`max_wheel_rad_s` 5, spin 40 deg/s for 10 s: `wheel_limited` is True at least once, `validate_control_status` passes every step, all rates finite); `test_return_to_zero_reaches_identity_and_holds`; `test_stop_zeroes_torque_and_keeps_the_body_rate` (spin, STOP, 2 s: every applied torque is 0 and body rate z unchanged within 1e-6); `test_stop_is_idempotent_and_accepted_in_every_mode` (STOP twice; STOP from `EXTERNAL`, `HOLD`, `POINT`, `SEARCH`, `TURN`, `SPIN`, `RETURN`); `test_stopped_latch` (each latched command raises `NOT_ALLOWED_NOW`; `SEARCH_STOP` keeps `STOPPED`; gains accepted; `HOLD` -> `HOLD`); `test_link_lost`; `test_capabilities_payload`.
- [ ] **Step 2: Run** `python3 -m unittest tests.test_control_commands -v` -> new tests FAIL.
- [ ] **Step 3: Implement** the helpers, state and dispatch in `pointing3d.py`; reuse `limit_attitude`, `attitude_error_body`, `point_attitude`; keep the existing integral-reset and reference-initialisation lines at the top of the "remaining commands" block.
- [ ] **Step 4: Run** the full suite -> OK.

---

### Task 4: Endpoint: capabilities, rejection reasons, link loss

**Files:**
- Modify: `Simulator/endpoint.py`, `Simulator/server.py`
- Test: `Tests/test_control_commands.py` (class `EndpointCommandTests`), `Tests/test_simulator_network.py` (gated)

**Interfaces:**
- Consumes: `CommandError`, `validate_capabilities`, `validate_command_rejected` (Task 1); `scenario.capabilities()`, `scenario.link_lost()` (Task 3).
- Produces:
  - `RESERVED_RESPONSES` includes `"CAPABILITIES"` and `"COMMAND_REJECTED"`
  - `CommandSession._execute(self, msg_id, data) -> tuple[bool, str | None, str | None]` = `(accepted, reason, detail)`; legacy scenarios (no `apply_command`, `capabilities` or `control_status`) give `(False, "UNSUPPORTED", ...)`; `ValueError` without `.reason` maps to `BAD_PAYLOAD`; `detail` truncated to 80 chars
  - For commands in `COMMANDS` only: after `ACK accepted=false` the session emits `COMMAND_REJECTED` in the same `emit` transaction (consecutive `seq`); `GET_STATUS` and unknown IDs get only the ACK
  - `GET_CAPABILITIES` accepted -> `ACK` then `CAPABILITIES` (validated, <= 1024 bytes) in one transaction
  - `SimulatorServer._disconnect` calls `scenario.link_lost()` when the scenario has it (`server.py:118`)

- [ ] **Step 1: Write failing tests** (extend `EndpointCommandTests`): `test_rejected_command_is_followed_by_command_rejected` (kp 99 -> frames `[ACK false, COMMAND_REJECTED]`, seq consecutive, `ref_seq` matches, reason `OUT_OF_RANGE`, `validate_command_rejected` passes); `test_rejection_reasons` (`HOLD {"x":1}` -> `BAD_PAYLOAD`; legacy `FixtureScenario` session `HOLD` -> `UNSUPPORTED`; after `STOP` a `TURN_BY` -> `NOT_ALLOWED_NOW`); `test_unknown_ids_and_bad_get_status_only_get_an_ack`; `test_get_capabilities` (ACK then `CAPABILITIES`, valid, `len(json.dumps(frame)) <= 1024`; legacy -> `[ACK false, COMMAND_REJECTED UNSUPPORTED]`); `test_capabilities_and_command_rejected_are_reserved_in_the_command_direction`; `test_link_loss_during_spin_holds_and_reconnect_does_not_resume` (use a `SimulatorServer` with a stub connection object exposing `.sock.close()`, or the gated network test if a stub is not feasible: start spin, drop, assert mode `HOLD`, new `endpoint.new_session(0).control_telemetry is False`).
- [ ] **Step 2: Run** `python3 -m unittest tests.test_control_commands -v` -> FAIL.
- [ ] **Step 3: Implement** the changes above; update the existing `test_legacy_profiles_reject_every_control_command` only if its assertions change (they should not).
- [ ] **Step 4: Run** the full suite, then `ADCS_NETWORK_TESTS=1 python3 -m unittest discover -s Tests` -> OK.

---

### Task 5: Remove the simulation commands and `point_placed`; rewrite ICD 0.5

**Files:**
- Modify: `tmtc_commands.py`, `Simulator/pointing3d.py`, `Docs/TMTC_ICD_v0.5.md`, `Simulator/README.md`, `Docs/Simulator/WEBCAM_3D.md`
- Test: `Tests/test_tmtc_commands.py`, `Tests/test_control_commands.py`

**Interfaces:**
- Consumes: scene methods (Task 2).
- Produces: `COMMANDS` without `PLACE_POINT`, `CLEAR_POINT`, `RESET_SIMULATION`; `control_status()` and `camera_data()` without `point_placed`; `validate_control_status` keys without `point_placed`; `validate_camera_data` keys `{"width","height","hfov_deg","point"}`. Sending a removed command gives `ACK accepted=false` only (unknown ID, no `COMMAND_REJECTED`).

- [ ] **Step 1: Update tests first.** In `test_tmtc_commands.py` drop `point_placed` from the `status()` helper and the camera payload and from the invalid-field cases, remove the `PLACE_POINT` entry from `test_rejections`, add `test_removed_commands_are_unknown_ids` (`validate_command` raises `CommandError` with reason `UNKNOWN_COMMAND` for the three names). In `test_control_commands.py` replace every `apply_command("PLACE_POINT"/"CLEAR_POINT"/"RESET_SIMULATION", ...)` by `scene_place_point(az, el)` / `scene_clear_point()` / `scene_reset()`, replace `point_placed` assertions by `point_visible`, replace `RESET_SIMULATION` in the legacy-profile test by `TURN_BY`, and add `test_removed_commands_get_only_an_ack` at endpoint level.
- [ ] **Step 2: Run** -> the changed tests FAIL (old code still emits `point_placed`).
- [ ] **Step 3: Implement** removal in `tmtc_commands.py` and in the `apply_command` branches and status/camera payloads of `pointing3d.py` (scene methods from Task 2 stay).
- [ ] **Step 4: Rewrite `Docs/TMTC_ICD_v0.5.md`** per spec section 6: scope, command table (all commands incl. new ones with exact ranges), `CAPABILITIES` and `COMMAND_REJECTED` field tables with reasons, `CONTROL_STATUS` modes, stop/turn/spin/return semantics (latch, no braking, zero reference), link loss, compatibility section. Update `Simulator/README.md` (line listing the commands) and `Docs/Simulator/WEBCAM_3D.md` (scene control is now the page's SCENE panel and `--scene-point`).
- [ ] **Step 5: Run** the full suite plus `grep -rnE "RESET_SIMULATION|PLACE_POINT|CLEAR_POINT|point_placed" . --include='*.py' --include='*.md' --include='*.js' --include='*.html' | grep -v system_explorer` -> only the removal tests and the ICD "removed in this draft" note may match; GS code still matches until Task 6.

---

### Task 6: Ground Station core: capabilities, command API, connect flow

**Files:**
- Create: `Ground_Station/ground_station/capabilities.py`
- Modify: `Ground_Station/ground_station/app.py`
- Test: `Tests/test_ground_station_device.py` (create, pure), `Tests/test_ground_station_app.py` (create, Tk-gated)

**Interfaces:**
- Consumes: Task 1 vocabulary and validators.
- Produces in `capabilities.py`:
  - `@dataclass(frozen=True) class DeviceCapabilities: device: str; commands: frozenset; limits: dict; sensors: tuple; zero_reference: str; camera: str; link_loss_action: str`
  - `UNKNOWN: DeviceCapabilities` (device `"UNKNOWN"`, commands = all names in `COMMANDS`, no limits, zero_reference `"NONE"`, camera `"NONE"`, link_loss_action `"NONE"`)
  - `from_payload(data: dict) -> DeviceCapabilities` (runs `validate_capabilities`, drops command names not in `COMMANDS`)
  - `supports(caps, msg_id: str) -> bool`
  - `limit(caps, key: str, fallback: tuple[float, float]) -> tuple[float, float]`
  - `zero_note(caps) -> str` ("" unless `zero_reference == "MAGNETIC_NORTH"`, then "Heading follows the magnetometer (magnetic-field sensor); metal and mains wiring can shift it.")
- Produces in `app.py` (`GroundStation`): `caps` attribute (reset to `UNKNOWN` on connect and teardown); `stop()`, `turn_by(axis, delta_deg, rate_deg_s=20.0)`, `spin(axis, rate_deg_s)`, `return_to_zero()`, `get_capabilities()` (all via `command`; `stop()` sends with `quiet=True` so an emergency press never opens a modal); `place_point`, `clear_point`, `reset_simulation` and their `_from_ui` bindings deleted; `_handle_rx` handles `CAPABILITIES` (replace `caps`, log) and `COMMAND_REJECTED` (validate, store `last_rejection = (kind, reason, detail)` using a bounded `recent_kind` map filled by the ACK handler, log WARN); after connect the GS sends `SET_CONTROL_TELEMETRY` then `get_capabilities()`; after an accepted `SET_CONTROL_GAINS` it calls `get_capabilities()` quietly; `command()` also checks `TURN_BY`/`SPIN` `rate_deg_s` against `limit(caps, ...)` and refuses with the usual "Invalid command" path.

- [ ] **Step 1: Write failing pure tests** (`test_ground_station_device.py`): `test_unknown_supports_every_command_and_uses_fallback_limits`; `test_from_payload_filters_unknown_names_and_reads_limits`; `test_garbage_payloads_raise_value_error` (wrong types, extra keys, non-dict) so the app can fall back; `test_zero_note`; `test_limit_prefers_the_device_value`.
- [ ] **Step 2: Write failing app tests** (`test_ground_station_app.py`, skip on `TclError`; build `GroundStation()`, `withdraw()` it, attach a fake socket whose `sendall` records bytes and set the connected state the way `_send` checks it): `test_stop_is_sent_immediately_and_quietly` (also when not connected: no exception, no modal; patch `messagebox`); `test_turn_by_and_spin_build_valid_frames`; `test_device_limits_block_out_of_range_rates` (after feeding a `CAPABILITIES` message with `spin_rate_deg_s [-20,20]`, `spin("YAW", 30)` sends nothing); `test_capabilities_message_updates_state_and_garbage_is_ignored` (valid -> `caps.device == "SIMULATOR"`; garbage payload, `ACK accepted=false` for `GET_CAPABILITIES`, unknown command name -> state stays usable, no exception); `test_command_rejected_is_logged_with_its_reason`; `test_removed_calls_are_gone` (`hasattr(app, "place_point")` is False for the three).
- [ ] **Step 3: Run** both files -> FAIL.
- [ ] **Step 4: Implement** `capabilities.py` and the `app.py` changes. Also run `grep -n point_placed Ground_Station/ground_station/*.py Tests/*.py`: update `camera_view.py` and `Tests/test_ground_station_control.py` where `point_placed` is used (labels "none placed" become "not visible").
- [ ] **Step 5: Run** the full suite -> OK.

---

### Task 7: Ground Station UI: MOTION panel, STOP button, wording

**Files:**
- Modify: `Ground_Station/ground_station/control_panel.py`, `Ground_Station/ground_station/app.py`
- Test: `Tests/test_ground_station_app.py`

**Interfaces:**
- Consumes: `capabilities.supports`, `capabilities.limit`, `capabilities.zero_note`, `GroundStation.turn_by/spin/return_to_zero/stop/hold/point_at/search_start` (Task 6).
- Produces: new Tk variables `motion_axis` (default `"YAW"`), `turn_delta` (`"45"`), `turn_rate` (`"20"`), `spin_rate` (`"15"`); `turn_by_from_ui()`, `spin_from_ui()`; header STOP button (red `Stop.TButton`, text `STOP`, always visible) and `<Escape>` binding calling `stop()`; `MissionPanel` sections: status readout, MOTION (axis radios YAW/PITCH/ROLL, DELTA entry + TURN BY, RATE entry + SPIN, RETURN TO ZERO, HOLD), SEARCH (unchanged), POINT CUBE AT (azimuth/elevation + button), note area showing `zero_note` and the last rejection; every motion button is disabled when `supports(caps, msg_id)` is false; entries show the effective limits in their hint text. Wording: "APPLY TO SIMULATOR" -> "APPLY TO DEVICE", "Active on simulator" -> "Active on device", card subtitles and notes say "cube / device"; the POINT row shows "VISIBLE in the camera" or "not visible".

- [ ] **Step 1: Write failing tests** (Tk-gated): `test_motion_buttons_follow_the_capabilities` (feed `CAPABILITIES` without `SPIN`: the SPIN button state is `disabled`, TURN BY stays `normal`; `UNKNOWN` enables all); `test_turn_by_from_ui_sends_the_selected_axis_and_values`; `test_escape_sends_stop`; `test_stop_button_is_in_the_header_and_always_enabled` (also while disconnected); `test_no_simulation_buttons_remain` (walk the widget tree: no widget text contains `PLACE POINT`, `CLEAR POINT`, `RESET SIMULATION`, `SIMULATOR`).
- [ ] **Step 2: Run** -> FAIL.
- [ ] **Step 3: Implement** panel and header changes; keep the pop-out tuning window working (it reuses `TuningPanel`).
- [ ] **Step 4: Run** the full suite -> OK. Manual check (needs the display): start `python3 -m Simulator --profile webcam3d --port 5002 --gui-port 8002 --no-browser` and `python3 -m Ground_Station.ground_station --port 5002`, connect, send TURN BY 45 YAW, SPIN, STOP, HOLD, RETURN TO ZERO; take a screenshot of the CONTROL tab and fix any clipped layout (never verified before).

---

### Task 8: Presets: provenance label and user presets

**Files:**
- Modify: `Ground_Station/ground_station/control.py`, `Ground_Station/ground_station/control_panel.py`, `Ground_Station/ground_station/app.py`
- Test: `Tests/test_ground_station_control.py`

**Interfaces:**
- Produces in `control.py`:
  - `Preset` gains `source: str = "simulator"` (user presets use `"user"`); built-in blurbs begin "Measured on the simulator only." (keep the numbers)
  - `default_presets_path() -> pathlib.Path` (`~/.cube_adcs_presets.json`)
  - `load_user_presets(path, limits=None) -> tuple[list[Preset], list[str]]` (valid presets, and warning strings for skipped entries or an unreadable/invalid file; never raises; each preset must pass `validate_command("SET_CONTROL_GAINS", gains_message(...))` and the slider ranges)
  - `save_user_preset(path, name: str, values: dict) -> None` (name 1..24 chars, not equal to a built-in name, overwrites the same user name, writes atomically via a temp file + rename)
- GS: a SAVE AS PRESET button (name prompt) and user presets listed after the built-ins, loaded at start; warnings go to the event log.

- [ ] **Step 1: Write failing tests**: `test_builtin_presets_are_labelled_simulator_only`; `test_save_and_load_round_trip` (temp dir); `test_load_ignores_a_corrupt_file_and_bad_entries` (corrupt JSON, kp out of range, missing key, non-dict -> no exception, warnings returned, good entries kept); `test_save_rejects_builtin_names_and_bad_names`; `test_user_preset_overwrites_same_name`.
- [ ] **Step 2: Run** -> FAIL. **Step 3: Implement** the control-module functions and the panel button (`tkinter.simpledialog.askstring`). **Step 4: Run** the full suite -> OK.

---

### Task 9: Documentation sweep and final verification

**Files:**
- Modify: `Ground_Station/ground_station/README.md`, `Docs/README.md` (only if it lists the removed commands), `Interfaces/README.md` (only if affected)

- [ ] **Step 1: Rewrite `Ground_Station/ground_station/README.md`** control section: new vocabulary list (`stop`, `turn_by`, `spin`, `return_to_zero`, `get_capabilities`, ...), STOP button and Escape, capability-driven controls, user presets file, connecting to a real cube over Wi-Fi (`python -m Ground_Station.ground_station --host <cube-ip> --port <port>`; check that `main(argv)` in `app.py` accepts `--host`, add it if missing with a test), the "no invented commands" paragraph replaced by a pointer to ICD 0.5, and the honest limits (magnetometer-only heading, STOP does not brake, layout checked only on this Mac).
- [ ] **Step 2: Run** `python3 -m unittest discover -s Tests` and `ADCS_NETWORK_TESTS=1 python3 -m unittest discover -s Tests` -> OK.
- [ ] **Step 3: Run** the spec coverage grep from Task 5 and `grep -rniE "simulator" Ground_Station/ground_station/*.py | grep -viE "simulator(-|_)?(only|profile)|measured on the simulator"` and confirm each remaining hit is simulator-specific on purpose.
- [ ] **Step 4: Report** test counts, the manual UI check result from Task 7, and anything not verified (real hardware, real Wi-Fi link).
