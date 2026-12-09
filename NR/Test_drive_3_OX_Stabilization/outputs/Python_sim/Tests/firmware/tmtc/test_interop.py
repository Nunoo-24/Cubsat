"""Real C++ codec <-> shared Python codec; no network or physical devices."""
import json
from pathlib import Path
import subprocess
import sys

EXE = sys.argv[1]
sys.path.insert(0, str(Path(sys.argv[2])))
from Shared.python.tmtc_protocol import (NDJSONStreamDecoder, create_message, encode_message,
                           MAX_WIRE_INTEGER, validate_attitude_3d)
from Ground_Station.ground_station.telemetry.motor_validation import validate_motor_speeds


def run(data, chunk=1):
    p = subprocess.run([EXE, str(chunk)], input=data, capture_output=True, timeout=10)
    assert p.returncode in (0, 2), (p.returncode, p.stderr)
    decoder = NDJSONStreamDecoder()
    result = decoder.feed_result(p.stdout)
    assert result.error is None and decoder.pending_bytes == 0, p.stdout
    return p.returncode, result.messages


def wire(**updates):
    m = create_message(45, "GET_STATUS", {}, t_ms=0)
    m.update(updates)
    return json.dumps(m, ensure_ascii=False, separators=(",", ":")).encode() + b"\n"


def expected(data):
    result = NDJSONStreamDecoder().feed_result(data)
    out = []
    error = result.error is not None
    for msg in result.messages:
        if msg["msg_id"] in ("ACK", "SYSTEM_STATUS", "ATTITUDE_DATA", "ATTITUDE_3D_DATA"):
            error = True
            break
        accepted = msg["msg_id"] == "GET_STATUS" and msg["data"] == {}
        out.append(create_message(len(out), "ACK", {"ref_seq": msg["seq"], "accepted": accepted}, t_ms=17))
        if accepted:
            out.append(create_message(len(out), "SYSTEM_STATUS", {"mode": "STANDBY", "uptime_ms": 1234}, t_ms=17))
        elif msg["msg_id"] == "GET_PID_PRESETS":
            out.append(create_message(len(out), "PID_PRESETS", {
                "status": "UNSUPPORTED", "presets": [], "active_name": "",
                "corrupt_records": 0}, t_ms=17))
        elif msg["msg_id"] in ("SAVE_PID_PRESET", "ACTIVATE_PID_PRESET", "DELETE_PID_PRESET"):
            operation = {"SAVE_PID_PRESET": "SAVE", "ACTIVATE_PID_PRESET": "ACTIVATE",
                         "DELETE_PID_PRESET": "DELETE"}[msg["msg_id"]]
            out.append(create_message(len(out), "PID_PRESET_STATUS", {
                "operation": operation, "status": "UNSUPPORTED", "name": msg["data"].get("name", "")}, t_ms=17))
    return 2 if error else 0, tuple(out)


valid = wire()
cases = [valid, valid * 4, valid[:-1], valid.replace(b"\n", b"\r\n"), wire(seq=MAX_WIRE_INTEGER),
         wire(msg_id="unknown"), wire(data={"nested": [True, None, {"x": 5}]}),
         wire(extra={"ignored": [{"a": 1.0}]}), wire(msg_id="\u200b"), wire(msg_id="olá"),
         # Last duplicate value is authoritative, including wrong-type replacements.
         valid[:-2]+b',"seq":46}\n', valid[:-2]+b',"seq":false}\n',
         valid[:-2]+b',"data":{"x":1},"data":{}}\n',
         valid[:-2]+b',"msg_id":"ACK","msg_id":"GET_STATUS"}\n',
         valid[:-2]+b',"msg_id":"ACK"}\n',
         valid[:-1]+b" "*(1024-len(valid)+1)+b"\n",
         valid[:-1]+b" "*(1025-len(valid)+1)+b"\n"]
for name, values in {
    "version": [0, 2, True, 1.0, "1", None, {}],
    "seq": [-1, MAX_WIRE_INTEGER+1, 0.0, True, [], None],
    "t_ms": [-1, MAX_WIRE_INTEGER+1, 0.0, True, {}, None],
    "data": [[], None, False, 0, ""],
    "msg_id": ["", " \t\r", "\u0085\u2000", None, False, 1, {}, "ACK", "SYSTEM_STATUS", "ATTITUDE_DATA", "ATTITUDE_3D_DATA"],
}.items():
    cases += [wire(**{name: value}) for value in values]
cases += [b"\n", b"[]\n", b"true\n", b"{}\n", b"{\n", valid.replace(b'"version":1', b'"version":1e0'),
          valid.replace(b'"data":{}', b'"data":{"x":1e999}'),
          valid.replace(b'"data":{}', b'"data":{"x":NaN}'),
          b"\xef\xbb\xbf"+valid, valid.replace(b'"GET_STATUS"', b'"\xff"'),
          valid[:-1]+b"\0\n", valid+b"{}\n"+valid, valid+wire(msg_id="ACK")+valid,
          valid.replace(b'"data":{}', b'"data":{"x":'+b"["*300+b"0"+b"]"*300+b"}")]
pid_payload = {"name": "Low power", "kp_rpm_per_rad": .08,
               "ki_rpm_per_rad_s": 0.0, "kd_rpm_s_per_rad": .06}
cases += [wire(msg_id="GET_PID_PRESETS"), wire(msg_id="SAVE_PID_PRESET", data=pid_payload),
          wire(msg_id="ACTIVATE_PID_PRESET", data={"name": "Low power"}),
          wire(msg_id="DELETE_PID_PRESET", data={"name": "Low power"})]
for i, data in enumerate(cases):
    ref = expected(data)
    for chunk in (1, 7, 2048):
        actual = run(data, chunk)
        assert actual == ref, (i, chunk, data, actual, ref)

p = subprocess.run([EXE, "publish"], capture_output=True, check=True, timeout=10)
published = NDJSONStreamDecoder().feed(p.stdout)
assert [m["msg_id"] for m in published] == ["SENSOR_STATUS", "MOTOR_SPEEDS", "ATTITUDE_DATA", "ATTITUDE_3D_DATA"]
assert [m["seq"] for m in published] == [0, 1, 2, 3]
speeds = validate_motor_speeds(published[1]["data"])
assert speeds["source"] == "SIMULATED" and speeds["relative_rad_s"] == (4.0, 5.0, 6.0)
validate_attitude_3d(published[3]["data"])
assert published[3]["data"]["wheel_speed_relative_rad_s"] == [4, 5, 6]
print(f"{len(cases)} request streams x 3 chunk sizes agree with Python; 3D publication validated")
