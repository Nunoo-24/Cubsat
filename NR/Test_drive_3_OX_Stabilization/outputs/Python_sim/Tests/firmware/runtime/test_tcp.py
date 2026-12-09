"""Actual loopback sockets against the C8 C++ adapter, using the common ICD codec.

No board, Wi-Fi, sensor, actuator, GS GUI or PIL/HIL evidence is claimed.
"""
import socket
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(sys.argv[2])))
from Shared.python.tmtc_protocol import NDJSONStreamDecoder, create_message, encode_message

process = subprocess.Popen([sys.argv[1]], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
peers = []
try:
    port = int(process.stdout.readline())

    def connect():
        peer = socket.create_connection(("127.0.0.1", port), timeout=2)
        peer.settimeout(2)
        peers.append(peer)
        return peer

    def wire(seq=7, msg_id="GET_STATUS", data=None):
        return encode_message(create_message(seq, msg_id, {} if data is None else data, t_ms=0))

    def read(peer, count):
        decoder = NDJSONStreamDecoder()
        messages = []
        while len(messages) < count:
            block = peer.recv(4096)
            assert block, (count, messages)
            messages.extend(decoder.feed(block))
        assert len(messages) == count and decoder.pending_bytes == 0
        return messages

    def closed(peer):
        try:
            assert peer.recv(4096) == b""
        except ConnectionResetError:
            pass

    first = connect()
    message = wire()
    for byte in message:
        first.sendall(bytes([byte]))
    a, s = read(first, 2)
    assert a["data"] == {"ref_seq": 7, "accepted": True}
    assert s["data"]["mode"] == "STANDBY" and s["data"]["uptime_ms"] >= 0
    previous = s["seq"]
    first.sendall(wire(8) + wire(9) + wire(10, "ARM"))
    result = read(first, 5)
    assert [m["seq"] for m in result] == list(range(previous + 1, previous + 6))
    assert result[-1]["data"] == {"ref_seq": 10, "accepted": False}
    previous = result[-1]["seq"]
    second = connect()
    closed(second)  # active peer cannot be displaced
    first.sendall(wire(11) + b"{}\n" + wire(12))
    result = read(first, 2)
    assert result[0]["data"]["ref_seq"] == 11
    closed(first)
    peer = connect()
    peer.sendall(wire(13))
    result = read(peer, 2)
    assert result[0]["seq"] == previous + 3  # persistent sender sequence across reconnect
    peer.sendall(b"{")
    closed(peer)  # bounded partial-frame timeout, no LF
    for invalid in (b"x" * 1025, wire(14, "ACK"), b"\xff\n"):
        peer = connect()
        peer.sendall(invalid)
        closed(peer)
    peer = connect()
    peer.sendall(wire(20)[:-1])
    peer.shutdown(socket.SHUT_WR)
    closed(peer)  # wait for server teardown, not an arbitrary scheduler delay
    peer.close()  # partial state must not leak into the next session
    peer = connect()
    peer.sendall(wire(21))
    peer.shutdown(socket.SHUT_WR)
    a, s = read(peer, 2)
    assert a["data"]["ref_seq"] == 21 and s["data"]["mode"] == "STANDBY"
    closed(peer)
    peer = connect()
    peer.sendall(wire(30, "GET_CAPABILITIES"))
    ack, caps = read(peer, 2)
    assert ack["data"]["accepted"] is True
    assert "MOTOR_CHECK_START" in caps["data"]["commands"]
    assert caps["data"]["limits"]["motor_check_power_percent"] == [1, 10]
    peer.sendall(wire(31, "MOTOR_CHECK_START", {"power_percent": 10}))
    ack, status = read(peer, 2)
    assert ack["data"]["accepted"] is True
    assert status["msg_id"] == "MOTOR_CHECK_STATUS" and status["data"]["state"] == "RUNNING"
    peer.sendall(wire(32, "MOTOR_CHECK_ABORT"))
    ack, status = read(peer, 2)
    assert ack["data"]["accepted"] is True
    assert status["data"]["state"] == "ABORTED"
    peer.sendall(wire(33, "GET_CAPABILITIES"))
    ack, caps = read(peer, 2)
    assert ack["data"]["accepted"] is True
    assert "STABILIZATION_COMMAND" in caps["data"]["commands"]
    assert "GET_STABILIZATION_STATUS" in caps["data"]["commands"]
    assert "GET_ESTIMATOR_SOURCES" in caps["data"]["commands"]
    assert "SET_ESTIMATOR_SOURCES" in caps["data"]["commands"]
    peer.sendall(wire(34, "STABILIZATION_COMMAND", {
        "intent": "START", "face": "+Z", "origin_axis": "+OX", "pid_preset": "Low power"
    }))
    ack, status = read(peer, 2)
    assert ack["data"]["accepted"] is True
    assert status["msg_id"] == "STABILIZATION_STATUS" and status["data"]["state"] == "RUNNING"
    peer.sendall(wire(35, "GET_STABILIZATION_STATUS"))
    ack, status = read(peer, 2)
    assert ack["data"]["accepted"] is True and status["data"]["state"] == "RUNNING"
    peer.sendall(wire(36, "STABILIZATION_COMMAND", {"intent": "STOP"}))
    ack, status = read(peer, 2)
    assert ack["data"]["accepted"] is True and status["data"]["state"] == "STOPPED"
    peer.sendall(wire(37, "GET_ESTIMATOR_SOURCES"))
    ack, sources = read(peer, 2)
    assert ack["data"]["accepted"] is True
    assert sources["msg_id"] == "ESTIMATOR_SOURCES_STATUS"
    assert sources["data"]["gyro_enabled"] is True
    assert sources["data"]["magnetometer_enabled"] is True
    assert sources["data"]["camera_enabled"] is False
    assert sources["data"]["magnetometer_configurable"] is True
    assert sources["data"]["gyro_configurable"] is False
    assert sources["data"]["camera_configurable"] is False
    peer.sendall(wire(38, "SET_ESTIMATOR_SOURCES", {
        "gyro_enabled": True, "magnetometer_enabled": False, "camera_enabled": False
    }))
    ack, sources = read(peer, 2)
    assert ack["data"]["accepted"] is True
    assert sources["data"]["applied"] is True
    assert sources["data"]["magnetometer_enabled"] is False
    peer.close()
    assert process.poll() is None
    print("C8 real loopback: framing, reconnect, limits, timeout, half-close, motor-check and stabilization protocols passed")
finally:
    for peer in peers:
        peer.close()
    process.terminate()
    try:
        process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=3)
