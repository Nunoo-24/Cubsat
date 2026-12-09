"""Observe the colleague Cube demo's WebSocket telemetry without motor commands.

The observer sends one documented CBC1 PING application message, then records
server WebSocket frames as raw base64 JSONL. It does not send wheel, mode,
stop, buzzer, camera-stream, or CAN bridge commands. Use a fresh owner-only log.
"""
from __future__ import annotations

import argparse
import base64
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import secrets
import socket
import struct
import time
from urllib.parse import urlsplit


MAX_FRAME = 2 * 1024 * 1024
MAX_TOTAL_BYTES = 100 * 1024 * 1024
PING_COMMAND = struct.pack("<4sHH6f", b"CBC1", 1, 1, 0, 0, 0, 0, 0, 0)
GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="ws://192.168.4.1/ws",
                        help="demo WebSocket URL (default: ws://192.168.4.1/ws)")
    parser.add_argument("--duration", type=float, default=60.0,
                        help="capture duration in seconds (1..300; default: 60)")
    parser.add_argument("--timeout", type=float, default=5.0,
                        help="socket timeout in seconds (0.1..30; default: 5)")
    parser.add_argument("--log", type=Path, required=True,
                        help="new JSONL path; existing files are never overwritten")
    return parser


def _validate_url(value: str) -> tuple[str, int, str]:
    parsed = urlsplit(value)
    if (parsed.scheme != "ws" or not parsed.hostname or parsed.username or
            parsed.password or parsed.query or parsed.fragment):
        raise ValueError("--url must be a plain ws:// URL without credentials/query/fragment")
    try:
        port = parsed.port or 80
    except ValueError as exc:
        raise ValueError("invalid WebSocket port") from exc
    path = parsed.path or "/"
    if not path.startswith("/") or any(ch in path for ch in "\r\n"):
        raise ValueError("invalid WebSocket path")
    return parsed.hostname, port, path


def _open_log(path: Path):
    path = path.expanduser()
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    os.chmod(path, 0o600)
    return os.fdopen(fd, "w", encoding="utf-8", buffering=1)


def _record(log, event: str, **fields) -> None:
    row = {"utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
           "monotonic_ns": time.monotonic_ns(), "event": event, **fields}
    log.write(json.dumps(row, separators=(",", ":"), ensure_ascii=True) + "\n")
    log.flush()


def _decode_telem(data: bytes) -> dict:
    """Decode fields using the JS decoder served by the live demo page."""
    if len(data) < 420 or data[:4] != b"CBTM":
        raise ValueError("not a complete demo CBTM record")

    def f(offset: int) -> float:
        return struct.unpack_from("<f", data, offset)[0]

    def u16(offset: int) -> int:
        return struct.unpack_from("<H", data, offset)[0]

    def u32(offset: int) -> int:
        return struct.unpack_from("<I", data, offset)[0]

    def floats(offset: int, count: int) -> list[float]:
        return list(struct.unpack_from("<" + "f" * count, data, offset))

    wheels = []
    wheel_mode = u16(156)
    command_values = floats(76, 3)
    for index in range(3):
        offset = 172 + 32 * index
        vel = f(offset + 4)
        wheel_control_mode = ((wheel_mode >> index) & 1) if wheel_mode & 0x100 else wheel_mode
        command_value = command_values[index]
        wheels.append({
            "axis_slot": "XYZ"[index],
            "position_rev": f(offset),
            "measured_velocity_rev_s": vel,
            "measured_rpm": vel * 60.0,
            "command_value": command_value,
            "command_units": "Nm" if wheel_control_mode else "rev/s",
            "requested_rpm": None if wheel_control_mode else command_value * 60.0,
            "requested_torque_nm": command_value if wheel_control_mode else None,
            "torque_nm": f(offset + 8),
            "bus_voltage_v": f(offset + 12),
            "q_current_a": f(offset + 16),
            "temperature_c": f(offset + 20),
            "fault": u32(offset + 24),
            "controller_mode": u32(offset + 28),
            "requested_mode": "torque" if wheel_control_mode else "velocity",
        })
    flags = u32(164)
    return {
        "sequence": u32(4),
        "firmware_uptime_ms": u32(168),
        "attitude_quaternion_wxyz": floats(12, 4),
        "gyro_rad_s": floats(28, 3),
        "accel_m_s2": floats(40, 3),
        "mag_uT": floats(52, 3),
        "estimated_wheel_rpm": [x * 60.0 for x in floats(64, 3)],
        "wheel_command_values": command_values,
        "battery_voltage_v": f(132),
        "battery_voltage_raw_v": f(136),
        "battery_percent": f(140),
        "battery_limit_v": f(144),
        "internal_mode": u16(152),
        "link_mode": u16(154),
        "wheel_mode_raw": wheel_mode,
        "flags": flags,
        "low_battery_flag": bool(flags & 32),
        "can_tx": u32(268),
        "can_rx": u32(272),
        "can_drop": u32(276),
        "wheels": wheels,
    }


def _send_frame(sock: socket.socket, opcode: int, payload: bytes) -> None:
    if len(payload) > MAX_FRAME:
        raise ValueError("outgoing WebSocket frame too large")
    first = bytes((0x80 | opcode,))
    size = len(payload)
    if size < 126:
        header = first + bytes((0x80 | size,))
    elif size <= 0xFFFF:
        header = first + bytes((0x80 | 126,)) + struct.pack("!H", size)
    else:
        header = first + bytes((0x80 | 127,)) + struct.pack("!Q", size)
    mask = secrets.token_bytes(4)
    masked = bytes(byte ^ mask[i & 3] for i, byte in enumerate(payload))
    sock.sendall(header + mask + masked)


def _read_exact(sock: socket.socket, count: int) -> bytes:
    chunks = bytearray()
    while len(chunks) < count:
        part = sock.recv(count - len(chunks))
        if not part:
            raise EOFError("WebSocket closed during frame")
        chunks.extend(part)
    return bytes(chunks)


def _read_frame(sock: socket.socket) -> tuple[int, bool, bytes]:
    first, second = _read_exact(sock, 2)
    fin = bool(first & 0x80)
    opcode = first & 0x0F
    masked = bool(second & 0x80)
    length = second & 0x7F
    if length == 126:
        length = struct.unpack("!H", _read_exact(sock, 2))[0]
    elif length == 127:
        length = struct.unpack("!Q", _read_exact(sock, 8))[0]
    if length > MAX_FRAME:
        raise ValueError("incoming WebSocket frame exceeds safety size bound")
    mask = _read_exact(sock, 4) if masked else b""
    payload = _read_exact(sock, length)
    if masked:
        payload = bytes(byte ^ mask[i & 3] for i, byte in enumerate(payload))
    return opcode, fin, payload


def _handshake(sock: socket.socket, host: str, port: int, path: str) -> None:
    key = base64.b64encode(secrets.token_bytes(16)).decode("ascii")
    host_header = host if port == 80 else f"{host}:{port}"
    request = (f"GET {path} HTTP/1.1\r\nHost: {host_header}\r\n"
               "Upgrade: websocket\r\nConnection: Upgrade\r\n"
               f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n"
               "Origin: http://192.168.4.1\r\n\r\n")
    sock.sendall(request.encode("ascii"))
    response = bytearray()
    while b"\r\n\r\n" not in response:
        part = sock.recv(1)
        if not part:
            raise EOFError("Cube closed during WebSocket handshake")
        response.extend(part)
        if len(response) > 16_384:
            raise ValueError("WebSocket handshake response too large")
    headers = bytes(response).decode("iso-8859-1").split("\r\n")
    if not headers[0].startswith("HTTP/1.1 101"):
        raise OSError(f"WebSocket upgrade rejected: {headers[0][:80]}")
    values = {}
    for line in headers[1:]:
        if ":" in line:
            name, value = line.split(":", 1)
            values[name.strip().lower()] = value.strip()
    expected = base64.b64encode(hashlib.sha1((key + GUID).encode("ascii")).digest()).decode("ascii")
    if values.get("sec-websocket-accept") != expected:
        raise OSError("WebSocket handshake accept value did not match")


def observe(url: str, duration: float, timeout: float, log_path: Path) -> tuple[int, int]:
    host, port, path = _validate_url(url)
    if not 1 <= duration <= 300:
        raise ValueError("--duration must be between 1 and 300 seconds")
    if not 0.1 <= timeout <= 30:
        raise ValueError("--timeout must be between 0.1 and 30 seconds")
    incoming_frames = total_bytes = 0
    with _open_log(log_path) as log:
        _record(log, "capture_start", url=url, duration_s=duration,
                outgoing_protocol_message="one CBC1 PING (command 1, sequence 1)",
                prohibited_outgoing=["wheel setpoint", "mode", "stop", "buzzer",
                                     "camera stream", "raw CAN bridge bytes"])
        with socket.create_connection((host, port), timeout=timeout) as sock:
            sock.settimeout(timeout)
            _handshake(sock, host, port, path)
            _record(log, "websocket_open", host=host, port=port, path=path)
            _send_frame(sock, 0x2, PING_COMMAND)
            _record(log, "application_ping_sent", length=len(PING_COMMAND),
                    payload_hex=PING_COMMAND.hex())
            deadline = time.monotonic() + duration
            fragmented_opcode = None
            fragmented = bytearray()
            while time.monotonic() < deadline:
                try:
                    opcode, fin, payload = _read_frame(sock)
                except socket.timeout:
                    _record(log, "read_timeout")
                    continue
                if opcode == 0x8:
                    _record(log, "server_close", payload_b64=base64.b64encode(payload).decode("ascii"))
                    break
                if opcode == 0x9:
                    _send_frame(sock, 0xA, payload)
                    _record(log, "websocket_ping_replied", length=len(payload))
                    continue
                if opcode == 0xA:
                    _record(log, "websocket_pong", length=len(payload))
                    continue
                if opcode in (0x1, 0x2):
                    fragmented_opcode = opcode
                    fragmented = bytearray(payload)
                elif opcode == 0x0 and fragmented_opcode is not None:
                    fragmented.extend(payload)
                else:
                    _record(log, "unsupported_frame", opcode=opcode, length=len(payload))
                    continue
                if not fin:
                    continue
                data = bytes(fragmented)
                message_opcode = fragmented_opcode
                fragmented_opcode = None
                fragmented.clear()
                incoming_frames += 1
                total_bytes += len(data)
                if total_bytes > MAX_TOTAL_BYTES:
                    _record(log, "capture_limit", total_bytes=total_bytes)
                    break
                signature = data[:4].decode("ascii", errors="replace")
                row = {"opcode": message_opcode, "length": len(data),
                       "prefix_ascii": signature,
                       "sha256": hashlib.sha256(data).hexdigest(),
                       "payload_b64": base64.b64encode(data).decode("ascii")}
                if signature == "CBTM":
                    row["decoded_cbtm"] = _decode_telem(data)
                    row["known_offset_windows_hex"] = {
                        "pack_voltage_and_mode_region_132_160": data[132:160].hex(),
                        "wheel_records_region_172_268": data[172:268].hex(),
                        "can_counters_region_268_280": data[268:280].hex(),
                    }
                elif signature == "CBA1" and len(data) >= 12:
                    row["decoded_ack"] = {
                        "command_id": struct.unpack_from("<H", data, 4)[0],
                        "sequence": struct.unpack_from("<H", data, 6)[0],
                        "status": struct.unpack_from("<H", data, 8)[0],
                    }
                elif signature == "CBJ1" and len(data) >= 8:
                    row["decoded_image_header"] = {
                        "width": struct.unpack_from("<H", data, 4)[0],
                        "height": struct.unpack_from("<H", data, 6)[0],
                        "jpeg_bytes": len(data) - 8,
                    }
                _record(log, "server_message", **row)
        _record(log, "capture_end", incoming_messages=incoming_frames,
                incoming_bytes=total_bytes)
    return incoming_frames, total_bytes


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        count, size = observe(args.url, args.duration, args.timeout, args.log)
    except (OSError, EOFError, ValueError) as exc:
        parser.error(str(exc))
    print(f"capture complete: {count} server messages, {size} bytes; log: {args.log}")
    print("No motor, mode, stop, buzzer, camera-stream, or CAN command was sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
