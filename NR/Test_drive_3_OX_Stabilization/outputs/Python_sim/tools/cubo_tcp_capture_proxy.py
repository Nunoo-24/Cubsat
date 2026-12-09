"""Capture one host session to the legacy Cube raw-CAN TCP bridge.

This program does not generate application commands. It transparently forwards
bytes from a local client to one Cube bridge and records both byte streams.
Because arbitrary forwarded bytes can command motors, starting it requires the
explicit --enable-transparent-forwarding acknowledgement.
"""
from __future__ import annotations

import argparse
import base64
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import select
import socket
import sys
import time


BRIDGE_PORTS = (5560, 5561, 5562)
BUFFER_SIZE = 8192


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target-ip", required=True,
                        help="Cube IPv4 address on the reachable Wi-Fi network")
    parser.add_argument("--cube-port", type=int, choices=BRIDGE_PORTS, required=True,
                        help="documented raw-CAN bridge port (5560, 5561, or 5562)")
    parser.add_argument("--listen-port", type=int,
                        help="local loopback port (default: Cube port + 10000)")
    parser.add_argument("--log", type=Path, required=True,
                        help="new JSONL file; existing files are never overwritten")
    parser.add_argument("--enable-transparent-forwarding", action="store_true",
                        help="acknowledge that this can forward motor commands")
    return parser


def _validate_target_ip(value: str) -> str:
    try:
        address = socket.inet_pton(socket.AF_INET, value)
    except OSError as exc:
        raise ValueError("--target-ip must be an IPv4 address") from exc
    return socket.inet_ntop(socket.AF_INET, address)


def _validate_listen_port(value: int) -> int:
    if type(value) is not int or not 1024 <= value <= 65535:
        raise ValueError("--listen-port must be between 1024 and 65535")
    return value


def _open_log(path: Path):
    path = path.expanduser()
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL
    descriptor = os.open(path, flags, 0o600)
    os.chmod(path, 0o600)
    return os.fdopen(descriptor, "w", encoding="utf-8", buffering=1)


def _event(log, event: str, **fields) -> None:
    record = {
        "utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
        "monotonic_ns": time.monotonic_ns(),
        "event": event,
        **fields,
    }
    log.write(json.dumps(record, separators=(",", ":"), ensure_ascii=True) + "\n")
    log.flush()


def relay_streams(local_client: socket.socket, cube_socket: socket.socket, log,
                  connection_id: int = 1) -> None:
    """Forward and record bytes until both TCP directions reach EOF.

    Captures represent TCP bytes returned by recv(), not original application
    send calls or packet boundaries. A `forwarded` event only means sendall()
    accepted the bytes into the destination socket; it is not a CAN ACK.
    """
    peers = {
        local_client: (cube_socket, "PC_TO_CUBE"),
        cube_socket: (local_client, "CUBE_TO_PC"),
    }
    _event(log, "connection_open", connection_id=connection_id)
    while peers:
        readable, _, exceptional = select.select(list(peers), [], list(peers))
        for source in exceptional:
            _event(log, "socket_exception", connection_id=connection_id,
                   direction=peers[source][1])
            peers.clear()
            break
        for source in readable:
            if source not in peers:
                continue
            destination, direction = peers[source]
            try:
                payload = source.recv(BUFFER_SIZE)
            except OSError as exc:
                _event(log, "receive_error", connection_id=connection_id,
                       direction=direction, error=type(exc).__name__)
                peers.clear()
                break
            if not payload:
                _event(log, "stream_eof", connection_id=connection_id,
                       direction=direction)
                peers.pop(source)
                try:
                    destination.shutdown(socket.SHUT_WR)
                except OSError:
                    pass
                continue
            _event(log, "captured", connection_id=connection_id,
                   direction=direction, byte_count=len(payload),
                   payload_b64=base64.b64encode(payload).decode("ascii"))
            try:
                destination.sendall(payload)
            except OSError as exc:
                _event(log, "forward_error", connection_id=connection_id,
                       direction=direction, byte_count=len(payload),
                       error=type(exc).__name__)
                peers.clear()
                break
            _event(log, "forwarded", connection_id=connection_id,
                   direction=direction, byte_count=len(payload))
    _event(log, "connection_closed", connection_id=connection_id)


def run_proxy(target_ip: str, cube_port: int, listen_port: int, log_path: Path) -> None:
    target_ip = _validate_target_ip(target_ip)
    if cube_port not in BRIDGE_PORTS:
        raise ValueError("--cube-port must be one of 5560, 5561, or 5562")
    listen_port = _validate_listen_port(listen_port)
    if listen_port == cube_port:
        raise ValueError("--listen-port must differ from the Cube bridge port")

    with _open_log(log_path) as log:
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind(("127.0.0.1", listen_port))
            listener.listen(1)
            listener.settimeout(0.5)
            _event(log, "proxy_listening", bind_ip="127.0.0.1",
                   listen_port=listen_port, target_ip=target_ip,
                   cube_port=cube_port)
            print(f"Loopback capture: 127.0.0.1:{listen_port} -> "
                  f"{target_ip}:{cube_port}", flush=True)
            print("This forwards arbitrary bytes to a raw-CAN bridge. "
                  "It can command motors. The proxy itself sends no bytes.", flush=True)
            print("A bridge connection may transfer CAN-bus ownership to the PC. "
                  "Use only with the Cube idle and the wheel clear.", flush=True)
            print(f"Capture file: {log_path} (mode 0600)", flush=True)
            connection_id = 0
            while True:
                try:
                    local_client, peer = listener.accept()
                except socket.timeout:
                    continue
                connection_id += 1
                _event(log, "local_client_accepted", connection_id=connection_id,
                       peer_ip=peer[0], peer_port=peer[1])
                cube_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                cube_socket.settimeout(5.0)
                try:
                    cube_socket.connect((target_ip, cube_port))
                    cube_socket.settimeout(None)
                    _event(log, "upstream_connected", connection_id=connection_id,
                           target_ip=target_ip, cube_port=cube_port)
                    relay_streams(local_client, cube_socket, log, connection_id)
                except OSError as exc:
                    _event(log, "upstream_error", connection_id=connection_id,
                           error=type(exc).__name__)
                    print(f"Connection {connection_id} ended: {type(exc).__name__}",
                          file=sys.stderr, flush=True)
                finally:
                    local_client.close()
                    cube_socket.close()
        finally:
            listener.close()


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if not args.enable_transparent_forwarding:
        parser.error("this raw-CAN proxy requires --enable-transparent-forwarding")
    listen_port = args.listen_port
    if listen_port is None:
        listen_port = args.cube_port + 10000
    try:
        run_proxy(args.target_ip, args.cube_port, listen_port, args.log)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
