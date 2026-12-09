"""Send one fixed, read-only moteus diagnostics query through the colleague bridge.

This client is deliberately not a generic CAN sender. It sends only the query
frame represented by motor_transport::query_diagnostics(node=1, host=0), then
captures the bridge's raw TCP response. Opening a bridge can take CAN-bus
ownership, so the operator must acknowledge that behavior explicitly.
"""
from __future__ import annotations

import argparse
import base64
from datetime import datetime, timezone
import ipaddress
import json
import os
from pathlib import Path
import socket
import sys
import time


BRIDGE_PORTS = (5560, 5561, 5562)
# CAN extended ID 0x8001 (decimal 32769), 12-byte read-only query from the
# source-tested motor_transport::query_diagnostics() encoder.
QUERY_LINE = b"can send 32769 11001d02110f1e031e0d1d0a\n"
MAX_RESPONSE_BYTES = 8192


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True,
                        help="Cube IPv4 address on the reachable Wi-Fi network")
    parser.add_argument("--cube-port", type=int, choices=BRIDGE_PORTS, required=True,
                        help="bridge slot selected for this one-controller read query")
    parser.add_argument("--timeout", type=float, default=2.0,
                        help="maximum response collection time in seconds (default: 2)")
    parser.add_argument("--log", type=Path, required=True,
                        help="new owner-only JSONL output; existing files are never overwritten")
    parser.add_argument("--acknowledge-bridge-ownership", action="store_true",
                        help="acknowledge that connecting can transfer CAN-bus ownership")
    return parser


def _validate(host: str, port: int, timeout: float) -> tuple[str, int, float]:
    try:
        address = str(ipaddress.IPv4Address(host))
    except ipaddress.AddressValueError as exc:
        raise ValueError("--host must be a Cube IPv4 address") from exc
    if port not in BRIDGE_PORTS:
        raise ValueError("--cube-port must be one of 5560, 5561, or 5562")
    if not 0.1 <= timeout <= 5.0:
        raise ValueError("--timeout must be between 0.1 and 5 seconds")
    return address, port, timeout


def _open_log(path: Path):
    path = path.expanduser()
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    os.chmod(path, 0o600)
    return os.fdopen(descriptor, "w", encoding="utf-8", buffering=1)


def _write_record(log, *, host: str, port: int, result: str,
                  response: bytes = b"", error: str | None = None) -> None:
    row = {
        "utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
        "monotonic_ns": time.monotonic_ns(),
        "host": host,
        "cube_port": port,
        "request_ascii": QUERY_LINE.decode("ascii").rstrip("\n"),
        "result": result,
        "response_bytes": len(response),
        "response_b64": base64.b64encode(response).decode("ascii"),
    }
    if error is not None:
        row["error"] = error
    log.write(json.dumps(row, separators=(",", ":"), ensure_ascii=True) + "\n")
    log.flush()


def _classify_response(response: bytes) -> str:
    """Classify transport output without claiming it is a controller reply."""
    if not response:
        return "no_response"
    if response.strip() == b"OK":
        return "bridge_ack_only"
    return "reply_bytes_unclassified"


def probe_once(host: str, port: int, timeout: float, log_path: Path,
               *, connector=socket.create_connection) -> tuple[str, int]:
    host, port, timeout = _validate(host, port, timeout)
    received = bytearray()
    result = "no_response"
    error = None
    with _open_log(log_path) as log:
        try:
            with connector((host, port), timeout=timeout) as connection:
                connection.settimeout(timeout)
                connection.sendall(QUERY_LINE)
                deadline = time.monotonic() + timeout
                while len(received) < MAX_RESPONSE_BYTES:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    connection.settimeout(remaining)
                    try:
                        chunk = connection.recv(min(1024, MAX_RESPONSE_BYTES - len(received)))
                    except socket.timeout:
                        break
                    if not chunk:
                        break
                    received.extend(chunk)
                result = _classify_response(bytes(received))
        except (OSError, TimeoutError) as exc:
            result = "connection_error"
            error = type(exc).__name__
        _write_record(log, host=host, port=port, result=result,
                      response=bytes(received), error=error)
    return result, len(received)


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if not args.acknowledge_bridge_ownership:
        parser.error("this read-only query still requires --acknowledge-bridge-ownership")
    try:
        result, response_bytes = probe_once(
            args.host, args.cube_port, args.timeout, args.log
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(f"query result={result}; controller_reply=unverified; "
          f"response_bytes={response_bytes}; log={args.log}")
    return 0 if response_bytes else 1


if __name__ == "__main__":
    raise SystemExit(main())
