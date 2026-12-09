"""Capture bounded, sanitized snapshots from the legacy Cube HTTP diagnostics.

This tool issues only GET /info and GET /log through the existing read-only
adapter. It does not connect to the raw-CAN TCP bridge and cannot send a motor
command. Output files are created exclusively with owner-only permissions.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import sys
import time

# Support the documented direct invocation `python tools/cubo_http_capture.py`.
PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from Ground_Station.ground_station.transports.legacy_wifi_http import (
    _valid_host,
    fetch_snapshot,
)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True,
                        help="Cube hostname or IPv4 address on the reachable Wi-Fi network")
    parser.add_argument("--samples", type=int, default=10,
                        help="number of GET /info + GET /log snapshots (default: 10)")
    parser.add_argument("--interval", type=float, default=1.0,
                        help="seconds between snapshots (default: 1)")
    parser.add_argument("--timeout", type=float, default=4.0,
                        help="timeout per HTTP request in seconds (default: 4)")
    parser.add_argument("--log", type=Path, required=True,
                        help="new JSONL output path; existing files are never overwritten")
    return parser


def _validate_bounds(samples: int, interval: float, timeout: float) -> None:
    if type(samples) is not int or not 1 <= samples <= 3600:
        raise ValueError("--samples must be between 1 and 3600")
    if not 0.1 <= interval <= 60.0:
        raise ValueError("--interval must be between 0.1 and 60 seconds")
    if not 0.1 <= timeout <= 30.0:
        raise ValueError("--timeout must be between 0.1 and 30 seconds")


def _open_log(path: Path):
    path = path.expanduser()
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    os.chmod(path, 0o600)
    return os.fdopen(descriptor, "w", encoding="utf-8", buffering=1)


def _record(log, *, host: str, sample: int, snapshot=None, error=None) -> None:
    row = {
        "utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
        "monotonic_ns": time.monotonic_ns(),
        "sample": sample,
        "host": host,
        "requests": ["GET /info", "GET /log"],
        "result": "ok" if snapshot is not None else "error",
    }
    if snapshot is not None:
        # fetch_snapshot has already allowlisted fields and log formats.
        row["snapshot"] = snapshot
    else:
        row["error"] = error
    log.write(json.dumps(row, separators=(",", ":"), ensure_ascii=True) + "\n")
    log.flush()


def capture(host: str, samples: int, interval: float, timeout: float,
            log_path: Path, *, fetcher=fetch_snapshot, sleeper=time.sleep) -> tuple[int, int]:
    host = _valid_host(host)
    _validate_bounds(samples, interval, timeout)
    successes = failures = 0
    with _open_log(log_path) as log:
        for sample in range(1, samples + 1):
            started = time.monotonic()
            try:
                snapshot = fetcher(host, timeout)
            except Exception as exc:  # each failure is evidence; continue bounded sampling
                failures += 1
                _record(log, host=host, sample=sample,
                        error=type(exc).__name__)
                print(f"sample {sample}/{samples}: {type(exc).__name__}", file=sys.stderr)
            else:
                successes += 1
                _record(log, host=host, sample=sample, snapshot=snapshot)
                print(f"sample {sample}/{samples}: GET /info and /log succeeded")
            if sample < samples:
                sleeper(max(0.0, interval - (time.monotonic() - started)))
    return successes, failures


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        successes, failures = capture(
            args.host, args.samples, args.interval, args.timeout, args.log
        )
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(f"capture complete: {successes} successful, {failures} failed; "
          f"log: {args.log}")
    return 0 if successes else 1


if __name__ == "__main__":
    raise SystemExit(main())
