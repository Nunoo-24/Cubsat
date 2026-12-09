"""Read-only adapter for the legacy cubo HTTP diagnostics endpoints.

Only GET /info and GET /log are used. The Wi-Fi-side PowerShell bridge is
sanitized in PowerShell before data crosses back into WSL; no raw response body
or credential-like fields are emitted by this module.
"""
from __future__ import annotations

import base64
import json
import math
import os
import re
import shutil
import socket
import subprocess
import time
from collections import OrderedDict
from urllib.error import URLError
from urllib.request import urlopen


_SAFE_LOG = re.compile(
    r"^[EWIDV]\s*\(\d+\)\s*(?:mcp2518fd|cubo):\s*"
    r"(?:diag CAN[0-2]: modo \d+ TEC=\d+ REC=\d+ \| sem erros|"
    r"diag bateria: A0 [-+0-9.eE]+ V -> [-+0-9.eE]+ V \(moteus [-+0-9.eE]+ V\)|"
    r"vis[aã]o: \d+ imagens?, \d+ falhas?, \d+ com alvo, \d+ enviadas?, pico \d+\s*/?255|"
    r"girosc[oó]pio parado: desvio agora [-+0-9. ]+ graus/s \(cru\))$",
    re.IGNORECASE,
)
_HOST = re.compile(r"^[A-Za-z0-9.-]{1,253}$")
_INFO_KEYS = ("versao", "idf", "ip", "rssi", "uptime_s")
_PS_SCRIPT = r'''
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$base = 'http://__HOST__'
$infoResponse = Invoke-WebRequest -UseBasicParsing -TimeoutSec 4 -Uri ($base + '/info')
$logResponse = Invoke-WebRequest -UseBasicParsing -TimeoutSec 4 -Uri ($base + '/log')
$source = $infoResponse.Content | ConvertFrom-Json
$safeInfo = [ordered]@{}
foreach ($name in @('versao','idf','ip','rssi','uptime_s')) {
  $property = $source.PSObject.Properties[$name]
  if ($null -ne $property) { $safeInfo[$name] = $property.Value }
}
$pattern = '^[EWIDV]\s*\(\d+\)\s*(?:mcp2518fd|cubo):\s*(?:diag CAN[0-2]: modo \d+ TEC=\d+ REC=\d+ \| sem erros|diag bateria: A0 [-+0-9.eE]+ V -> [-+0-9.eE]+ V \(moteus [-+0-9.eE]+ V\)|vis[aã]o: \d+ imagens?, \d+ falhas?, \d+ com alvo, \d+ enviadas?, pico \d+\s*/?255|girosc[oó]pio parado: desvio agora [-+0-9. ]+ graus/s \(cru\))$'
$safeLogs = @()
foreach ($line in ($logResponse.Content -split "`r?`n")) {
  if ($line -match $pattern) { $safeLogs += $line }
}
[ordered]@{ info = $safeInfo; logs = $safeLogs } | ConvertTo-Json -Compress -Depth 5
'''


def _valid_host(host: str) -> str:
    host = str(host).strip()
    if not _HOST.fullmatch(host) or ".." in host or host.startswith(".") or host.endswith("."):
        raise ValueError("Cube HTTP host must be a hostname or IPv4 address")
    return host


def _sanitize_snapshot(data):
    if not isinstance(data, dict) or set(data) != {"info", "logs"}:
        raise ValueError("invalid cubo HTTP snapshot")
    info = data["info"]
    logs = data["logs"]
    if not isinstance(info, dict) or not isinstance(logs, list) or len(logs) > 4096:
        raise ValueError("invalid cubo HTTP snapshot fields")
    safe_info = {}
    for key in _INFO_KEYS:
        value = info.get(key)
        if key in ("versao", "idf"):
            if isinstance(value, str) and re.fullmatch(r"[A-Za-z0-9._+\-]{1,96}", value):
                safe_info[key] = value
        elif key == "ip":
            if isinstance(value, str) and re.fullmatch(r"(?:\d{1,3}\.){3}\d{1,3}", value):
                safe_info[key] = value
        elif key == "rssi":
            if type(value) is int and -120 <= value <= 0:
                safe_info[key] = value
        elif key == "uptime_s":
            if type(value) in (int, float) and math.isfinite(value) and 0 <= value <= 10**9:
                safe_info[key] = float(value)
    safe_logs = []
    for line in logs:
        if isinstance(line, str) and len(line) <= 512 and _SAFE_LOG.fullmatch(line.strip()):
            safe_logs.append(line.strip())
    return {"info": safe_info, "logs": safe_logs}


def _fetch_urllib(host, timeout):
    base = f"http://{host}"
    with urlopen(base + "/info", timeout=timeout) as response:
        info = json.loads(response.read(32_768).decode("utf-8"))
    with urlopen(base + "/log", timeout=timeout) as response:
        log = response.read(32_768).decode("utf-8", errors="replace")
    if not isinstance(info, dict):
        raise ValueError("Cube /info returned invalid JSON")
    return _sanitize_snapshot({"info": info, "logs": log.splitlines()})


def _fetch_powershell(host, timeout):
    executable = shutil.which("powershell.exe") or shutil.which("powershell")
    if not executable:
        raise OSError("Windows PowerShell bridge is unavailable")
    # Host syntax has already been restricted, so embedding it cannot run PS code.
    script = _PS_SCRIPT.replace("__HOST__", host)
    encoded = base64.b64encode(script.encode("utf-16le")).decode("ascii")
    result = subprocess.run(
        [executable, "-NoProfile", "-NonInteractive", "-ExecutionPolicy", "Bypass",
         "-EncodedCommand", encoded],
        capture_output=True, text=True, encoding="utf-8", errors="replace",
        timeout=max(timeout * 2 + 2, 8), check=False,
    )
    if result.returncode:
        # Never echo stdout/stderr: either can contain device response data.
        raise OSError(f"Windows PowerShell HTTP bridge failed (exit {result.returncode})")
    try:
        return _sanitize_snapshot(json.loads(result.stdout.strip()))
    except (json.JSONDecodeError, ValueError) as exc:
        raise OSError("Windows PowerShell HTTP bridge returned invalid sanitized data") from exc


def fetch_snapshot(host, timeout=4.0, *, force_powershell=False):
    """Fetch a safe snapshot using direct HTTP or the WSL-to-Windows bridge."""
    host = _valid_host(host)
    if force_powershell or os.name == "nt" or os.environ.get("WSL_DISTRO_NAME"):
        return _fetch_powershell(host, timeout)
    try:
        return _fetch_urllib(host, timeout)
    except (URLError, TimeoutError, OSError):
        if shutil.which("powershell.exe") or shutil.which("powershell"):
            return _fetch_powershell(host, timeout)
        raise


def _info_lines(info):
    """Turn safe /info fields into the established cubo console format."""
    ticks = int(float(info.get("uptime_s", 0)) * 1000)
    lines = []
    if "versao" in info:
        lines.append(f"I ({ticks}) cubo: App version: {info['versao']}")
    if "idf" in info:
        lines.append(f"I ({ticks}) cubo: ESP-IDF: {info['idf']}")
    if "ip" in info:
        lines.append(f"I ({ticks}) cubo: Device IP: {info['ip']}")
    if "rssi" in info:
        lines.append(f"I ({ticks}) cubo: Wi-Fi RSSI: {info['rssi']} dBm")
    if "uptime_s" in info:
        lines.append(f"I ({ticks}) cubo: Device uptime: {float(info['uptime_s']):.1f} s")
    return lines


class CuboHttpDiagnosticsLink:
    """Socket-shaped, polling, read-only link for the old cubo HTTP API."""

    def __init__(self, host, *, interval=1.0, timeout=4.0, fetcher=fetch_snapshot):
        self.host = _valid_host(host)
        self.interval = max(0.25, float(interval))
        self.timeout = float(timeout)
        self.fetcher = fetcher
        self._read_timeout = 0.5
        self._buffer = bytearray()
        self._seen = OrderedDict()
        self._last_poll = 0.0
        self._last_info = None
        self._closed = False

    def settimeout(self, seconds):
        self._read_timeout = max(0.05, float(seconds))

    def _queue_snapshot(self):
        snapshot = self.fetcher(self.host, self.timeout)
        fresh = []
        if snapshot["info"] != self._last_info:
            fresh.extend(_info_lines(snapshot["info"]))
            self._last_info = dict(snapshot["info"])
        for line in snapshot["logs"]:
            key = line.strip()
            if key in self._seen:
                continue
            self._seen[key] = None
            fresh.append(key)
        while len(self._seen) > 4096:
            self._seen.popitem(last=False)
        if fresh:
            self._buffer.extend(("\n".join(fresh) + "\n").encode("utf-8"))

    def recv(self, size):
        if self._closed:
            return b""
        deadline = time.monotonic() + self._read_timeout
        while not self._buffer:
            now = time.monotonic()
            if now - self._last_poll >= self.interval:
                self._last_poll = now
                self._queue_snapshot()
                if self._buffer:
                    break
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise socket.timeout("cubo HTTP diagnostics poll timed out")
            time.sleep(min(0.05, remaining))
        chunk = bytes(self._buffer[:size])
        del self._buffer[:size]
        return chunk

    def sendall(self, _data):
        raise OSError("cubo HTTP diagnostics transport is read-only")

    def shutdown(self, _how):
        self.close()

    def close(self):
        self._closed = True
