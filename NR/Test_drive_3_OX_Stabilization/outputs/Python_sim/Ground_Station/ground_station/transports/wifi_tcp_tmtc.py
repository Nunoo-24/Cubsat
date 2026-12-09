"""Wi-Fi and simulator TCP TMTC transport with capped reconnect timing."""
from __future__ import annotations
import socket

def open_tcp(host, port, *, connect_timeout=3.0, io_timeout=1.0):
    """Connect to a TMTC TCP endpoint with separate connect/read timeouts.

    Hostnames are resolved on every call so callers can reuse this for
    reconnects after a hotspot or DHCP change.
    """
    if not isinstance(host, str) or not host.strip():
        raise ValueError("TCP host must be a non-empty string")
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError("TCP port must be an integer from 1 to 65535")
    if connect_timeout <= 0 or io_timeout <= 0:
        raise ValueError("TCP timeouts must be positive")
    link = socket.create_connection((host.strip(), port), timeout=connect_timeout)
    try:
        link.settimeout(io_timeout)
    except Exception:
        link.close()
        raise
    return link

def tcp_reconnect_delay(attempt):
    """Return capped exponential reconnect delay in seconds (1, 2, 4, 8, 15…)."""
    if type(attempt) is not int or attempt < 0:
        raise ValueError("reconnect attempt must be a non-negative integer")
    return min(1 << min(attempt, 4), 15)
