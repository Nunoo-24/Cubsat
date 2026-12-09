"""What the connected device can do (pure, no Tk).

The device reports its commands and narrowed limits in CAPABILITIES (ICD 0.5).
Until that information is available, only discovery, telemetry and STOP are offered.
"""
from dataclasses import dataclass

from Shared.python.tmtc_commands import COMMANDS, validate_capabilities


@dataclass(frozen=True)
class DeviceCapabilities:
    device: str
    commands: frozenset
    limits: dict
    sensors: tuple
    zero_reference: str
    camera: str
    link_loss_action: str
    wheel_indices: tuple = ()


# Only discovery and the universal emergency stop are safe before device
# capabilities are known. Optional telemetry subscriptions must be advertised
# by the device; otherwise USB Cube links receive an unsupported command.
ALWAYS_AVAILABLE = frozenset({"GET_CAPABILITIES", "STOP"})
UNKNOWN = DeviceCapabilities("UNKNOWN", ALWAYS_AVAILABLE, {}, (), "NONE", "NONE", "NONE")


def from_payload(data):
    """Validated CAPABILITIES payload -> DeviceCapabilities (names this GS does not know are ignored)."""
    validate_capabilities(data)
    # Older Cube firmware reports only a shared RPM range. The active
    # commissioning profile is X-only; until a device explicitly advertises
    # per-wheel support, keep Y/Z disabled in the Ground Station.
    wheels = data.get("wheel_indices")
    if wheels is None:
        wheels = [1] if data["device"] == "CUBE" and "SET_WHEEL_RPM" in data["commands"] else []
    return DeviceCapabilities(
        data["device"], frozenset(n for n in data["commands"] if n in COMMANDS),
        {name: (float(lo), float(hi)) for name, (lo, hi) in data["limits"].items()},
        tuple(data["sensors"]), data["zero_reference"], data["camera"],
        data["link_loss_action"], tuple(wheels))


def supports(caps, msg_id):
    return msg_id in ALWAYS_AVAILABLE or msg_id in caps.commands


def limit(caps, key, fallback):
    """The device's (low, high) for ``key``, else the ICD range ``fallback``."""
    return caps.limits.get(key, tuple(fallback))


def zero_note(caps):
    if caps.zero_reference == "MAGNETIC_NORTH":
        return "Heading follows the magnetometer (magnetic-field sensor); metal and mains wiring can shift it."
    return ""
