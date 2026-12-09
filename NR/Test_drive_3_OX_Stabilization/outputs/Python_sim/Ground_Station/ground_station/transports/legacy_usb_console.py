"""Read-only parser for the installed ``cubo`` firmware's USB diagnostics.

This is deliberately separate from the Ground Station's NDJSON TMTC decoder:
the running cube image currently writes ESP-IDF log lines to USB Serial/JTAG.
"""
from __future__ import annotations

import base64
import binascii
import math
import re

from Shared.python.tmtc_protocol import NDJSONStreamDecoder


_PREFIX = re.compile(r"^(?P<level>[EWIDV])\s*\((?P<ticks>\d+)\)\s*(?P<tag>[^:]+):\s*(?P<message>.*)$")
_VISION = re.compile(
    r"vis[aã]o:\s*(?P<frames>\d+)\s+imagens?,\s*(?P<failed>\d+)\s+falhas?,\s*"
    r"(?P<targets>\d+)\s+com\s+alvo,\s*(?P<sent>\d+)\s+enviadas?,\s*"
    r"pico\s+(?P<peak>\d+)\s*/\s*255", re.IGNORECASE)
_BIAS = re.compile(
    r"(?:girosc[oó]pio\s+calibrado:\s*)?desvio\s*([+-]?\d+(?:\.\d+)?)\s*"
    r"([+-]\d+(?:\.\d+)?)\s*([+-]\d+(?:\.\d+)?)\s*graus/s\s*\(cru\)", re.IGNORECASE)
_LEGACY_BIAS = re.compile(
    r"desvio agora\s*([+-]\d+(?:\.\d+)?)\s+([+-]\d+(?:\.\d+)?)\s+"
    r"([+-]\d+(?:\.\d+)?)\s*graus/s\s*\(cru\)", re.IGNORECASE)
_CAMERA_SIZE = re.compile(r"(\d+)\s*x\s*(\d+)\s+(RGB\w+),\s*sensor\s+(0x[0-9a-f]+)", re.IGNORECASE)
_BATTERY = re.compile(
    r"(?:sem bateria ligada\s*\(\s*|bateria ligada\s*:?\s*|bateria\s*:?\s*)"
    r"(\d+(?:\.\d+)?)\s*V", re.IGNORECASE)
_LEGACY_BATTERY = re.compile(
    r"diag bateria:\s*A0\s*([-+0-9.eE]+)\s*V\s*->\s*([-+0-9.eE]+)\s*V"
    r"\s*\(moteus\s+([-+0-9.eE]+)\s*V\)", re.IGNORECASE)
_CAN_STATUS = re.compile(
    r"diag CAN(?P<bus>[0-2]):\s*modo\s+(?P<mode>\d+)\s+TEC=(?P<tec>\d+)\s+"
    r"REC=(?P<rec>\d+)\s*\|\s*(?P<state>sem erros|.+)$", re.IGNORECASE)
_APP_VERSION = re.compile(r"App version:\s*(.+)", re.IGNORECASE)
_PROJECT = re.compile(r"Project name:\s*(.+)", re.IGNORECASE)
_IDF = re.compile(r"ESP-IDF:\s*(.+)", re.IGNORECASE)
_DEVICE_IP = re.compile(r"Device IP:\s*((?:\d{1,3}\.){3}\d{1,3})", re.IGNORECASE)
_WIFI_RSSI = re.compile(r"Wi-Fi RSSI:\s*(-?\d+)\s*dBm", re.IGNORECASE)
_DEVICE_UPTIME = re.compile(r"Device uptime:\s*([0-9.]+)\s*s", re.IGNORECASE)
_I2C = re.compile(r"I2C responde em:\s*(.+)", re.IGNORECASE)
_IMU = re.compile(r"pronto\s*\(WHO_AM_I=(0x[0-9a-f]+),\s*(.+)\)", re.IGNORECASE)
_CAMERA_ID = re.compile(r"Detected\s+(OV\d+)\s+camera", re.IGNORECASE)
_SENSOR_ROW = re.compile(
    r"^(?P<kind>IMU|MAG),(?P<timestamp>\d+),(?P<status>OK|BUS_ERROR|NOT_READY)"
    r"(?:,(?P<values>[-+0-9.eE,]+))?$", re.IGNORECASE)
_BATTERY_ROW = re.compile(r"^BATT,(?P<timestamp>\d+),(?P<status>OK|ERROR)(?:,(?P<voltage>[-+0-9.eE]+))?$", re.IGNORECASE)
_CAMERA_ROW = re.compile(
    r"^CAMERA,(?P<timestamp>\d+),(?P<status>OK|UNAVAILABLE|BUS_ERROR)"
    r"(?:,(?P<width>\d+),(?P<height>\d+),(?P<hfov>[-+0-9.eE]+),"
    r"(?P<detected>[01]),(?P<x>[-+0-9.eE]+),(?P<y>[-+0-9.eE]+),"
    r"(?P<score>\d+),(?P<frames>\d+))?$", re.IGNORECASE)
_IMAGE_PREFIX = "IMAGE,"
_MCP_PROBE = re.compile(
    r"^# mcp2518fd-spi-probe: (?P<status>no valid device response|CS=GPIO3)"
    r".*?DEVID=(?P<devid>0x[0-9a-f]+).*?OSC=(?P<osc>0x[0-9a-f]+).*$",
    re.IGNORECASE)


def parse_sensor_csv_record(line: str):
    """Return one typed sensor row from adcs-sensor-log CSV, or None."""
    match = _SENSOR_ROW.fullmatch(line.strip())
    if not match:
        return None
    kind, status = match.group("kind").upper(), match.group("status").upper()
    timestamp_us = int(match.group("timestamp"))
    raw = match.group("values")
    expected = 6 if kind == "IMU" else 3
    try:
        values = tuple(float(v) for v in raw.split(",")) if raw else ()
    except ValueError:
        return None
    if status == "OK":
        if len(values) != expected or not all(math.isfinite(v) for v in values):
            return None
    elif values:
        return None
    return {"kind": kind, "status": status, "timestamp_us": timestamp_us, "values": values}


def parse_usb_image_frame(line: str):
    """Decode one USB JPEG frame: IMAGE,t_us,id,width,height,bytes,base64."""
    if not line.startswith(_IMAGE_PREFIX):
        return None
    parts = line.rstrip("\r\n").split(",", 6)
    if len(parts) != 7:
        return None
    try:
        timestamp_us, frame_id, width, height, byte_count = map(int, parts[1:6])
    except ValueError:
        return None
    if not (0 <= timestamp_us <= 2**64 - 1 and 0 <= frame_id <= 2**32 - 1
            and 2 <= width <= 640 and 2 <= height <= 640 and 4 <= byte_count <= 180_000):
        return None
    try:
        jpeg = base64.b64decode(parts[6], validate=True)
    except (ValueError, binascii.Error):
        return None
    if len(jpeg) != byte_count or not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
        return None
    return {"timestamp_us": timestamp_us, "frame_id": frame_id,
            "width": width, "height": height, "jpeg": jpeg}


def _parse_sensor_csv(text: str):
    """Decode the recorder's CSV rows into user-readable diagnostic updates."""
    record = parse_sensor_csv_record(text)
    if record is None:
        return None
    kind, status = record["kind"], record["status"]
    timestamp = record["timestamp_us"] / 1_000_000
    if status != "OK":
        return ({"IMU live status" if kind == "IMU" else "Magnetometer live status": status}, "WARN")
    values = record["values"]
    if kind == "IMU":
        gx, gy, gz, ax, ay, az = values
        return ({
            "IMU accelerometer (instant, m/s²)": f"{ax:+.4f}, {ay:+.4f}, {az:+.4f}",
            "IMU gyroscope (instant, rad/s)": f"{gx:+.5f}, {gy:+.5f}, {gz:+.5f}",
            "IMU sample time": f"{timestamp:.6f} s (boot monotonic)",
        }, "INFO")
    mx, my, mz = values
    return ({
        "Magnetometer field (instant, T)": f"{mx:+.7g}, {my:+.7g}, {mz:+.7g}",
        "Magnetometer sample time": f"{timestamp:.6f} s (boot monotonic)",
    }, "INFO")


def _parse_camera_csv(text: str):
    """Decode optional camera detection metadata; this is not a pixel stream."""
    match = _CAMERA_ROW.fullmatch(text.strip())
    if not match:
        return None
    status = match.group("status").upper()
    if status != "OK":
        return ({"Camera telemetry": status}, "WARN" if status == "BUS_ERROR" else "INFO")
    if match.group("width") is None:
        return None
    width, height = int(match.group("width")), int(match.group("height"))
    hfov = float(match.group("hfov"))
    if not (2 <= width <= 640 and 2 <= height <= 640 and 10 <= hfov <= 170):
        return None
    detected = match.group("detected") == "1"
    x, y = float(match.group("x")), float(match.group("y"))
    if detected and not (0 <= x < width and 0 <= y < height):
        return None
    updates = {
        "Camera telemetry": "Live detector metadata (not image pixels)",
        "Camera frame": f"{width} x {height}; HFOV {hfov:.1f}°",
        "Camera target": (f"x={x:.1f}px, y={y:.1f}px; "
                          f"score {match.group('score')}/255" if detected else "Not detected"),
        "Camera frames processed": match.group("frames"),
    }
    return updates, "INFO"


def _parse_battery_csv(text: str):
    match = _BATTERY_ROW.fullmatch(text.strip())
    if match is None:
        return None
    if match.group("status").upper() != "OK" or match.group("voltage") is None:
        return ({"Battery voltage": "Unavailable: ADC read error"}, "WARN")
    try:
        voltage = float(match.group("voltage"))
    except ValueError:
        return None
    if not math.isfinite(voltage) or voltage < 0 or voltage > 30:
        return None
    return ({"Battery voltage": f"{voltage:.2f} V (D0 divider)"}, "INFO")


def parse_cubo_log_line(line: str) -> tuple[dict[str, str], str]:
    """Return normalized diagnostic updates and a useful severity for one line."""
    text = line.strip()
    if not text:
        return {}, "INFO"
    mcp_probe = _MCP_PROBE.fullmatch(text)
    if mcp_probe is not None:
        if mcp_probe.group("status").lower() == "no valid device response":
            details = f"No response (DEVID {mcp_probe.group('devid')}; OSC {mcp_probe.group('osc')})"
            return ({"MCP2518FD SPI": details,
                     "Motor bus voltage (drive telemetry)": "Unavailable: MCP2518FD is not responding"}, "WARN")
        detail = f"SPI response present (DEVID {mcp_probe.group('devid')}; OSC {mcp_probe.group('osc')})"
        return ({"MCP2518FD SPI": detail}, "INFO")
    parsed = _parse_sensor_csv(text) or _parse_camera_csv(text) or _parse_battery_csv(text)
    if parsed is not None:
        return parsed
    match = _PREFIX.match(text)
    if not match:
        # Camera HAL emits a few plain diagnostics without an ESP-IDF prefix.
        level = "WARN" if any(word in text.lower() for word in ("error", "falha", "timeout")) else "INFO"
        return {}, level

    level = {"E": "ERROR", "W": "WARN"}.get(match.group("level"), "INFO")
    tag = match.group("tag").strip().lower()
    message = match.group("message").strip()
    updates: dict[str, str] = {"Firmware log uptime": f"{int(match.group('ticks')) / 1000:.3f} s"}

    for pattern, key in ((_PROJECT, "Project"), (_APP_VERSION, "Firmware version"), (_IDF, "ESP-IDF")):
        found = pattern.search(message)
        if found:
            updates[key] = found.group(1).strip()

    found = _I2C.search(message)
    if found:
        updates["I2C devices"] = found.group(1).strip()
    found = _DEVICE_IP.search(message)
    if found:
        updates["Cube IP"] = found.group(1)
    found = _WIFI_RSSI.search(message)
    if found:
        updates["Wi-Fi RSSI"] = f"{int(found.group(1))} dBm"
    found = _DEVICE_UPTIME.search(message)
    if found:
        updates["Cube uptime"] = f"{float(found.group(1)):.1f} s"
    found = _CAN_STATUS.search(message)
    if found:
        state = found.group("state").strip()
        updates[f"CAN{found.group('bus')}"] = (
            f"mode {found.group('mode')}, TEC {found.group('tec')}, REC {found.group('rec')}; {state}")
        if state.lower() != "sem erros" or int(found.group("tec")) or int(found.group("rec")):
            level = "WARN"
    if "i2c" in message.lower() and "presente" in message.lower():
        updates["I2C"] = "Present"
    if "imu" in message.lower() and "presente" in message.lower():
        updates["IMU"] = "Present"
    if "magnet" in message.lower() and "presente" in message.lower():
        updates["Magnetometer"] = "Present"
    if "camara" in message.lower() and "presente" in message.lower():
        updates["Camera"] = "Present"
    if "can-fd" in message.lower() and "presente" in message.lower():
        updates["CAN-FD"] = "Present"
    if "bateria" in message.lower() and "presente" in message.lower():
        updates["Battery monitor"] = "Present"

    found = _IMU.search(message)
    if found and ("mpu" in tag or "imu" in tag):
        updates["IMU identity / range"] = f"WHO_AM_I {found.group(1)}; {found.group(2)}"
    if "lis3mdl" in tag and "pronto" in message.lower():
        ident = re.search(r"WHO_AM_I=(0x[0-9a-f]+),\s*(.+)\)", message, re.IGNORECASE)
        updates["Magnetometer identity / range"] = (
            f"WHO_AM_I {ident.group(1)}; {ident.group(2)}" if ident else "Initialized")

    found = _CAMERA_SIZE.search(message)
    if found:
        updates["Camera format"] = f"{found.group(1)} x {found.group(2)} {found.group(3)}; sensor {found.group(4)}"
        updates["Camera"] = "Initialized"
    found = _CAMERA_ID.search(message)
    if found:
        updates["Camera sensor"] = found.group(1).upper()
        updates["Camera"] = "Detected"

    found = _VISION.search(message)
    if found:
        updates["Camera frames processed"] = found.group("frames")
        updates["Camera frames failed"] = found.group("failed")
        updates["Frames with target"] = found.group("targets")
        updates["Camera results sent"] = found.group("sent")
        updates["Peak detector score"] = f"{found.group('peak')} / 255"

    found = _LEGACY_BIAS.search(message) or _BIAS.search(message)
    if found:
        updates["Gyroscope startup bias"] = ", ".join(f"{float(value):+.2f}" for value in found.groups()) + " deg/s"

    found = _LEGACY_BATTERY.search(message)
    if found:
        _adc_v, pack_v, motor_v = (float(value) for value in found.groups())
        updates["Battery voltage"] = f"{pack_v:.2f} V (pack)"
        updates["Motor bus voltage (drive telemetry)"] = f"{motor_v:.2f} V (moteus bus)"
        updates["Battery"] = "Connected"
    else:
        found = _BATTERY.search(message)
    if found and not _LEGACY_BATTERY.search(message):
        updates["Battery voltage"] = f"{float(found.group(1)):.2f} V"
        if "sem bateria" in message.lower():
            updates["Battery"] = "Not connected"

    if "erro-passivo" in message.lower() or "ninguem confirma" in message.lower():
        bus = re.search(r"CAN(\d+)", message, re.IGNORECASE)
        key = f"CAN{bus.group(1)}" if bus else "CAN-FD"
        updates[key] = "No acknowledgement; error-passive"
        level = "WARN"
    elif "falha" in message.lower() and "camara" in message.lower():
        updates["Camera"] = "Capture error"
        level = "WARN"

    return updates, level


class CuboLogDecoder:
    """Bounded, chunk-safe line decoder for UTF-8 ESP-IDF console output."""
    MAX_LINE_BYTES = 256 * 1024

    def __init__(self):
        self._buffer = bytearray()
        self._discarding = False

    def feed(self, chunk: bytes) -> list[str]:
        lines = []
        for byte in chunk:
            if byte == 10:
                if not self._discarding:
                    lines.append(self._buffer.decode("utf-8", errors="replace").rstrip("\r"))
                self._buffer.clear()
                self._discarding = False
            elif not self._discarding:
                if len(self._buffer) >= self.MAX_LINE_BYTES:
                    self._buffer.clear()
                    self._discarding = True
                else:
                    self._buffer.append(byte)
        return lines


class MixedUsbStreamDecoder:
    """Split newline-delimited USB diagnostics and TMTC JSON on one cable."""

    def __init__(self):
        self._lines = CuboLogDecoder()
        self._tmtc = NDJSONStreamDecoder()

    def feed(self, chunk: bytes):
        messages = []
        diagnostics = []
        errors = []
        for line in self._lines.feed(chunk):
            if line.lstrip().startswith("{"):
                result = self._tmtc.feed_result(line.encode("utf-8") + b"\n")
                messages.extend(result.messages)
                if result.error:
                    # The newline is a framing boundary. Drop this malformed
                    # record and continue at the next line instead of forcing
                    # the caller to tear down a still-usable USB session.
                    errors.append(f"{result.error}; prefix={line[:96]!r}")
                    self._tmtc = NDJSONStreamDecoder()
            else:
                diagnostics.append(line)
        return messages, diagnostics, "; ".join(errors) if errors else None
