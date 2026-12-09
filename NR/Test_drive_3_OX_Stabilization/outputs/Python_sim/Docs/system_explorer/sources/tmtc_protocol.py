
"""
Cube ADCS - TMTC Protocol

Shared communication protocol for the Cube Simulator
and Ground Station.

Protocol version: 1
Transport: TCP
Message format: JSON/NDJSON
"""

from dataclasses import dataclass
import json
import math
import time

PROTOCOL_VERSION = 1
MAX_MESSAGE_BYTES = 1024
MAX_WIRE_INTEGER = (1 << 53) - 1

def _reject_non_finite_constant(value):
    """
    Reject non-standard JSON constants such as
    NaN, Infinity, and -Infinity.
    """
    raise ValueError(f"Invalid JSON constant: {value}")


def _finite_float(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("JSON number is not finite")
    return number


def validate_wire_integer(value, name="value"):
    """Enforce the ICD 0.2 integer profile without rounding through float."""
    if type(value) is not int or not 0 <= value <= MAX_WIRE_INTEGER:
        raise ValueError(f"{name} must be an integer in [0, {MAX_WIRE_INTEGER}]")
    return value

def create_message(seq, msg_id, data, *, t_ms=None):
    """
    Create a TMTC envelope. A caller may supply its monotonic clock explicitly.

    Args:
        seq: Message sequence number.
        msg_id: Message identifier.
        data: Message-specific payload.

    Returns:
        A dictionary containing the TMTC message.
    """

    message = {
        "version": PROTOCOL_VERSION,
        "seq": seq,
        "msg_id": msg_id,
        "t_ms": time.monotonic_ns() // 1_000_000 if t_ms is None else t_ms,
        "data": data,
    }

    return message


def encode_message(message):
    """
    Encode a TMTC message into UTF-8 NDJSON bytes.

    Args:
        message: TMTC message dictionary.

    Returns:
        Bytes containing the JSON message followed by
        a newline delimiter.
    """
    validate_message(message)

    json_text = json.dumps(
        message,
        separators=(",", ":"),
        allow_nan=False,
    )

    encoded = json_text.encode("utf-8")

    if len(encoded) > MAX_MESSAGE_BYTES:
        raise ValueError("TMTC message exceeds size limit")

    return encoded + b"\n"


def decode_message(encoded):
    """
    Decode a complete UTF-8 NDJSON message.

    Args:
        encoded: Bytes containing one JSON message
                 followed by a newline delimiter.

    Returns:
        The decoded TMTC message as a dictionary.

    Raises:
        TypeError: If the input is not bytes.
        ValueError: If the message is malformed.
    """

    if not isinstance(encoded, bytes):
        raise TypeError("TMTC message must be bytes")

    if not encoded.endswith(b"\n"):
        raise ValueError("Missing newline delimiter")

    if encoded.count(b"\n") != 1:
        raise ValueError("Expected exactly one NDJSON message")

    payload = encoded[:-1]

    if len(payload) > MAX_MESSAGE_BYTES:
        raise ValueError("TMTC message exceeds size limit")

    try:
        message = json.loads(
            payload.decode("utf-8"),
            parse_constant=_reject_non_finite_constant,
            parse_float=_finite_float,
        )
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ValueError("Invalid JSON or UTF-8 data") from error


    if not isinstance(message, dict):
        raise ValueError("TMTC message must be a dictionary")

    return message


def validate_message(message):
    """
    Validate the common TMTC message structure.

    Args:
        message: Decoded TMTC message.

    Returns:
        True if the message is valid.

    Raises:
        ValueError: If the message violates the ICD.
    """

    if not isinstance(message, dict):
        raise ValueError("TMTC message must be a dictionary")

    required_fields = {
        "version",
        "seq",
        "msg_id",
        "t_ms",
        "data",
    }

    missing_fields = required_fields - message.keys()

    if missing_fields:
        raise ValueError(
            f"Missing required fields: {sorted(missing_fields)}"
        )

    if (
        type(message["version"]) is not int
        or message["version"] != PROTOCOL_VERSION
    ):
        raise ValueError("Unsupported protocol version")

    validate_wire_integer(message["seq"], "seq")

    if (
        not isinstance(message["msg_id"], str)
        or not message["msg_id"].strip()
    ):
        raise ValueError("Invalid message identifier")

    validate_wire_integer(message["t_ms"], "t_ms")

    if not isinstance(message["data"], dict):
        raise ValueError("Invalid message data")

    return True


def validate_attitude_3d(data):
    """ICD 0.3 additive application payload, separate from common envelope checks."""
    expected = {"quaternion_wxyz": 4, "body_rate_rad_s": 3, "wheel_speed_relative_rad_s": 3}
    if not isinstance(data, dict) or data.keys() != expected.keys():
        raise ValueError("invalid ATTITUDE_3D_DATA fields")
    for name, length in expected.items():
        values = data[name]
        if not isinstance(values, (list, tuple)) or len(values) != length:
            raise ValueError(f"{name} must have length {length}")
        for value in values:
            try:
                valid = type(value) in (int, float) and math.isfinite(value)
            except OverflowError:
                valid = False
            if not valid:
                raise ValueError(f"{name} must contain finite numbers, excluding bool")
    norm = math.hypot(*data["quaternion_wxyz"])
    if abs(norm-1.) > 1e-6:
        raise ValueError("quaternion must have unit norm within 1e-6")
    return True


@dataclass(frozen=True)
class StreamDecodeResult:
    """Complete prefix messages and an optional fatal receive outcome."""

    messages: tuple
    error: str | None = None


class StreamDecodeError(ValueError):
    """Legacy feed() error retaining successfully decoded prefix messages."""

    def __init__(self, result):
        super().__init__(result.error)
        self.messages = list(result.messages)


class NDJSONStreamDecoder:
    """
    Reconstruct complete TMTC messages from a byte stream.

    Handles fragmented messages and multiple messages
    received in a single chunk.
    """

    def __init__(self):
        self._buffer = b""
        self._failed = False

    @property
    def pending_bytes(self):
        return len(self._buffer)

    def feed_result(self, chunk):
        """Decode in order with bounded reassembly; stop at the first error.

        A fatal outcome permanently invalidates this session's decoder. Its
        complete valid prefix remains available for ordered application dispatch.
        Bytes following a fatal frame are never processed.
        """
        if not isinstance(chunk, bytes):
            raise TypeError("Received data must be bytes")
        if self._failed:
            return StreamDecodeResult((), "Decoder belongs to a failed session")
        messages = []
        offset = 0
        while offset < len(chunk):
            delimiter = chunk.find(b"\n", offset)
            end = len(chunk) if delimiter < 0 else delimiter
            if len(self._buffer) + end - offset > MAX_MESSAGE_BYTES:
                self._buffer = b""
                self._failed = True
                return StreamDecodeResult(tuple(messages), "TMTC message exceeds size limit")
            self._buffer += chunk[offset:end]
            if delimiter < 0:
                break
            frame = self._buffer + b"\n"
            self._buffer = b""
            try:
                message = decode_message(frame)
                validate_message(message)
            except (ValueError, RecursionError) as error:
                self._failed = True
                return StreamDecodeResult(tuple(messages), str(error))
            messages.append(message)
            offset = delimiter + 1
        return StreamDecodeResult(tuple(messages))

    def feed(self, chunk):
        """
        Process newly received bytes.

        Args:
            chunk: Bytes received from the TCP connection.

        Returns:
            A list of complete, validated TMTC messages.
        """

        result = self.feed_result(chunk)
        if result.error is not None:
            raise StreamDecodeError(result)
        return list(result.messages)
