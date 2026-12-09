"""Strict validation for independent measured wheel-speed telemetry."""

import math

MAX_WIRE_INTEGER = 9007199254740991
FIELDS = frozenset({"timestamp_us", "source", "wheel_indices",
                    "sample_timestamp_us", "relative_rad_s", "valid"})


def validate_motor_speeds(data):
    """Return normalized values; absent measurements remain None."""
    if not isinstance(data, dict) or set(data) != FIELDS:
        raise ValueError("invalid MOTOR_SPEEDS fields")
    stamp = data["timestamp_us"]
    if type(stamp) is not int or not 0 <= stamp <= MAX_WIRE_INTEGER:
        raise ValueError("invalid MOTOR_SPEEDS timestamp_us")
    if data["source"] not in ("HARDWARE", "SIMULATED"):
        raise ValueError("invalid MOTOR_SPEEDS source")
    if type(data["wheel_indices"]) is not list or data["wheel_indices"] != [1, 2, 3] or any(
        type(value) is not int for value in data["wheel_indices"]
    ):
        raise ValueError("invalid MOTOR_SPEEDS wheel_indices")
    for key in ("sample_timestamp_us", "relative_rad_s", "valid"):
        if type(data[key]) is not list or len(data[key]) != 3:
            raise ValueError(f"invalid MOTOR_SPEEDS {key}")
    for sample, speed, valid in zip(data["sample_timestamp_us"], data["relative_rad_s"], data["valid"]):
        if type(valid) is not bool:
            raise ValueError("invalid MOTOR_SPEEDS valid flag")
        if valid:
            if type(sample) is not int or not 0 <= sample <= stamp:
                raise ValueError("invalid MOTOR_SPEEDS sample timestamp")
            if type(speed) not in (int, float) or not math.isfinite(speed):
                raise ValueError("invalid MOTOR_SPEEDS speed")
        elif sample is not None or speed is not None:
            raise ValueError("unavailable MOTOR_SPEEDS entries must be null")
    return {"timestamp_us": stamp, "source": data["source"],
            "wheel_indices": (1, 2, 3),
            "sample_timestamp_us": tuple(data["sample_timestamp_us"]),
            "relative_rad_s": tuple(None if v is None else float(v) for v in data["relative_rad_s"]),
            "valid": tuple(data["valid"])}


def validate_motor_feedback_timeout_status(data):
    keys = {"timeout_ms", "minimum_ms", "maximum_ms", "applied"}
    if not isinstance(data, dict) or data.keys() != keys:
        raise ValueError("invalid MOTOR_FEEDBACK_TIMEOUT_STATUS fields")
    for key in ("timeout_ms", "minimum_ms", "maximum_ms"):
        if type(data[key]) is not int:
            raise ValueError(f"{key} must be an integer number of milliseconds")
    if (data["minimum_ms"] < 100 or data["minimum_ms"] > data["maximum_ms"] or
            not data["minimum_ms"] <= data["timeout_ms"] <= data["maximum_ms"]):
        raise ValueError("motor feedback timeout is outside the advertised range")
    if type(data["applied"]) is not bool:
        raise ValueError("applied must be Boolean")
    return True
