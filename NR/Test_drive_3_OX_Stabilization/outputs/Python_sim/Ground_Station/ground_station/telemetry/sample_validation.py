"""Shared validation for timestamped three-axis sensor samples."""
from __future__ import annotations

import math


def validate_vector_sample(data, keys, label):
    if not isinstance(data, dict) or set(data) != set(keys):
        raise ValueError(f"invalid {label} fields")
    timestamp = data["timestamp_us"]
    if type(timestamp) is not int or not 0 <= timestamp <= 0xFFFFFFFFFFFFFFFF:
        raise ValueError(f"{label} timestamp_us must be uint64")
    vectors = {}
    for key in keys[1:]:
        values = data[key]
        if (not isinstance(values, list) or len(values) != 3
                or any(type(value) not in (int, float) or not math.isfinite(value)
                       for value in values)):
            raise ValueError(f"{label} {key} must be three finite numbers")
        vectors[key] = tuple(float(value) for value in values)
    return {"timestamp_us": timestamp, **vectors}
