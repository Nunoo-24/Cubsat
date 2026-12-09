"""Validation helpers for device-resident PID presets (TMTC ICD 0.5)."""
import math

from Shared.python.tmtc_commands import PID_PRESET_COMMANDS, validate_command

PRESET_FIELDS = (
    "kp_rpm_per_rad", "ki_rpm_per_rad_s", "kd_rpm_s_per_rad",
)
MAX_PRESETS = 5
MAX_NAME_LENGTH = 24
STATUSES = {
    "OK", "INVALID_NAME", "INVALID_CONFIGURATION", "FULL", "NOT_FOUND",
    "ACTIVE_PRESET", "STORAGE_FAILURE", "CORRUPT_ACTIVE", "GENERATION_EXHAUSTED",
    "VERIFY_FAILURE", "STABILIZATION_RUNNING", "BAD_PAYLOAD", "UNSUPPORTED", "INVALID_CATALOG",
}


def _number(value, label):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{label} must be a finite number")
    return float(value)


def _valid_name(name, *, allow_empty=False):
    if not isinstance(name, str):
        return False
    if not name and allow_empty:
        return True
    if not 1 <= len(name) <= MAX_NAME_LENGTH or name.strip() != name:
        return False
    return all(("A" <= ch <= "Z") or ("a" <= ch <= "z") or ("0" <= ch <= "9")
               or ch in " _-" for ch in name)


def validate_pid_presets(data):
    if not isinstance(data, dict) or set(data) != {"status", "presets", "active_name", "corrupt_records"}:
        raise ValueError("PID_PRESETS has invalid fields")
    if not isinstance(data["status"], str) or data["status"] not in STATUSES:
        raise ValueError("PID_PRESETS.status is unknown")
    corrupt = data["corrupt_records"]
    if type(corrupt) is not int or not 0 <= corrupt <= MAX_PRESETS:
        raise ValueError("PID_PRESETS.corrupt_records is outside bounds")
    entries = data["presets"]
    if not isinstance(entries, list) or len(entries) > MAX_PRESETS:
        raise ValueError("PID_PRESETS.presets must contain at most five entries")
    result, names = [], set()
    for row in entries:
        if not isinstance(row, dict) or set(row) != {"name", "generation", "values"}:
            raise ValueError("PID_PRESETS entry has invalid fields")
        name = row["name"]
        generation = row["generation"]
        values = row["values"]
        if not _valid_name(name):
            raise ValueError("PID_PRESETS entry has invalid name")
        if name in names:
            raise ValueError("PID_PRESETS contains duplicate names")
        names.add(name)
        if type(generation) is not int or generation < 1:
            raise ValueError("PID_PRESETS generation must be a positive integer")
        if not isinstance(values, list) or len(values) != len(PRESET_FIELDS):
            raise ValueError("PID_PRESETS values must contain three RPM-domain gains")
        config = {key: _number(value, key) for key, value in zip(PRESET_FIELDS, values)}
        payload = {"name": name, **config}
        validate_command("SAVE_PID_PRESET", payload)
        result.append({"name": name, "generation": generation, "configuration": config})
    active_name = data["active_name"]
    if not _valid_name(active_name, allow_empty=True):
        raise ValueError("PID_PRESETS.active_name is invalid")
    if active_name and active_name not in names:
        raise ValueError("PID_PRESETS.active_name does not identify a saved preset")
    return {"status": data["status"], "presets": result,
            "active_name": active_name, "corrupt_records": corrupt}


def validate_pid_preset_status(data):
    if not isinstance(data, dict) or set(data) - {"operation", "status", "name", "configuration"}:
        raise ValueError("PID_PRESET_STATUS has invalid fields")
    if set(data) < {"operation", "status", "name"}:
        raise ValueError("PID_PRESET_STATUS is missing required fields")
    if not isinstance(data["operation"], str) or data["operation"] not in {"GET", "SAVE", "ACTIVATE", "DELETE"}:
        raise ValueError("PID_PRESET_STATUS.operation is unknown")
    if not isinstance(data["status"], str) or data["status"] not in STATUSES:
        raise ValueError("PID_PRESET_STATUS.status is unknown")
    name = data["name"]
    if not _valid_name(name, allow_empty=data["operation"] == "GET"):
        raise ValueError("PID_PRESET_STATUS.name is invalid")
    configuration = data.get("configuration")
    if configuration is not None:
        if data["operation"] not in {"SAVE", "ACTIVATE"}:
            raise ValueError("only successful SAVE/ACTIVATE responses may include a configuration")
        if not isinstance(configuration, dict) or set(configuration) != {"name", "generation", *PRESET_FIELDS}:
            raise ValueError("PID_PRESET_STATUS.configuration has invalid fields")
        if configuration["name"] != name or type(configuration["generation"]) is not int or configuration["generation"] < 1:
            raise ValueError("PID_PRESET_STATUS.configuration identity is invalid")
        values = {key: _number(configuration[key], key) for key in PRESET_FIELDS}
        validate_command("SAVE_PID_PRESET", {"name": name, **values})
    if data["status"] == "OK" and data["operation"] in {"SAVE", "ACTIVATE"} and configuration is None:
        raise ValueError("successful SAVE/ACTIVATE response must return the configuration")
    return data


__all__ = ("PID_PRESET_COMMANDS", "PRESET_FIELDS", "MAX_PRESETS", "MAX_NAME_LENGTH",
           "validate_pid_presets", "validate_pid_preset_status")
