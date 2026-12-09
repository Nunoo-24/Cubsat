"""Offline audit of previously recorded USB attitude and gyro bench summaries.

Does not connect to a device, replay sparse diagnostics as raw IMU samples, or
claim absolute attitude accuracy. Run with Python 3.10+; no dependencies.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

PREFIX = "BENCH_ATTITUDE "


def finite_vector(value, length):
    return (isinstance(value, list) and len(value) == length
            and all(type(x) in (int, float) and math.isfinite(x) for x in value))


def analyze_attitude(lines):
    result = {
        "records": 0, "valid": 0, "not_valid": 0, "rejected": 0,
        "unavailable": 0, "invalid": 0,
        "first_valid_sent_us": None, "last_valid_sent_us": None,
        "first_invalid_after_valid_sent_us": None,
        "boot_resets_observed": 0, "duplicate_valid_samples": 0,
        "backward_valid_samples": 0, "valid_but_stale_at_emission": 0,
        "max_valid_age_us": None, "max_valid_quaternion_norm_error": None,
    }
    last_sent = None
    last_sample = None
    for line in lines:
        if not line.startswith(PREFIX):
            continue
        result["records"] += 1
        try:
            record = json.loads(line[len(PREFIX):])
            if not isinstance(record, dict) or record.get("schema") != 1:
                raise ValueError("unknown schema")
            valid = record["validity"]
            sample, sent = record["sample_us"], record["sent_us"]
            if (type(valid) is not int or valid not in (0, 1, 2)
                    or type(sample) is not int or type(sent) is not int
                    or not 0 <= sample <= sent
                    or not finite_vector(record["q"], 4)
                    or not finite_vector(record["rates"], 3)):
                raise ValueError("invalid diagnostic")
            norm_error = abs(math.hypot(*record["q"]) - 1.0)
            if valid == 1 and norm_error > 1e-5:
                raise ValueError("non-unit valid quaternion")
        except (ValueError, KeyError, TypeError, OverflowError):
            result["rejected"] += 1
            continue
        if last_sent is not None and sent < last_sent:
            result["boot_resets_observed"] += 1
            last_sample = None
        last_sent = sent
        if valid != 1:
            result["not_valid"] += 1
            result["unavailable" if valid == 0 else "invalid"] += 1
            if valid == 2 and result["valid"] and result["first_invalid_after_valid_sent_us"] is None:
                result["first_invalid_after_valid_sent_us"] = sent
            continue
        result["valid"] += 1
        if result["first_valid_sent_us"] is None:
            result["first_valid_sent_us"] = sent
        result["last_valid_sent_us"] = sent
        if last_sample is not None:
            if sample == last_sample:
                result["duplicate_valid_samples"] += 1
            elif sample < last_sample:
                result["backward_valid_samples"] += 1
        last_sample = sample
        age = sent - sample
        if age >= 500_000:
            result["valid_but_stale_at_emission"] += 1
        result["max_valid_age_us"] = max(result["max_valid_age_us"] or 0, age)
        result["max_valid_quaternion_norm_error"] = max(
            result["max_valid_quaternion_norm_error"] or 0, norm_error)
    return result


def analyze_gyro(record):
    calibration = record["calibration"]
    validation = record["independent_validation"]
    bias = calibration["bias_rad_s"]
    residual = validation["corrected_mean_rad_s"]
    limit = record["verification_max_abs_mean_rad_s"]
    if (not finite_vector(bias, 3) or not finite_vector(residual, 3)
            or type(limit) not in (int, float) or not math.isfinite(limit) or limit <= 0):
        raise ValueError("invalid gyro summary")
    worst = max(abs(x) for x in residual)
    return {
        "calibration_samples": calibration["samples"],
        "independent_samples": validation["samples"],
        "sensor_axis_bias_rad_s": bias,
        "max_abs_independent_mean_rad_s": worst,
        "verification_limit_rad_s": limit,
        "independent_mean_within_recorded_limit": worst <= limit,
        "scope": "recorded stationary offset only; not scale, mounting or absolute attitude",
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--attitude-log", type=Path)
    parser.add_argument("--gyro-calibration", type=Path)
    args = parser.parse_args(argv)
    if not args.attitude_log and not args.gyro_calibration:
        parser.error("provide at least one recorded input")
    result = {}
    if args.attitude_log:
        raw = args.attitude_log.read_bytes()
        result["attitude"] = analyze_attitude(raw.decode("utf-8", errors="replace").splitlines())
        result["attitude"]["sha256"] = hashlib.sha256(raw).hexdigest()
    if args.gyro_calibration:
        raw = args.gyro_calibration.read_bytes()
        result["gyro"] = analyze_gyro(json.loads(raw))
        result["gyro"]["sha256"] = hashlib.sha256(raw).hexdigest()
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
