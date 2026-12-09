"""Evidence-based acceptance tracking for physical stabilization trials.

This module never sends actuator commands.  It evaluates timestamped telemetry
from a future device stabilization session; simulator data cannot satisfy a
physical-cube campaign.
"""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class StabilizationSample:
    timestamp_us: int
    quaternion_wxyz: tuple[float, float, float, float]
    imu_age_us: int
    motor_age_us: int
    wheel_speed_rad_s: tuple[float, float, float]
    source: str = "Hardware"
    fault: str | None = None


@dataclass(frozen=True)
class TrialCriteria:
    attitude_tolerance_deg: float = 5.0
    settle_deadline_s: float = 30.0
    hold_duration_s: float = 10.0
    max_imu_age_us: int = 50_000
    max_motor_age_us: int = 100_000
    max_sample_gap_us: int = 100_000


@dataclass(frozen=True)
class TrialResult:
    passed: bool
    reason: str
    settle_time_s: float | None
    max_hold_error_deg: float | None
    sample_count: int


def _unit_quaternion(q):
    if not isinstance(q, (tuple, list)) or len(q) != 4:
        raise ValueError("attitude must be a wxyz quaternion")
    values = tuple(float(v) for v in q)
    if not all(math.isfinite(v) for v in values):
        raise ValueError("attitude must be finite")
    norm = math.hypot(*values)
    if norm < 1e-12 or abs(norm - 1.0) > 1e-3:
        raise ValueError("attitude quaternion must be normalized")
    return tuple(v / norm for v in values)


def _attitude_error_deg(target, measured):
    # q and -q represent the same rotation, so use the absolute dot product.
    cosine = abs(sum(a * b for a, b in zip(target, measured)))
    return math.degrees(2.0 * math.acos(max(-1.0, min(1.0, cosine))))


def evaluate_stabilization_trial(target_quaternion_wxyz, started_us, samples,
                                 criteria=TrialCriteria()):
    """Evaluate one physical target-and-hold run from ordered telemetry samples.

    A run passes only if hardware attitude and motor feedback stay fresh and
    fault-free, and attitude remains inside tolerance continuously for the full
    hold interval before the settle deadline. Sample gaps invalidate continuity.
    """
    target = _unit_quaternion(target_quaternion_wxyz)
    if type(started_us) is not int or started_us < 0:
        raise ValueError("started_us must be a nonnegative integer")
    if not isinstance(criteria, TrialCriteria):
        raise TypeError("criteria must be TrialCriteria")
    numbers = (criteria.attitude_tolerance_deg, criteria.settle_deadline_s,
               criteria.hold_duration_s)
    if not all(math.isfinite(float(v)) and float(v) > 0 for v in numbers):
        raise ValueError("trial tolerances and durations must be finite and positive")
    if min(criteria.max_imu_age_us, criteria.max_motor_age_us,
           criteria.max_sample_gap_us) <= 0:
        raise ValueError("freshness and gap limits must be positive")
    samples = tuple(samples)
    if len(samples) < 2:
        return TrialResult(False, "insufficient telemetry", None, None, len(samples))

    errors = []
    previous = None
    for sample in samples:
        if not isinstance(sample, StabilizationSample):
            raise TypeError("samples must contain StabilizationSample values")
        if type(sample.timestamp_us) is not int or sample.timestamp_us < started_us:
            return TrialResult(False, "invalid or pre-start timestamp", None, None, len(samples))
        if previous is not None:
            gap = sample.timestamp_us - previous
            if gap <= 0:
                return TrialResult(False, "telemetry timestamps are not strictly increasing", None, None, len(samples))
            if gap > criteria.max_sample_gap_us:
                return TrialResult(False, "telemetry gap exceeded continuity limit", None, None, len(samples))
        previous = sample.timestamp_us
        if sample.source != "Hardware":
            return TrialResult(False, "non-hardware telemetry cannot count as a physical run", None, None, len(samples))
        if sample.fault:
            return TrialResult(False, f"device fault: {sample.fault}", None, None, len(samples))
        if (type(sample.imu_age_us) is not int or sample.imu_age_us < 0 or
                sample.imu_age_us > criteria.max_imu_age_us):
            return TrialResult(False, "IMU feedback stale or invalid", None, None, len(samples))
        if (type(sample.motor_age_us) is not int or sample.motor_age_us < 0 or
                sample.motor_age_us > criteria.max_motor_age_us):
            return TrialResult(False, "motor feedback stale or invalid", None, None, len(samples))
        if not isinstance(sample.wheel_speed_rad_s, (tuple, list)) or len(sample.wheel_speed_rad_s) != 3:
            return TrialResult(False, "three-wheel feedback unavailable", None, None, len(samples))
        try:
            speeds = tuple(float(v) for v in sample.wheel_speed_rad_s)
        except (TypeError, ValueError):
            return TrialResult(False, "wheel feedback invalid", None, None, len(samples))
        if not all(math.isfinite(v) for v in speeds):
            return TrialResult(False, "wheel feedback invalid", None, None, len(samples))
        try:
            measured = _unit_quaternion(sample.quaternion_wxyz)
        except (TypeError, ValueError) as exc:
            return TrialResult(False, f"attitude invalid: {exc}", None, None, len(samples))
        errors.append(_attitude_error_deg(target, measured))

    tolerance = criteria.attitude_tolerance_deg
    hold_us = int(criteria.hold_duration_s * 1_000_000)
    deadline_us = int(criteria.settle_deadline_s * 1_000_000)
    for index, error in enumerate(errors):
        settle_time_us = samples[index].timestamp_us - started_us
        if error > tolerance or settle_time_us > deadline_us:
            continue
        hold_end_us = samples[index].timestamp_us + hold_us
        end_index = index
        while end_index + 1 < len(samples) and samples[end_index + 1].timestamp_us <= hold_end_us:
            end_index += 1
        if samples[end_index].timestamp_us < hold_end_us:
            continue
        hold_errors = errors[index:end_index + 1]
        if max(hold_errors) <= tolerance:
            return TrialResult(True, "settled and held within tolerance", settle_time_us / 1e6,
                               max(hold_errors), len(samples))
    return TrialResult(False, "did not settle and hold within criteria", None,
                       max(errors), len(samples))


class FiveRunCampaign:
    """Count consecutive passing hardware runs; a failed run resets the streak."""

    REQUIRED_PASSES = 5

    def __init__(self):
        self.results: list[TrialResult] = []

    @property
    def consecutive_passes(self):
        count = 0
        for result in reversed(self.results):
            if not result.passed:
                break
            count += 1
        return count

    @property
    def complete(self):
        return self.consecutive_passes >= self.REQUIRED_PASSES

    def record(self, result):
        if not isinstance(result, TrialResult):
            raise TypeError("result must be TrialResult")
        self.results.append(result)
        return self.complete
