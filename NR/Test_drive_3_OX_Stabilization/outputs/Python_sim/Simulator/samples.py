"""Local sample boundary for fixture and explicitly labelled truth-demo data."""
from dataclasses import dataclass
import math

MAX_INTERNAL_TIME_US = (1 << 64) - 1


def _time_us(value, name):
    if type(value) is not int or not 0 <= value <= MAX_INTERNAL_TIME_US:
        raise ValueError(f"{name} must be a uint64 microsecond timestamp")
    return value


@dataclass(frozen=True)
class SimulationSample:
    yaw_rad: float
    body_yaw_rate_rad_s: float
    timestamp_us: int
    epoch: int
    validity: str = "Valid"
    clock_domain: str = "Simulation"
    source: str = "Fixture"


def check_sample(sample, now_us, epoch, max_age_us=250_000,
                  clock_domain="Simulation"):
    """Check Python-local simulation samples; not a native S1 implementation."""
    _time_us(now_us, "now_us")
    _time_us(max_age_us, "max_age_us")
    if sample is None or sample.validity == "Unavailable":
        return "Unavailable"
    numbers = (sample.yaw_rad, sample.body_yaw_rate_rad_s)
    if (sample.validity != "Valid" or
            any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                not math.isfinite(v) for v in numbers) or
            not -math.pi <= sample.yaw_rad < math.pi or
            type(sample.timestamp_us) is not int or
            not 0 <= sample.timestamp_us <= MAX_INTERNAL_TIME_US):
        return "InvalidData"
    if sample.clock_domain != clock_domain or sample.epoch != epoch:
        return "ClockMismatch"
    if sample.timestamp_us > now_us:
        return "FutureTimestamp"
    if now_us - sample.timestamp_us > max_age_us:
        return "Stale"
    return "Usable"
