"""Magnetometer sample validation and timestamp pairing for IMU plots."""
from ...telemetry.sample_validation import validate_vector_sample


def validate_mag_data(data):
    """Normalize a sensor-axis magnetic field sample in tesla."""
    return validate_vector_sample(data, ("timestamp_us", "field_T"), "MAG_DATA")


def nearest_magnetometer_field(timestamp_us, samples, *, max_skew_us=100_000):
    """Pair an IMU time with a MAG field within a bounded timestamp skew."""
    if type(timestamp_us) is not int or max_skew_us < 0:
        raise ValueError("invalid sensor pairing timestamp or bound")
    nearest = None
    nearest_skew = max_skew_us + 1
    for _received_at, field, mag_timestamp_us in reversed(samples):
        skew = abs(timestamp_us - mag_timestamp_us)
        if skew < nearest_skew:
            nearest, nearest_skew = field, skew
        if mag_timestamp_us < timestamp_us and timestamp_us - mag_timestamp_us > max_skew_us:
            break
    return nearest if nearest_skew <= max_skew_us else None


def magnetometer_plot_series(sample):
    """Return magnetic field X/Y/Z values in tesla for the monitor plot."""
    return tuple(sample["field_T"])
