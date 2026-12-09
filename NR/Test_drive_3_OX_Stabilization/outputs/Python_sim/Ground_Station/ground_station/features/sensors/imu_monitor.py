"""IMU sample validation and monitor-specific presentation values."""
from ...telemetry.sample_validation import validate_vector_sample


def validate_imu_data(data):
    """Normalize sensor-axis gyro (rad/s) and specific force (m/s²)."""
    return validate_vector_sample(
        data, ("timestamp_us", "gyro_rad_s", "specific_force_m_s2"), "IMU_DATA")


def imu_plot_series(sample):
    """Return the six plotted axes in stable gyro-then-accelerometer order."""
    return (*sample["gyro_rad_s"], *sample["specific_force_m_s2"])
