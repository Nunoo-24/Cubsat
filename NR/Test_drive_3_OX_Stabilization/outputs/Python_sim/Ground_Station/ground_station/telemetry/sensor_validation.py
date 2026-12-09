"""Validation for timestamped raw sensor downlinks shared by cable and TCP."""
from __future__ import annotations

import math
import ipaddress

SENSOR_INIT_STATES = {0: "not configured", 1: "ready", 2: "invalid config",
                      3: "peripheral bus/driver error", 4: "wrong identity/address",
                      5: "register readback mismatch"}
SENSOR_READ_STATES = {0: "no sample yet", 1: "sample received", 2: "waiting for fresh sample",
                      3: "bus/driver read error", 4: "invalid or out of range"}
MPU_INIT_STAGES = {0: "not started", 1: "reset write", 2: "WHO_AM_I read",
                   3: "WHO_AM_I mismatch", 4: "configuration write",
                   5: "configuration readback", 6: "extra configuration write",
                   7: "extra configuration readback", 8: "ready"}
I2C_PROBE_STATES = {0: "ACK", 1: "NACK", 2: "timeout", 3: "I²C error", 255: "not probed"}
MCP_SPI_STATES = {0: "not probed", 1: "register reads completed", 2: "SPI initialization failed",
                  3: "SPI register read failed"}
MCP_RAM_TEST_STATES = {
    0: "not run", 1: "pass", 2: "initial read failed", 3: "test write failed",
    4: "test read failed", 5: "test readback mismatch", 6: "restore write failed",
    7: "restore read failed", 8: "restore readback mismatch",
}


# Compatibility exports: feature-specific validation lives with each monitor.
from ..features.sensors.imu_monitor import validate_imu_data
from ..features.sensors.magnetometer_monitor import validate_mag_data, nearest_magnetometer_field
from ..features.sensors.battery_monitor import BATTERY_EVENTS, validate_battery_data


def validate_sensor_status(data):
    """Validate firmware-side initialization/read health for the IMU and magnetometer."""
    keys = {"imu", "magnetometer", "battery", "imu_init_stage", "mpu_probe_68", "mpu_probe_69",
            "mcp_spi"}
    has_observation_timing = isinstance(data, dict) and "observation_timing" in data
    if not isinstance(data, dict) or set(data) != (keys | {"observation_timing"} if has_observation_timing else keys):
        raise ValueError("invalid SENSOR_STATUS fields")
    normalized = {}
    for name in ("imu", "magnetometer", "battery"):
        channel = data[name]
        if not isinstance(channel, dict) or set(channel) != {
                "init", "last_read", "samples", "not_ready", "bus_errors", "invalid"}:
            raise ValueError(f"invalid SENSOR_STATUS {name} fields")
        if type(channel["init"]) is not int or channel["init"] not in SENSOR_INIT_STATES:
            raise ValueError(f"invalid SENSOR_STATUS {name} init code")
        if type(channel["last_read"]) is not int or channel["last_read"] not in SENSOR_READ_STATES:
            raise ValueError(f"invalid SENSOR_STATUS {name} read code")
        values = {key: channel[key] for key in ("samples", "not_ready", "bus_errors", "invalid")}
        if any(type(value) is not int or not 0 <= value <= 0xFFFFFFFF for value in values.values()):
            raise ValueError(f"invalid SENSOR_STATUS {name} counters")
        normalized[name] = {"init": SENSOR_INIT_STATES[channel["init"]],
                            "last_read": SENSOR_READ_STATES[channel["last_read"]], **values}
    stage = data["imu_init_stage"]
    if type(stage) is not int or stage not in MPU_INIT_STAGES:
        raise ValueError("invalid SENSOR_STATUS IMU init stage")
    normalized["imu_init_stage"] = MPU_INIT_STAGES[stage]
    for key in ("mpu_probe_68", "mpu_probe_69"):
        probe = data[key]
        if not isinstance(probe, dict) or set(probe) != {"i2c_status", "who_am_i"}:
            raise ValueError(f"invalid SENSOR_STATUS {key} fields")
        status, who = probe["i2c_status"], probe["who_am_i"]
        if type(status) is not int or status not in I2C_PROBE_STATES:
            raise ValueError(f"invalid SENSOR_STATUS {key} I²C status")
        if type(who) is not int or not 0 <= who <= 255:
            raise ValueError(f"invalid SENSOR_STATUS {key} identity")
        normalized[key] = {"i2c_status": I2C_PROBE_STATES[status],
                           "who_am_i": "not available" if who == 255 else f"0x{who:02X}"}
    probe = data["mcp_spi"]
    base_probe_keys = {"status", "devid", "oscillator", "controller"}
    extended_probe_keys = base_probe_keys | {"ram_test_status", "ram_test_readback"}
    mode_probe_keys = extended_probe_keys | {"mode"}
    restore_probe_keys = mode_probe_keys | {"ram_restore_readback"}
    if not isinstance(probe, dict) or set(probe) not in (
            base_probe_keys, extended_probe_keys, mode_probe_keys, restore_probe_keys):
        raise ValueError("invalid SENSOR_STATUS mcp_spi fields")
    status, devid, oscillator, controller = (probe[k] for k in ("status", "devid", "oscillator", "controller"))
    if type(status) is not int or status not in MCP_SPI_STATES:
        raise ValueError("invalid SENSOR_STATUS MCP SPI status")
    if type(devid) is not int or not 0 <= devid <= 255:
        raise ValueError("invalid SENSOR_STATUS MCP DEVID")
    if any(type(value) is not int or not 0 <= value <= 0xFFFFFFFF for value in (oscillator, controller)):
        raise ValueError("invalid SENSOR_STATUS MCP registers")
    ram_test_status = probe.get("ram_test_status", 0)
    ram_test_readback = probe.get("ram_test_readback", 0)
    ram_restore_readback = probe.get("ram_restore_readback", 0)
    mode = probe.get("mode", 255)
    if type(ram_test_status) is not int or ram_test_status not in MCP_RAM_TEST_STATES:
        raise ValueError("invalid SENSOR_STATUS MCP RAM test status")
    if type(ram_test_readback) is not int or not 0 <= ram_test_readback <= 0xFFFFFFFF:
        raise ValueError("invalid SENSOR_STATUS MCP RAM test readback")
    if type(ram_restore_readback) is not int or not 0 <= ram_restore_readback <= 0xFFFFFFFF:
        raise ValueError("invalid SENSOR_STATUS MCP RAM restore readback")
    if type(mode) is not int or mode not in (0, 3, 255):
        raise ValueError("invalid SENSOR_STATUS MCP SPI mode")
    normalized["mcp_spi"] = {"status": MCP_SPI_STATES[status],
                             "devid": None if devid == 255 else f"0x{devid:02X}",
                             "oscillator": oscillator, "controller": controller,
                             "mode": None if mode == 255 else mode,
                             "ram_test_status": MCP_RAM_TEST_STATES[ram_test_status],
                             "ram_test_readback": ram_test_readback,
                             "ram_restore_readback": ram_restore_readback}
    if has_observation_timing:
        timing = data["observation_timing"]
        timing_keys = {"period_us", "starts", "skipped", "max_lateness_us", "max_duration_us",
                       "overruns", "clock_fault", "imu_read", "magnetometer_read"}
        if not isinstance(timing, dict) or set(timing) != timing_keys:
            raise ValueError("invalid SENSOR_STATUS observation_timing fields")
        timing_values = ("period_us", "starts", "skipped", "max_lateness_us", "max_duration_us", "overruns")
        limits = {"period_us": 0xFFFFFFFF, **{key: 0xFFFFFFFFFFFFFFFF for key in timing_values[1:]}}
        for key in timing_values:
            value = timing[key]
            if type(value) is not int or not 0 <= value <= limits[key]:
                raise ValueError(f"invalid SENSOR_STATUS observation_timing.{key}")
        if type(timing["clock_fault"]) is not bool:
            raise ValueError("invalid SENSOR_STATUS observation_timing.clock_fault")
        normalized_timing = {key: timing[key] for key in timing_values}
        normalized_timing["clock_fault"] = timing["clock_fault"]
        for key in ("imu_read", "magnetometer_read"):
            read = timing[key]
            if not isinstance(read, dict) or set(read) != {"calls", "total_us", "max_us"}:
                raise ValueError(f"invalid SENSOR_STATUS observation_timing.{key}")
            if any(type(read[field]) is not int or not 0 <= read[field] <= 0xFFFFFFFFFFFFFFFF
                   for field in ("calls", "total_us", "max_us")):
                raise ValueError(f"invalid SENSOR_STATUS observation_timing.{key} counters")
            if read["max_us"] > read["total_us"] or (read["calls"] == 0 and read["total_us"] != 0):
                raise ValueError(f"inconsistent SENSOR_STATUS observation_timing.{key} durations")
            normalized_timing[key] = dict(read)
        normalized["observation_timing"] = normalized_timing
    return normalized


def sensor_read_summary(channel):
    """Describe the last poll without hiding a stream that has prior samples."""
    status = channel["last_read"]
    if status == "waiting for fresh sample":
        if channel["samples"]:
            return f"No new sample on latest poll; stream active ({channel['samples']:,} samples)"
        return "Waiting for first sample"
    return status


WIFI_LINK_STATES = {0: "unavailable", 1: "connecting / disconnected",
                    2: "associated; no IPv4", 3: "connected"}


def validate_link_status(data):
    """Validate credential-free Wi-Fi association telemetry."""
    if not isinstance(data, dict) or set(data) != {
            "state", "rssi_dbm", "ipv4", "disconnect_reason", "startup_error", "startup_attempted"}:
        raise ValueError("invalid LINK_STATUS fields")
    state, rssi, ipv4, reason = (data["state"], data["rssi_dbm"], data["ipv4"],
                                 data["disconnect_reason"])
    startup_error = data["startup_error"]
    startup_attempted = data["startup_attempted"]
    if type(startup_attempted) is not bool:
        raise ValueError("invalid LINK_STATUS startup-attempt flag")
    if type(state) is not int or state not in WIFI_LINK_STATES:
        raise ValueError("invalid LINK_STATUS state")
    if rssi is not None and (type(rssi) is not int or not -127 <= rssi <= 0):
        raise ValueError("invalid LINK_STATUS RSSI")
    if ipv4 is not None:
        if not isinstance(ipv4, str):
            raise ValueError("invalid LINK_STATUS IPv4 address")
        try:
            ipv4 = str(ipaddress.IPv4Address(ipv4))
        except ipaddress.AddressValueError as error:
            raise ValueError("invalid LINK_STATUS IPv4 address") from error
    if (state == 3) != (ipv4 is not None):
        raise ValueError("LINK_STATUS state and IPv4 address disagree")
    if state < 2 and rssi is not None:
        raise ValueError("LINK_STATUS disconnected state cannot have RSSI")
    if reason is not None and (type(reason) is not int or not 1 <= reason <= 65535):
        raise ValueError("invalid LINK_STATUS disconnect reason")
    if startup_error is not None and (type(startup_error) is not int or not 1 <= startup_error <= 15):
        raise ValueError("invalid LINK_STATUS startup error")
    return {"state": WIFI_LINK_STATES[state], "rssi_dbm": rssi, "ipv4": ipv4,
            "disconnect_reason": reason, "startup_error": startup_error,
            "startup_attempted": startup_attempted}


def validate_motor_diagnostics(data):
    """Validate per-wheel Moteus diagnostics without turning absent values into zero."""
    keys = {"timestamp_us", "wheel_indices", "mode", "fault", "valid_fields",
            "output_torque_nm", "measured_q_current_a", "input_voltage_v",
            "board_temperature_c", "motor_temperature_c"}
    firmware_version_key = {"firmware_version"}
    per_controller = {"sample_timestamp_us", "controller_valid"}
    poll_stats_key = {"poll_stats"}
    allowed = (keys, keys | per_controller, keys | poll_stats_key,
               keys | per_controller | poll_stats_key)
    if not isinstance(data, dict) or not any(set(data) in (shape, shape | firmware_version_key)
                                              for shape in allowed):
        raise ValueError("invalid MOTOR_DIAGNOSTICS fields")
    timestamp = data["timestamp_us"]
    if type(timestamp) is not int or not 0 <= timestamp <= 0xFFFFFFFFFFFFFFFF:
        raise ValueError("MOTOR_DIAGNOSTICS timestamp_us must be uint64")
    if "sample_timestamp_us" not in data:
        # Older firmware emitted this message only after receiving a complete
        # three-controller snapshot. Preserve that aggregate interpretation.
        data = dict(data, sample_timestamp_us=[timestamp] * 3,
                    controller_valid=[True] * 3)
    firmware_versions = data.get("firmware_version", [None, None, None])
    if (not isinstance(firmware_versions, list) or len(firmware_versions) != 3 or
            any(value is not None and
                (type(value) is not int or not 0 <= value <= 0xFFFFFFFF)
                for value in firmware_versions)):
        raise ValueError("MOTOR_DIAGNOSTICS firmware_version must contain three uint32 values or nulls")
    if (type(data["wheel_indices"]) is not list or data["wheel_indices"] != [1, 2, 3] or
            any(type(value) is not int for value in data["wheel_indices"])):
        raise ValueError("MOTOR_DIAGNOSTICS wheel indices must be [1, 2, 3]")
    for key in ("mode", "fault", "valid_fields", "sample_timestamp_us", "controller_valid"):
        values = data[key]
        if not isinstance(values, list) or len(values) != 3:
            raise ValueError(f"MOTOR_DIAGNOSTICS {key} must contain three values")
        if key == "controller_valid":
            if any(type(value) is not bool for value in values):
                raise ValueError("MOTOR_DIAGNOSTICS controller_valid must contain booleans")
        elif key == "sample_timestamp_us":
            if any(value is not None and (type(value) is not int or not 0 <= value <= timestamp)
                   for value in values):
                raise ValueError("MOTOR_DIAGNOSTICS sample timestamp is invalid")
        elif key in ("mode", "fault"):
            for index, value in enumerate(values):
                if data["controller_valid"][index]:
                    if type(value) is not int or not 0 <= value <= 127:
                        raise ValueError(f"MOTOR_DIAGNOSTICS {key} contains an invalid value")
                elif value is not None:
                    raise ValueError(f"unavailable MOTOR_DIAGNOSTICS {key} must be null")
        elif any(type(value) is not int or not 0 <= value <= 31 for value in values):
            raise ValueError(f"MOTOR_DIAGNOSTICS {key} contains an invalid value")
    for index, valid in enumerate(data["controller_valid"]):
        if valid != (data["sample_timestamp_us"][index] is not None):
            raise ValueError("MOTOR_DIAGNOSTICS controller validity/timestamp mismatch")
        if not valid and (data["mode"][index] is not None or data["fault"][index] is not None or
                          data["valid_fields"][index] != 0 or firmware_versions[index] is not None):
            raise ValueError("unavailable controller fields must be null/empty")
        if valid and (type(data["mode"][index]) is not int or type(data["fault"][index]) is not int):
            raise ValueError("valid controller mode/fault must be integers")
    metric_masks = {
        "output_torque_nm": 1,
        "measured_q_current_a": 2,
        "input_voltage_v": 4,
        "board_temperature_c": 8,
        "motor_temperature_c": 16,
    }
    normalized = {"timestamp_us": timestamp, "wheel_indices": (1, 2, 3),
                  "mode": tuple(data["mode"]), "fault": tuple(data["fault"]),
                  "valid_fields": tuple(data["valid_fields"]),
                  "sample_timestamp_us": tuple(data["sample_timestamp_us"]),
                  "controller_valid": tuple(data["controller_valid"])}
    normalized["firmware_version"] = tuple(firmware_versions)
    if "poll_stats" in data:
        stat_keys = {
            "wheel_queries_sent", "wheel_replies_accepted", "wheel_reply_timeouts",
            "wheel_reply_errors", "bus_receive_errors", "bus_rx_overflows",
            "bus_drained_frames", "bus_unmatched_frames",
        }
        stats = data["poll_stats"]
        if not isinstance(stats, dict) or set(stats) != stat_keys:
            raise ValueError("invalid MOTOR_DIAGNOSTICS poll_stats fields")
        normalized_stats = {}
        for key, values in stats.items():
            if (not isinstance(values, list) or len(values) != 3 or
                    any(type(value) is not int or not 0 <= value <= 0xFFFFFFFF
                        for value in values)):
                raise ValueError(f"MOTOR_DIAGNOSTICS poll_stats.{key} must contain three uint32 values")
            normalized_stats[key] = tuple(values)
        normalized["poll_stats"] = normalized_stats
    for key, mask in metric_masks.items():
        values = data[key]
        if not isinstance(values, list) or len(values) != 3:
            raise ValueError(f"MOTOR_DIAGNOSTICS {key} must contain three values")
        row = []
        for index, value in enumerate(values):
            valid = bool(data["valid_fields"][index] & mask)
            if valid:
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError(f"MOTOR_DIAGNOSTICS {key}[{index}] must be finite when marked valid")
                row.append(float(value))
            else:
                if value is not None:
                    raise ValueError(f"MOTOR_DIAGNOSTICS {key}[{index}] must be null when unavailable")
                row.append(None)
        normalized[key] = tuple(row)
    return normalized


def validate_motor_poll_timing(data):
    """Validate cumulative, poller-observed reply timing for each wheel."""
    keys = {"timestamp_us", "wheel_indices", "latency_basis", "poll_stats"}
    if not isinstance(data, dict) or set(data) != keys:
        raise ValueError("invalid MOTOR_POLL_TIMING fields")
    timestamp = data["timestamp_us"]
    if type(timestamp) is not int or not 0 <= timestamp <= 0xFFFFFFFFFFFFFFFF:
        raise ValueError("MOTOR_POLL_TIMING timestamp_us must be uint64")
    if data["wheel_indices"] != [1, 2, 3]:
        raise ValueError("MOTOR_POLL_TIMING wheel indices must be [1, 2, 3]")
    if data["latency_basis"] != "poller_observed_query_to_read":
        raise ValueError("unsupported MOTOR_POLL_TIMING latency basis")
    stat_keys = {
        "wheel_queries_sent", "wheel_replies_accepted", "wheel_reply_timeouts",
        "wheel_reply_errors", "wheel_reply_latency_count", "wheel_reply_latency_sum_us",
        "wheel_reply_latency_min_us", "wheel_reply_latency_max_us",
        "wheel_reply_latency_last_us", "bus_receive_errors", "bus_rx_overflows",
        "bus_drained_frames", "bus_unmatched_frames",
    }
    stats = data["poll_stats"]
    if not isinstance(stats, dict) or set(stats) != stat_keys:
        raise ValueError("invalid MOTOR_POLL_TIMING poll_stats fields")
    normalized_stats = {}
    for key, values in stats.items():
        maximum = 0xFFFFFFFFFFFFFFFF if key.endswith("_us") else 0xFFFFFFFF
        if (not isinstance(values, list) or len(values) != 3 or
                any(type(value) is not int or not 0 <= value <= maximum for value in values)):
            raise ValueError(f"MOTOR_POLL_TIMING poll_stats.{key} must contain three unsigned integers")
        normalized_stats[key] = tuple(values)
    for index in range(3):
        count = normalized_stats["wheel_reply_latency_count"][index]
        latency_sum = normalized_stats["wheel_reply_latency_sum_us"][index]
        latency_min = normalized_stats["wheel_reply_latency_min_us"][index]
        latency_max = normalized_stats["wheel_reply_latency_max_us"][index]
        if count == 0:
            if any((latency_sum, latency_min, latency_max,
                    normalized_stats["wheel_reply_latency_last_us"][index])):
                raise ValueError("MOTOR_POLL_TIMING latency values must be zero before first sample")
        elif latency_min > latency_max or latency_max > latency_sum:
            raise ValueError("MOTOR_POLL_TIMING latency range/sum is inconsistent")
    return {"timestamp_us": timestamp, "wheel_indices": (1, 2, 3),
            "latency_basis": data["latency_basis"], "poll_stats": normalized_stats}
