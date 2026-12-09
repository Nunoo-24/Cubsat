"""Battery telemetry validation and readable voltage presentation."""
import math


BATTERY_EVENTS = {0: "accepted", 1: "not configured", 2: "ADC read error",
                  3: "below range", 4: "above reliable ADC range",
                  5: "implausible voltage", 6: "out-of-order sample"}
LOW_BATTERY_WARNING_V = 22.8
LOW_BATTERY_CRITICAL_V = 21.0
BATTERY_CELL_COUNT = 6
BATTERY_TELEMETRY_MAX_AGE_S = 0.5
MOTION_COMMANDS = frozenset({
    "TURN_BY", "SPIN", "RETURN_TO_ZERO", "POINT_AT", "SEARCH_START",
    "SET_WHEEL_RPM", "MOTOR_CHECK_START", "MOTOR_PULSE_START",
    "SET_CONTROL_GAINS", "SAVE_PID_PRESET", "ACTIVATE_PID_PRESET",
    "STOP", "SEARCH_STOP", "STOP_WHEELS", "MOTOR_CHECK_ABORT",
    "MOTOR_PULSE_ABORT", "STABILIZATION_COMMAND",
})
SAFETY_COMMANDS = frozenset({
    "STOP_WHEELS", "MOTOR_CHECK_ABORT", "MOTOR_PULSE_ABORT", "STOP",
    "SEARCH_STOP", "ABORT",
})


def critical_battery_blocks_command(msg_id, data, locked):
    """Block actuator changes during critical state, while allowing explicit stops."""
    if not locked or msg_id not in MOTION_COMMANDS:
        return False
    if msg_id in SAFETY_COMMANDS:
        return False
    return not (msg_id == "STABILIZATION_COMMAND" and data.get("intent") == "STOP")


class BatteryWarningPopupGate:
    """Allow one Ground Station popup per low-voltage transition."""

    def __init__(self):
        self.active = False

    def update(self, low_warning):
        if low_warning and not self.active:
            self.active = True
            return True
        if not low_warning:
            self.active = False
        return False


class BatteryTelemetryFreshnessGate:
    """Reject delayed, duplicate, or out-of-order battery records.

    Cube sample timestamps and envelope uptime share the device's monotonic
    clock. Host receive timestamps are used only to detect Ground Station event
    queue backlog; they are never compared numerically with Cube timestamps.
    """

    def __init__(self, max_age_s=BATTERY_TELEMETRY_MAX_AGE_S):
        self.max_age_s = float(max_age_s)
        self.last_timestamp_us = None
        self.last_envelope_ms = None
        self.last_seq = None

    def reset(self):
        self.last_timestamp_us = None
        self.last_envelope_ms = None
        self.last_seq = None

    def accept(self, sample, *, seq, envelope_t_ms, received_at, now):
        """Return (accepted, reason), maintaining a per-Cube monotonic cursor."""
        if (type(seq) is not int or type(envelope_t_ms) is not int or
                not math.isfinite(received_at) or not math.isfinite(now)):
            return False, "missing or invalid receive/envelope timestamp"
        receive_age = now - received_at
        publish_age = envelope_t_ms - sample["timestamp_us"] / 1000.0
        if receive_age < 0 or receive_age > self.max_age_s:
            return False, "Ground Station event was stale in the UI queue"
        if publish_age < 0 or publish_age > self.max_age_s * 1000.0:
            return False, "Cube battery sample was stale when published"

        if self.last_timestamp_us is not None:
            reboot = (seq < self.last_seq and envelope_t_ms < self.last_envelope_ms and
                      sample["timestamp_us"] < self.last_timestamp_us)
            if reboot:
                # All three device counters reset together only when a new Cube
                # boot is observed on this live session.
                self.reset()
            elif (seq <= self.last_seq or envelope_t_ms < self.last_envelope_ms or
                  sample["timestamp_us"] <= self.last_timestamp_us):
                return False, "duplicate or out-of-order Cube battery record"

        self.last_seq = seq
        self.last_envelope_ms = envelope_t_ms
        self.last_timestamp_us = sample["timestamp_us"]
        return True, "fresh"


class CriticalBatteryMotionLock:
    """Fail closed until the Cube reports a fresh, valid, safe battery sample."""

    def __init__(self):
        # A new Ground Station process has no battery evidence yet. Keep motion
        # locked through startup/reconnect until a fresh Cube record proves the
        # battery is valid and no critical inhibit is active.
        self.locked = True
        self.has_valid_safe_sample = False
        self.critical_reported = False

    def update(self, sample):
        previous = (self.locked, self.has_valid_safe_sample, self.critical_reported)
        if sample["critical_shutdown"]:
            self.critical_reported = True
            self.has_valid_safe_sample = sample["available"]
            self.locked = True
        elif (sample["available"] and sample["voltage_V"] is not None and
              sample["voltage_V"] > sample["critical_shutdown_threshold_V"]):
            self.critical_reported = False
            self.has_valid_safe_sample = True
            self.locked = False
        else:
            self.has_valid_safe_sample = False
            self.locked = True
        return previous != (self.locked, self.has_valid_safe_sample, self.critical_reported)


def validate_battery_data(data):
    """Validate ADC pin and derived pack voltage without inventing values."""
    keys = {"timestamp_us", "event", "available", "voltage_V", "raw_voltage_V", "adc_pin_mV",
            "low_warning", "warning_threshold_V", "cell_count", "average_cell_voltage_V",
            "cell_voltage_is_average_estimate", "warning_debug", "critical_shutdown",
            "critical_shutdown_threshold_V"}
    if not isinstance(data, dict) or set(data) != keys:
        raise ValueError("invalid BATTERY_DATA fields")
    timestamp, event, available = data["timestamp_us"], data["event"], data["available"]
    if type(timestamp) is not int or not 0 <= timestamp <= 0xFFFFFFFFFFFFFFFF:
        raise ValueError("BATTERY_DATA timestamp_us must be uint64")
    if type(event) is not int or event not in BATTERY_EVENTS:
        raise ValueError("BATTERY_DATA event code is invalid")
    if type(available) is not bool:
        raise ValueError("BATTERY_DATA available must be Boolean")
    values = {}
    for key in ("voltage_V", "raw_voltage_V", "adc_pin_mV", "warning_threshold_V",
                "critical_shutdown_threshold_V",
                "average_cell_voltage_V"):
        value = data[key]
        if value is not None and (type(value) not in (int, float) or not math.isfinite(value)):
            raise ValueError(f"BATTERY_DATA {key} must be finite or null")
        values[key] = None if value is None else float(value)
    if available != (event == 0) or (available != (values["voltage_V"] is not None and
                                                    values["raw_voltage_V"] is not None)):
        raise ValueError("BATTERY_DATA validity fields disagree")
    if type(data["low_warning"]) is not bool:
        raise ValueError("BATTERY_DATA low_warning must be Boolean")
    if type(data["critical_shutdown"]) is not bool:
        raise ValueError("BATTERY_DATA critical_shutdown must be Boolean")
    if data["warning_threshold_V"] != LOW_BATTERY_WARNING_V:
        raise ValueError("BATTERY_DATA warning threshold does not match the configured 6S pack policy")
    if data["critical_shutdown_threshold_V"] != LOW_BATTERY_CRITICAL_V:
        raise ValueError("BATTERY_DATA critical threshold does not match the configured 6S pack policy")
    if type(data["cell_count"]) is not int or data["cell_count"] != BATTERY_CELL_COUNT:
        raise ValueError("BATTERY_DATA cell_count must be 6")
    if data["cell_voltage_is_average_estimate"] is not True:
        raise ValueError("BATTERY_DATA cell voltage must be marked as a pack-average estimate")
    average = values["average_cell_voltage_V"]
    if available != (average is not None):
        raise ValueError("BATTERY_DATA average cell voltage validity disagrees")
    if available and abs(average - values["voltage_V"] / BATTERY_CELL_COUNT) > 0.01:
        raise ValueError("BATTERY_DATA average cell voltage is inconsistent with pack voltage")
    debug = _validate_warning_debug(data["warning_debug"])
    return {"timestamp_us": timestamp, "event": BATTERY_EVENTS[event],
            "available": available, "low_warning": data["low_warning"],
            "critical_shutdown": data["critical_shutdown"],
            "warning_threshold_V": values["warning_threshold_V"],
            "critical_shutdown_threshold_V": values["critical_shutdown_threshold_V"],
            "cell_count": BATTERY_CELL_COUNT,
            "cell_voltage_is_average_estimate": True, "warning_debug": debug, **values}


def _validate_warning_debug(debug):
    """Validate Cube-local trigger and GPIO task diagnostics."""
    if not isinstance(debug, dict) or set(debug) != {
        "assert_pending", "assert_elapsed_ms", "entry_count", "buzzer"
    }:
        raise ValueError("invalid BATTERY_DATA warning_debug fields")
    if type(debug["assert_pending"]) is not bool:
        raise ValueError("warning_debug.assert_pending must be Boolean")
    for key in ("assert_elapsed_ms", "entry_count"):
        if type(debug[key]) is not int or not 0 <= debug[key] <= 0xFFFFFFFF:
            raise ValueError(f"warning_debug.{key} must be uint32")
    buzzer = debug["buzzer"]
    buzzer_keys = {"initialized", "init_error", "request_count", "completed_pulses",
                   "pulse_active", "gpio_readback", "output_error_count", "last_output_error"}
    if not isinstance(buzzer, dict) or set(buzzer) != buzzer_keys:
        raise ValueError("invalid warning_debug.buzzer fields")
    if type(buzzer["initialized"]) is not bool or type(buzzer["pulse_active"]) is not bool:
        raise ValueError("warning_debug buzzer flags must be Boolean")
    for key in ("init_error", "request_count", "completed_pulses", "output_error_count",
                "last_output_error"):
        if type(buzzer[key]) is not int or not 0 <= buzzer[key] <= 0xFFFFFFFF:
            raise ValueError(f"warning_debug.buzzer.{key} must be uint32")
    if type(buzzer["gpio_readback"]) is not int or buzzer["gpio_readback"] not in (-1, 0, 1):
        raise ValueError("warning_debug.buzzer.gpio_readback must be -1, 0 or 1")
    return {"assert_pending": debug["assert_pending"],
            "assert_elapsed_ms": debug["assert_elapsed_ms"],
            "entry_count": debug["entry_count"], "buzzer": dict(buzzer)}


def battery_voltage_label(sample):
    """Display pack voltage only when firmware marked that sample available."""
    if not sample["available"] or sample["voltage_V"] is None:
        return "unavailable"
    return f"{sample['voltage_V']:.3f} V"


def low_battery_popup_text(sample):
    """Format the warning without claiming individual cell measurements."""
    pack = (f"{sample['voltage_V']:.2f} V pack" if sample["available"] else
            f"pack voltage unavailable ({sample['event']})")
    average = (f"{sample['average_cell_voltage_V']:.2f} V average per cell "
               f"({sample['cell_count']}S estimate)" if sample["available"] else
               "per-cell estimate unavailable")
    return ("Warning - Low battery\n\n"
            f"{pack}\n{average}\n"
            f"Cube warning threshold: {sample['warning_threshold_V']:.1f} V pack.\n"
            f"Critical shutdown threshold: {sample['critical_shutdown_threshold_V']:.1f} V pack.\n"
            "Individual cell voltages are not measured by the Cube.")
