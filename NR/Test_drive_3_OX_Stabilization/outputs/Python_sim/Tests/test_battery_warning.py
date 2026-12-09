import unittest

from Ground_Station.ground_station.features.sensors.battery_monitor import (
    BatteryTelemetryFreshnessGate,
    BatteryWarningPopupGate,
    CriticalBatteryMotionLock,
    critical_battery_blocks_command,
    low_battery_popup_text,
    validate_battery_data,
)


def battery_payload(*, low_warning, voltage=22.8, critical_shutdown=False,
                    timestamp_us=123456):
    return {
        "timestamp_us": timestamp_us,
        "event": 0,
        "available": True,
        "voltage_V": voltage,
        "raw_voltage_V": voltage,
        "adc_pin_mV": 1308.0,
        "low_warning": low_warning,
        "warning_threshold_V": 22.8,
        "critical_shutdown": critical_shutdown,
        "critical_shutdown_threshold_V": 21.0,
        "cell_count": 6,
        "average_cell_voltage_V": voltage / 6,
        "cell_voltage_is_average_estimate": True,
        "warning_debug": {
            "assert_pending": False,
            "assert_elapsed_ms": 0,
            "entry_count": int(low_warning),
            "buzzer": {
                "initialized": True,
                "init_error": 0,
                "request_count": int(low_warning),
                "completed_pulses": 9 if low_warning else 0,
                "pulse_active": False,
                "gpio_readback": 0,
                "output_error_count": 0,
                "last_output_error": 0,
            },
        },
    }


class BatteryWarningTelemetryTest(unittest.TestCase):
    def test_valid_low_battery_packet_and_popup_text(self):
        sample = validate_battery_data(battery_payload(low_warning=True))
        text = low_battery_popup_text(sample)
        self.assertIn("Warning - Low battery", text)
        self.assertIn("22.80 V pack", text)
        self.assertIn("3.80 V average per cell", text)
        self.assertIn("Individual cell voltages are not measured", text)
        self.assertEqual(sample["warning_debug"]["buzzer"]["completed_pulses"], 9)

    def test_critical_shutdown_is_distinct_from_warning(self):
        sample = validate_battery_data(battery_payload(
            low_warning=True, voltage=21.0, critical_shutdown=True))
        self.assertTrue(sample["low_warning"])
        self.assertTrue(sample["critical_shutdown"])
        self.assertEqual(sample["warning_threshold_V"], 22.8)
        self.assertEqual(sample["critical_shutdown_threshold_V"], 21.0)

    def test_rejects_misleading_individual_cell_claim(self):
        packet = battery_payload(low_warning=False)
        packet["cell_voltage_is_average_estimate"] = False
        with self.assertRaises(ValueError):
            validate_battery_data(packet)

    def test_popup_gate_deduplicates_until_recovery(self):
        gate = BatteryWarningPopupGate()
        self.assertFalse(gate.update(False))
        self.assertTrue(gate.update(True))
        self.assertFalse(gate.update(True))
        self.assertFalse(gate.update(True))
        self.assertFalse(gate.update(False))
        self.assertTrue(gate.update(True))

    def test_battery_freshness_gate_accepts_only_fresh_monotonic_samples(self):
        gate = BatteryTelemetryFreshnessGate()
        first = validate_battery_data(battery_payload(
            low_warning=False, timestamp_us=123456))
        self.assertEqual(gate.accept(first, seq=10, envelope_t_ms=124,
                                     received_at=10.0, now=10.01), (True, "fresh"))
        self.assertFalse(gate.accept(first, seq=10, envelope_t_ms=124,
                                     received_at=10.1, now=10.11)[0])
        older = validate_battery_data(battery_payload(
            low_warning=True, timestamp_us=120000))
        self.assertFalse(gate.accept(older, seq=11, envelope_t_ms=125,
                                     received_at=10.2, now=10.21)[0])

    def test_battery_freshness_gate_rejects_stale_receive_and_publish(self):
        gate = BatteryTelemetryFreshnessGate()
        sample = validate_battery_data(battery_payload(
            low_warning=True, timestamp_us=123456))
        self.assertFalse(gate.accept(sample, seq=1, envelope_t_ms=124,
                                     received_at=10.0, now=10.501)[0])
        self.assertFalse(gate.accept(sample, seq=1, envelope_t_ms=700,
                                     received_at=10.0, now=10.01)[0])

    def test_battery_freshness_gate_accepts_device_reboot_epoch(self):
        gate = BatteryTelemetryFreshnessGate()
        before = validate_battery_data(battery_payload(
            low_warning=True, timestamp_us=8_000_000))
        after = validate_battery_data(battery_payload(
            low_warning=False, timestamp_us=250_000))
        self.assertTrue(gate.accept(before, seq=500, envelope_t_ms=8_010,
                                    received_at=10.0, now=10.01)[0])
        self.assertTrue(gate.accept(after, seq=1, envelope_t_ms=260,
                                    received_at=10.1, now=10.11)[0])

    def test_critical_lock_latches_and_only_safe_recovery_releases_it(self):
        lock = CriticalBatteryMotionLock()
        self.assertTrue(lock.locked)  # fail closed until the first battery record
        self.assertFalse(lock.update({"available": False, "voltage_V": None,
                                      "critical_shutdown_threshold_V": 21.0,
                                      "critical_shutdown": False}))
        self.assertTrue(lock.locked)  # invalid telemetry cannot unlock motion
        self.assertTrue(lock.update(validate_battery_data(battery_payload(
            low_warning=True, voltage=21.0, critical_shutdown=True))))
        self.assertTrue(lock.locked)
        self.assertFalse(lock.update(validate_battery_data(battery_payload(
            low_warning=False, voltage=25.2, critical_shutdown=True))))
        self.assertTrue(lock.locked)
        self.assertTrue(lock.update(validate_battery_data(battery_payload(
            low_warning=False, voltage=25.2, critical_shutdown=False))))
        self.assertFalse(lock.locked)

    def test_critical_lock_blocks_motion_but_keeps_stop_and_telemetry(self):
        self.assertTrue(critical_battery_blocks_command("SET_WHEEL_RPM", {}, True))
        self.assertTrue(critical_battery_blocks_command(
            "STABILIZATION_COMMAND", {"intent": "START"}, True))
        self.assertFalse(critical_battery_blocks_command(
            "STABILIZATION_COMMAND", {"intent": "STOP"}, True))
        self.assertFalse(critical_battery_blocks_command("STOP_WHEELS", {}, True))
        self.assertFalse(critical_battery_blocks_command("GET_STATUS", {}, True))
        self.assertFalse(critical_battery_blocks_command("SET_WHEEL_RPM", {}, False))

    def test_warning_above_critical_voltage_does_not_lock_motor_commands(self):
        lock = CriticalBatteryMotionLock()
        sample = validate_battery_data(battery_payload(
            low_warning=True, voltage=22.5, critical_shutdown=False))
        lock.update(sample)
        self.assertTrue(sample["low_warning"])
        self.assertFalse(lock.locked)
        self.assertFalse(critical_battery_blocks_command("SET_WHEEL_RPM", {}, lock.locked))


if __name__ == "__main__":
    unittest.main()
