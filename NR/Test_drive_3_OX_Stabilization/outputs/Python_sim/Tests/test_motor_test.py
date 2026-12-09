import unittest
from types import SimpleNamespace

from Ground_Station.ground_station.features.motor_check.three_motor_check import (MotorTestSequencer, PULSE_SECONDS, TOTAL_SECONDS,
                                       device_supports_motor_check, max_power_for_next_run)


class MotorTestSequencerTests(unittest.TestCase):
    def setUp(self):
        self.test = MotorTestSequencer()

    def test_configure_then_start_requests_only_motor_one(self):
        self.assertEqual(self.test.IDLE, self.test.state)
        self.test.configure(10)
        self.assertEqual(self.test.READY, self.test.state)
        request = self.test.start(10.0)
        self.assertEqual(self.test.RUNNING, self.test.state)
        self.assertEqual(1, request.motor_number)
        self.assertEqual(10.0, request.power_percent)
        self.assertEqual(11.0, request.expires_at_s)

    def test_sequence_has_three_non_overlapping_one_second_windows(self):
        self.test.configure(8)
        self.test.start(5.0)
        self.assertEqual(1, self.test.motor_number)
        self.assertEqual(2, self.test.command_request(6.0).motor_number)
        second = self.test.command_request(6.4)
        self.assertEqual(2, second.motor_number)
        self.assertEqual(7.0, second.expires_at_s)
        third = self.test.command_request(7.0)
        self.assertEqual(3, third.motor_number)
        self.assertEqual(8.0, third.expires_at_s)
        self.assertIsNone(self.test.command_request(8.0))
        self.assertEqual(self.test.COMPLETE, self.test.state)

    def test_late_tick_does_not_extend_total_or_motor_deadlines(self):
        self.test.configure(9.5)
        self.test.start(100.0)
        request = self.test.command_request(102.75)
        self.assertEqual(3, request.motor_number)
        self.assertEqual(103.0, request.expires_at_s)
        self.assertIsNone(self.test.command_request(103.0))
        self.assertEqual(TOTAL_SECONDS, 3 * PULSE_SECONDS)

    def test_stop_cancels_request_and_is_terminal_until_reset(self):
        self.test.configure(1)
        self.test.start(0)
        self.assertEqual(self.test.STOPPED, self.test.stop())
        self.assertIsNone(self.test.command_request(0.1))
        with self.assertRaises(RuntimeError):
            self.test.start(1)
        self.test.reset()
        self.assertEqual(self.test.IDLE, self.test.state)

    def test_invalid_percentage_and_transitions_are_rejected(self):
        for value in (0, -1, 50.1, 100.1, float("nan"), float("inf"), True, "50"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.test.configure(value)
        with self.assertRaises(RuntimeError):
            self.test.start(0)

    def test_clock_regression_faults_and_clears_active_request(self):
        self.test.configure(10)
        self.test.start(10.0)
        self.assertIsNone(self.test.command_request(9.9))
        self.assertEqual(self.test.FAULT, self.test.state)
        self.assertIn("backwards", self.test.reason)

    def test_running_test_cannot_be_reconfigured(self):
        self.test.configure(10)
        self.test.start(2.0)
        with self.assertRaises(RuntimeError):
            self.test.configure(9)

    def test_physical_gate_requires_cube_commands_safe_limit_and_tmtc_link(self):
        caps = SimpleNamespace(device="CUBE", commands=frozenset({"MOTOR_CHECK_START", "MOTOR_CHECK_ABORT"}),
                               limits={"motor_check_power_percent": (1.0, 10.0)})
        self.assertTrue(device_supports_motor_check(caps, True, False))
        self.assertFalse(device_supports_motor_check(caps, True, True))
        self.assertFalse(device_supports_motor_check(caps, False, False))
        self.assertFalse(device_supports_motor_check(SimpleNamespace(**{**vars(caps), "device": "SIMULATOR"}), True))
        unsafe = SimpleNamespace(**{**vars(caps), "limits": {"motor_check_power_percent": (1.0, 51.0)}})
        self.assertFalse(device_supports_motor_check(unsafe, True))

    def test_motor_power_increases_only_after_completion_in_ten_point_steps(self):
        self.assertEqual(max_power_for_next_run(None, 50.0), 10.0)
        self.assertEqual(max_power_for_next_run(10.0, 50.0), 20.0)
        self.assertEqual(max_power_for_next_run(25.0, 30.0), 30.0)
        self.assertEqual(max_power_for_next_run(None, 5.0), 5.0)
        self.assertEqual(max_power_for_next_run(40.0, 50.0), 50.0)
        self.assertEqual(max_power_for_next_run(50.0, 50.0), 50.0)
        self.assertEqual(max_power_for_next_run(None, 100.0), 0.0)


if __name__ == "__main__":
    unittest.main()
