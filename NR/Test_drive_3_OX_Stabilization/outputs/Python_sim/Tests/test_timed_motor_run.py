import heapq
import unittest
from types import SimpleNamespace

from Ground_Station.ground_station.features.motors.timed_run import (
    TimedMotorRun,
    battery_sample_safe,
    measured_samples_settled,
)
from Ground_Station.ground_station.ui.features.wheel_rpm_control import (
    feedback_mode_mismatch_detail,
)


class FakeScheduler:
    def __init__(self):
        self.now = 0.0
        self.events = []
        self.order = 0

    def after(self, delay_ms, callback):
        self.order += 1
        heapq.heappush(self.events, (self.now + delay_ms / 1000.0, self.order, callback))

    def advance(self, duration_s):
        deadline = self.now + duration_s
        while self.events and self.events[0][0] <= deadline:
            self.now, _order, callback = heapq.heappop(self.events)
            callback()
        self.now = deadline


class TimedMotorRunTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeScheduler()
        self.commands = []
        self.states = []
        self.safe = "safe"
        self.preflight_ok = True
        self.settled_ok = False
        self.next_seq = 1
        self.runner = TimedMotorRun(
            command=self.command,
            preflight=lambda: self.preflight_ok,
            feedback_safe=lambda: self.safe,
            settled=lambda: self.settled_ok,
            schedule=self.clock.after,
            on_state=lambda state, message: self.states.append((state, message)),
            monotonic=lambda: self.clock.now,
        )

    def command(self, msg_id, data):
        self.commands.append((self.clock.now, msg_id, data))
        seq = self.next_seq
        self.next_seq += 1
        return seq

    def test_mode_abort_detail_includes_bounded_feedback_context(self):
        row = SimpleNamespace(mode=9, rpm=12.34567, fault=0, availability="LIVE",
                              age_s=0.1234, diagnostics_age_s=0.2345)
        detail = feedback_mode_mismatch_detail(row, (0, 10))
        self.assertIn("mode=9", detail)
        self.assertIn("allowed=0,10", detail)
        self.assertIn("RPM=12.346", detail)
        self.assertIn("fault=0", detail)
        self.assertIn("speed_age_s=0.123", detail)
        self.assertIn("diagnostics_age_s=0.234", detail)

    def test_runs_one_wheel_for_requested_duration_then_waits_for_stop(self):
        self.assertTrue(self.runner.begin(2, 300.0, 0.5))
        self.assertEqual(self.commands, [])
        self.clock.advance(3.0)
        self.assertEqual(self.commands[0][1:], (
            "SET_WHEEL_RPM", {"wheel_index": 2, "target_rpm": 300.0}))
        self.clock.advance(0.52)
        self.assertEqual(self.commands[1][1:], ("STOP_WHEELS", {}))
        self.assertEqual(self.runner.state, TimedMotorRun.STOPPING)
        self.assertFalse(self.runner.begin(1, 300.0, 1.0))
        self.settled_ok = True
        self.clock.advance(0.1)
        self.assertEqual(self.runner.state, TimedMotorRun.IDLE)
        self.assertIn("STOP CONFIRMED", self.states[-1][1])

    def test_failed_preflight_and_invalid_duration_do_not_send(self):
        self.preflight_ok = False
        self.assertFalse(self.runner.begin(1, 300.0, 0.5))
        self.preflight_ok = True
        self.assertFalse(self.runner.begin(1, 300.0, 1.5))
        self.assertFalse(self.runner.begin(1, 3000.1, 0.5))
        self.assertEqual(self.commands, [])

    def test_x_ramp_stops_and_confirms_each_step_before_next_countdown(self):
        self.assertTrue(self.runner.begin_x_ramp())
        self.assertIn("X WHEEL VELOCITY RAMP", self.states[-1][1])
        self.clock.advance(3.0)
        self.assertEqual(self.commands[0][1:], (
            "SET_WHEEL_RPM", {"wheel_index": 1, "target_rpm": 600.0}))
        expected_targets = [600.0, 1200.0, 1800.0, 2400.0, 3000.0]
        for index, expected in enumerate(expected_targets):
            set_commands = [(t, data["target_rpm"]) for t, kind, data in self.commands
                            if kind == "SET_WHEEL_RPM"]
            self.assertEqual(set_commands[-1][1], expected)
            self.clock.advance(0.5)
            self.assertEqual(self.commands[-1][1:], ("STOP_WHEELS", {}))
            self.assertEqual(self.runner.state, TimedMotorRun.STOPPING)
            if index < len(expected_targets) - 1:
                # The next RPM target must remain withheld until measured stop.
                self.settled_ok = False
                self.clock.advance(0.5)
                set_commands = [data["target_rpm"] for _t, kind, data in self.commands
                                if kind == "SET_WHEEL_RPM"]
                self.assertEqual(set_commands, expected_targets[:index + 1])
                self.settled_ok = True
                self.clock.advance(0.1)
                self.assertEqual(self.runner.state, TimedMotorRun.COUNTDOWN)
                self.assertIn(f"STOP CONFIRMED after step {index + 1}/5",
                              self.states[-1][1])
                self.assertIn(f"countdown {3}", self.states[-1][1])
                self.clock.advance(3.0)
            else:
                self.settled_ok = True
                self.clock.advance(0.1)
                self.assertEqual(self.runner.state, TimedMotorRun.IDLE)
                self.assertIn("X velocity ramp complete", self.states[-1][1])
        self.assertEqual([data["target_rpm"] for _t, kind, data in self.commands
                          if kind == "SET_WHEEL_RPM"], expected_targets)
        self.assertEqual([kind for _t, kind, _data in self.commands],
                         ["SET_WHEEL_RPM", "STOP_WHEELS"] * 5)

    def test_x_ramp_never_starts_without_selected_x_preflight(self):
        self.preflight_ok = False
        self.assertFalse(self.runner.begin_x_ramp())
        self.assertEqual(self.commands, [])

    def test_x_ramp_inhibits_next_step_if_idle_preflight_is_lost_after_stop(self):
        self.assertTrue(self.runner.begin_x_ramp())
        self.clock.advance(3.5)
        self.assertEqual(self.commands[-1][1], "STOP_WHEELS")
        self.settled_ok = True
        self.preflight_ok = False
        self.clock.advance(0.1)
        self.assertEqual(self.runner.state, TimedMotorRun.FAULT)
        self.assertEqual([kind for _t, kind, _data in self.commands],
                         ["SET_WHEEL_RPM", "STOP_WHEELS"])
        self.assertIn("next X preflight failed", self.states[-1][1])

    def test_cube_rejection_of_x_target_stops_ramp_before_next_step(self):
        self.assertTrue(self.runner.begin_x_ramp())
        self.clock.advance(3.0)
        self.runner.command_rejected("SET_WHEEL_RPM", "NOT_ALLOWED_NOW", "CAN_SEND_BUSY")
        self.assertEqual(self.runner.state, TimedMotorRun.STOPPING)
        self.assertEqual([kind for _t, kind, _data in self.commands],
                         ["SET_WHEEL_RPM", "STOP_WHEELS"])
        self.assertIn("CAN_SEND_BUSY", self.states[-1][1])

    def test_cube_rejection_of_stop_marks_stop_unconfirmed(self):
        self.assertTrue(self.runner.begin(1, 200.0, 0.5))
        self.clock.advance(3.5)
        self.assertEqual(self.runner.state, TimedMotorRun.STOPPING)
        self.runner.command_rejected("STOP_WHEELS", "NOT_ALLOWED_NOW", "CAN_SEND_BUSY")
        self.assertEqual(self.runner.state, TimedMotorRun.FAULT)
        self.assertIn("STOP UNCONFIRMED", self.states[-1][1])

    def test_delayed_target_rejection_after_stop_keeps_measured_stop_check(self):
        self.assertTrue(self.runner.begin(1, 1200.0, 1.0))
        self.clock.advance(3.0)
        self.clock.advance(1.0)
        self.assertEqual(self.runner.state, TimedMotorRun.STOPPING)
        self.runner.command_rejected(
            "SET_WHEEL_RPM", "NOT_ALLOWED_NOW", "MOTOR_OPERATION_BUSY_OR_STOP_NOT_SETTLED")
        self.assertEqual(self.runner.state, TimedMotorRun.STOPPING)
        self.assertIn("STOP is already sent", self.states[-1][1])
        self.settled_ok = True
        self.clock.advance(0.1)
        self.assertEqual(self.runner.state, TimedMotorRun.IDLE)
        self.assertIn("STOP CONFIRMED", self.states[-1][1])

    def test_preflight_loss_during_countdown_cancels_without_actuation(self):
        self.assertTrue(self.runner.begin(3, 300.0, 0.5))
        self.preflight_ok = False
        self.clock.advance(1.0)
        self.assertEqual(self.runner.state, TimedMotorRun.IDLE)
        self.assertEqual(self.commands, [])
        self.assertIn("cancelled", self.states[-1][1])

    def test_heartbeat_cannot_extend_past_timed_deadline(self):
        self.assertTrue(self.runner.begin(2, 300.0, 0.5))
        self.clock.advance(3.0)
        self.clock.now = self.runner.deadline + 0.01
        self.assertTrue(self.runner.stop_if_duration_elapsed())
        self.assertEqual(self.commands[-1][1], "STOP_WHEELS")
        self.assertEqual(self.runner.state, TimedMotorRun.STOPPING)

    def test_stale_feedback_stops_early_and_cannot_start_next_run_until_settled(self):
        self.assertTrue(self.runner.begin(1, 250.0, 2.0))
        self.clock.advance(3.0)
        self.safe = "stale"
        self.clock.advance(0.02)
        self.assertEqual(self.commands[-1][1], "STOP_WHEELS")
        self.assertEqual(self.runner.state, TimedMotorRun.STOPPING)
        self.assertFalse(self.runner.begin(2, 250.0, 0.5))
        self.settled_ok = True
        self.clock.advance(0.1)
        self.assertEqual(self.runner.state, TimedMotorRun.IDLE)

    def test_stop_without_fresh_settled_feedback_faults_and_locks_runner(self):
        self.assertTrue(self.runner.begin(3, -300.0, 1.0))
        self.clock.advance(4.0)
        self.clock.advance(15.1)
        self.assertEqual(self.runner.state, TimedMotorRun.FAULT)
        self.assertFalse(self.runner.begin(1, 100.0, 0.5))
        self.assertIn("STOP UNCONFIRMED", self.states[-2][1])

    def test_explicit_rearm_resets_fault_only_after_caller_confirms_measured_stop(self):
        self.assertTrue(self.runner.begin(3, -300.0, 1.0))
        self.clock.advance(4.0)
        self.clock.advance(15.1)
        self.assertEqual(self.runner.state, TimedMotorRun.FAULT)
        self.assertTrue(self.runner.rearm_after_confirmed_stop())
        self.assertEqual(self.runner.state, TimedMotorRun.IDLE)
        self.assertIsNone(self.runner.wheel)
        self.assertFalse(self.runner.rearm_after_confirmed_stop())

    def test_link_loss_during_countdown_cancels_without_command(self):
        self.assertTrue(self.runner.begin(1, 300.0, 0.5))
        self.runner.link_lost()
        self.clock.advance(4.0)
        self.assertEqual(self.commands, [])
        self.assertEqual(self.runner.state, TimedMotorRun.IDLE)

    def test_link_loss_during_coastdown_marks_stop_unconfirmed(self):
        self.assertTrue(self.runner.begin(1, 300.0, 0.5))
        self.clock.advance(3.52)
        self.assertEqual(self.runner.state, TimedMotorRun.STOPPING)
        self.runner.link_lost()
        self.assertEqual(self.runner.state, TimedMotorRun.FAULT)
        self.assertIn("STOP UNCONFIRMED", self.states[-1][1])


class TimedMotorGateTests(unittest.TestCase):
    def test_settled_requires_three_axes_distinct_low_speed_samples_over_dwell(self):
        series = [[(9.4, 1.0), (9.7, -1.5), (10.0, 0.5)] for _ in range(3)]
        self.assertTrue(measured_samples_settled(series, 10.0))

    def test_settled_rejects_stale_fast_or_single_axis_samples(self):
        good = [[(9.4, 1.0), (9.7, -1.5), (10.0, 0.5)] for _ in range(3)]
        stale = [[(8.0, 0.0)] for _ in range(3)]
        fast = [[(9.4, 0.0), (9.7, 0.0), (10.0, 5.1)] for _ in range(3)]
        partial = good[:2]
        self.assertFalse(measured_samples_settled(stale, 10.0))
        self.assertFalse(measured_samples_settled(fast, 10.0))
        self.assertFalse(measured_samples_settled(partial, 10.0))

    def test_x_settled_ignores_stale_z_history(self):
        x = [(9.4, 1.0), (9.7, -1.5), (10.0, 0.5)]
        stale = [(8.0, 0.0)]
        self.assertTrue(measured_samples_settled(
            [x, x, stale], 10.0, wheel_indices=(0,)))

    def test_stop_confirmation_requires_samples_after_stop_time(self):
        old_idle = [(9.4, 0.1), (9.7, -0.2), (10.0, 0.0)]
        self.assertFalse(measured_samples_settled(
            [old_idle, old_idle, old_idle], 10.0, wheel_indices=(0,), since_s=10.0))
        after_stop = [(10.1, 0.2), (10.4, -0.1), (10.6, 0.4)]
        self.assertTrue(measured_samples_settled(
            [after_stop, old_idle, old_idle], 10.6, wheel_indices=(0,), since_s=10.0))

    def test_settled_collapses_batched_duplicate_host_receive_times(self):
        # Distinct Cube samples can arrive in one USB read and share its host
        # receive timestamp. Count receive batches while checking every value.
        batched = [(9.2, 0.1), (9.4, 0.2), (9.4, -0.3),
                   (9.7, 0.4), (9.7, -0.2), (10.0, 0.1)]
        self.assertTrue(measured_samples_settled(
            [batched, batched, batched], 10.0))
        unsafe_batch = [(9.2, 0.1), (9.4, 0.2), (9.4, 5.2),
                        (9.7, 0.4), (10.0, 0.1)]
        self.assertFalse(measured_samples_settled(
            [unsafe_batch, unsafe_batch, unsafe_batch], 10.0))

    def test_battery_gate_requires_fresh_available_voltage_above_critical(self):
        sample = {"available": True, "critical_shutdown": False,
                  "voltage_V": 22.0, "critical_shutdown_threshold_V": 21.0}
        self.assertTrue(battery_sample_safe(sample, 9.0, 10.0))
        self.assertFalse(battery_sample_safe(sample, 1.0, 10.0))
        low = dict(sample, voltage_V=21.0)
        self.assertFalse(battery_sample_safe(low, 9.0, 10.0))
        unavailable = dict(sample, available=False)
        self.assertFalse(battery_sample_safe(unavailable, 9.0, 10.0))


if __name__ == "__main__":
    unittest.main()
