import unittest
from unittest.mock import patch
from types import SimpleNamespace

from Ground_Station.ground_station.ui.features.wheel_rpm_control import (
    STOPPED_Q_CURRENT_TOLERANCE_A,
    WheelRpmControlPanel,
    wheel_command_available,
)


class Station:
    def __init__(self):
        self.pending_kind = {}
        self.battery_motion_locked = False
        self.sent = []
        self.next_seq = 1

    def command(self, msg_id, payload, quiet=False, timed_motor_run=False,
                manual_motor_control=False):
        self.sent.append((msg_id, payload, quiet, timed_motor_run, manual_motor_control))
        seq = self.next_seq
        self.next_seq += 1
        self.pending_kind[seq] = msg_id
        return seq


class Model:
    target = [1200.0, None, 0.0]


def panel_fixture():
    panel = object.__new__(WheelRpmControlPanel)
    panel.station = Station()
    panel.capable = lambda: True
    panel._last_send_at = [10.0, 10.0, 10.0]
    panel._manual_wheel = None
    panel._manual_rearm_pending = False
    panel._pending_stop_seq = None
    panel._timed_refresh_hold = True
    panel.abort_reasons = []
    panel.timed_run = SimpleNamespace(
        state="running", deadline=None,
        stop_if_duration_elapsed=lambda: False,
        abort=lambda reason: panel.abort_reasons.append(reason))
    return panel


class WheelRpmHeartbeatTests(unittest.TestCase):
    def test_axis_controls_require_device_capability(self):
        caps = SimpleNamespace(wheel_indices=(1,))
        self.assertTrue(wheel_command_available(caps, 1))
        self.assertFalse(wheel_command_available(caps, 2))
        self.assertFalse(wheel_command_available(caps, 3))
        self.assertFalse(wheel_command_available(SimpleNamespace(), 1))

    def test_timed_command_cannot_target_an_unadvertised_axis(self):
        station = SimpleNamespace(
            caps=SimpleNamespace(wheel_indices=(1,)), battery_motion_locked=False,
            command=unittest.mock.Mock(return_value=4),
            _log=unittest.mock.Mock(), motor_rpm_pending={})
        panel = object.__new__(WheelRpmControlPanel)
        panel.station = station
        panel.capable = lambda: True
        panel._last_send_at = [0.0, 0.0, 0.0]
        self.assertIsNone(panel._timed_command(
            "SET_WHEEL_RPM", {"wheel_index": 2, "target_rpm": 1200.0}))
        station.command.assert_not_called()

    def test_refresh_interval_has_margin_below_100ms_controller_watchdog(self):
        panel = panel_fixture()
        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.049):
            panel._refresh_targets(Model())
        self.assertEqual(panel.station.sent, [])
        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.05):
            panel._refresh_targets(Model())
        self.assertEqual(len(panel.station.sent), 1)

    def test_refreshes_only_active_accepted_target(self):
        panel = panel_fixture()
        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.11):
            panel._refresh_targets(Model())
        self.assertEqual(panel.station.sent, [(
            "SET_WHEEL_RPM", {"wheel_index": 1, "target_rpm": 1200.0}, True, True, False)])
        self.assertAlmostEqual(panel._last_send_at[0], 10.11)

    def test_refreshes_same_target_while_previous_ack_is_pending(self):
        panel = panel_fixture()
        panel.station.pending_kind[45] = "SET_WHEEL_RPM"
        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.11):
            panel._refresh_targets(Model())
        self.assertEqual(len(panel.station.sent), 1)
        self.assertEqual(sum(kind == "SET_WHEEL_RPM" for kind in panel.station.pending_kind.values()), 2)

    def test_pending_set_acknowledgements_are_bounded(self):
        panel = panel_fixture()
        panel.station.pending_kind.update({
            seq: "SET_WHEEL_RPM" for seq in (45, 46, 47, 48)})
        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.11):
            panel._refresh_targets(Model())
        self.assertEqual(panel.station.sent, [])
        self.assertEqual(panel.abort_reasons, [])

    def test_stalled_full_ack_backlog_requests_stop_before_cube_lease(self):
        panel = panel_fixture()
        panel.station.pending_kind.update({
            seq: "SET_WHEEL_RPM" for seq in (45, 46, 47, 48)})
        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.151):
            panel._refresh_targets(Model())
        self.assertEqual(panel.station.sent, [])
        self.assertEqual(len(panel.abort_reasons), 1)
        self.assertIn("sending STOP", panel.abort_reasons[0])

    def test_does_not_refresh_while_stop_ack_is_pending(self):
        panel = panel_fixture()
        panel._pending_stop_seq = 12
        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.11):
            panel._refresh_targets(Model())
        self.assertEqual(panel.station.sent, [])

    def test_rejection_of_any_inflight_target_aborts_running_test(self):
        panel = panel_fixture()
        panel.on_ack(45, "SET_WHEEL_RPM", False)
        self.assertEqual(len(panel.abort_reasons), 1)

    def test_idle_preflight_and_stop_confirmation_require_low_q_current(self):
        row = SimpleNamespace(availability="LIVE", diagnostics_age_s=0.1,
                              mode=0, fault=0, rpm=0.0, current_a=-1.25)
        x_history = [(9.4, 0.0), (9.7, 0.2), (10.0, -0.1)]
        telemetry = SimpleNamespace(max_fresh_age_s=0.5,
                                    diagnostic_sample_received=[10.0, None, None],
                                    rows=lambda _now: (row, None, None))
        panel = object.__new__(WheelRpmControlPanel)
        plot_model = SimpleNamespace(measured_history=[x_history, [], []],
                                     last_measured_rx=[10.0, None, None])
        panel.station = SimpleNamespace(motor_telemetry=telemetry,
                                        motor_rpm_plot_model=plot_model)
        panel.timed_run = SimpleNamespace(wheel=1, stop_sent_at=9.3)
        panel._battery_safe_fresh = lambda _now: True

        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.0):
            self.assertFalse(panel._preflight_wheel_ready(1))
            self.assertIn("measured Q current", panel._preflight_error)
            self.assertFalse(panel._stopped_and_settled())
            row.current_a = -STOPPED_Q_CURRENT_TOLERANCE_A
            self.assertTrue(panel._preflight_wheel_ready(1))
            self.assertTrue(panel._stopped_and_settled())

    def test_manual_target_requires_rearm_and_uses_dedicated_manual_path(self):
        panel = object.__new__(WheelRpmControlPanel)
        station = Station()
        station.caps = SimpleNamespace(limits={"wheel_rpm": (-3000.0, 3000.0)})
        station.motor_rpm_pending = {}
        station._log = lambda *_args: None
        panel.station = station
        panel.capable = lambda: True
        panel.timed_run = SimpleNamespace(state="idle")
        panel._manual_rearm_required = True
        panel._manual_rearm_pending = False
        panel._manual_wheel = None
        panel._manual_target_rpm = None
        panel._manual_start_acknowledged = False
        panel._manual_last_send_at = [0.0, 0.0, 0.0]
        panel.refresh_capabilities = lambda: None
        panel._manual_idle_preflight = lambda: True
        panel._set_manual_status = lambda *_args: None
        entry = SimpleNamespace(get=lambda: "1200")

        panel._set(1, entry)
        self.assertEqual(station.sent, [])
        panel._manual_rearm_required = False
        panel._set(1, entry)
        self.assertEqual(station.sent[0], (
            "SET_WHEEL_RPM", {"wheel_index": 1, "target_rpm": 1200.0}, True, False, True))
        self.assertEqual(panel._manual_wheel, 1)
        self.assertEqual(panel._manual_target_rpm, 1200.0)

    def test_manual_target_change_is_limited_to_active_wheel(self):
        panel = object.__new__(WheelRpmControlPanel)
        station = Station()
        station.caps = SimpleNamespace(limits={"wheel_rpm": (-3000.0, 3000.0)})
        station.motor_rpm_pending = {}
        station._log = lambda *_args: None
        panel.station = station
        panel.capable = lambda: True
        panel.timed_run = SimpleNamespace(state="idle")
        panel._manual_rearm_required = False
        panel._manual_rearm_pending = False
        panel._manual_wheel = 1
        panel._manual_target_rpm = 600.0
        panel._manual_start_acknowledged = True
        panel._manual_last_send_at = [0.0, 0.0, 0.0]
        panel._manual_feedback_safe = lambda: "safe"
        panel._set_manual_status = lambda *_args: None
        panel.refresh_capabilities = lambda: None

        panel._set(2, SimpleNamespace(get=lambda: "1200"))
        self.assertEqual(station.sent, [])
        panel._set(1, SimpleNamespace(get=lambda: "-1200"))
        self.assertEqual(station.sent[0][0:2], (
            "SET_WHEEL_RPM", {"wheel_index": 1, "target_rpm": -1200.0}))

    def test_manual_stop_sends_only_stop_all_and_requires_rearm(self):
        panel = object.__new__(WheelRpmControlPanel)
        station = Station()
        station.connected = True
        station.read_only = False
        station.caps = SimpleNamespace(
            device="CUBE", commands={"SET_WHEEL_RPM", "STOP_WHEELS"},
            limits={"wheel_rpm": (-3000.0, 3000.0)})
        station._is_legacy_diagnostics = lambda: False
        panel.station = station
        panel.capable = lambda: True
        panel._manual_rearm_pending = False
        panel._manual_rearm_required = False
        panel._manual_stop_retry_attempts = 0
        panel._manual_stop_retry_armed = False
        panel._manual_stop_ack = False
        panel._manual_stop_seq = None
        panel._manual_wheel = 1
        panel._manual_target_rpm = 1200.0
        panel._set_manual_status = lambda *_args: None
        panel.refresh_capabilities = lambda: None

        panel._stop_selected(1)
        self.assertEqual(station.sent[0][0:2], ("STOP_WHEELS", {}))
        self.assertTrue(panel._manual_rearm_pending)
        self.assertTrue(panel._manual_rearm_required)
        self.assertIsNone(panel._manual_target_rpm)

    def test_manual_zero_target_is_a_velocity_reference(self):
        panel = object.__new__(WheelRpmControlPanel)
        station = Station()
        station.connected = True
        station.read_only = False
        station.caps = SimpleNamespace(
            device="CUBE", commands={"SET_WHEEL_RPM", "STOP_WHEELS"},
            limits={"wheel_rpm": (-3000.0, 3000.0)})
        station._is_legacy_diagnostics = lambda: False
        panel.station = station
        panel.capable = lambda: True
        panel.timed_run = SimpleNamespace(state="idle", busy=False)
        panel._manual_rearm_pending = False
        panel._manual_rearm_required = False
        panel._manual_stop_retry_attempts = 0
        panel._manual_stop_retry_armed = False
        panel._manual_stop_ack = False
        panel._manual_stop_seq = None
        panel._manual_wheel = 1
        panel._manual_target_rpm = 1200.0
        panel._manual_last_send_at = [0.0, 0.0, 0.0]
        panel._manual_feedback_safe = lambda: "safe"
        panel._set_manual_status = lambda *_args: None
        panel.refresh_capabilities = lambda: None
        station.motor_rpm_pending = {}

        panel._set(1, SimpleNamespace(get=lambda: "0"))

        self.assertEqual(station.sent[0][0:2], (
            "SET_WHEEL_RPM", {"wheel_index": 1, "target_rpm": 0.0}))
        self.assertFalse(any(kind == "STOP_WHEELS" for kind, *_ in station.sent))
        self.assertEqual(panel._manual_target_rpm, 0.0)
        self.assertFalse(panel._manual_rearm_pending)

    def test_stop_all_button_sends_all_wheel_stop(self):
        panel = object.__new__(WheelRpmControlPanel)
        station = Station()
        station.connected = True
        station.read_only = False
        station.caps = SimpleNamespace(
            device="CUBE", commands={"SET_WHEEL_RPM", "STOP_WHEELS"},
            limits={"wheel_rpm": (-3000.0, 3000.0)})
        station._is_legacy_diagnostics = lambda: False
        panel.station = station
        panel.capable = lambda: True
        panel.timed_run = SimpleNamespace(state="idle", busy=False)
        panel._manual_rearm_pending = False
        panel._manual_rearm_required = False
        panel._manual_stop_retry_attempts = 0
        panel._manual_stop_retry_armed = False
        panel._manual_stop_ack = False
        panel._manual_stop_seq = None
        panel._manual_wheel = 2
        panel._manual_target_rpm = -600.0
        panel._set_manual_status = lambda *_args: None
        panel.refresh_capabilities = lambda: None

        panel._stop()

        self.assertEqual(station.sent[0][0:2], ("STOP_WHEELS", {}))
        self.assertEqual(len(station.sent), 1)
        self.assertTrue(panel._manual_rearm_pending)
        self.assertIsNone(panel._manual_target_rpm)

    def test_fifo_full_stop_rejection_retries_only_safe_stop_and_keeps_lock(self):
        panel = object.__new__(WheelRpmControlPanel)
        station = Station()
        station.connected = True
        station.read_only = False
        station.caps = SimpleNamespace(
            device="CUBE", commands={"SET_WHEEL_RPM", "STOP_WHEELS"},
            limits={"wheel_rpm": (-3000.0, 3000.0)})
        station._is_legacy_diagnostics = lambda: False
        panel.station = station
        panel.capable = lambda: True
        panel.timed_run = SimpleNamespace(state="idle", busy=False)
        panel._manual_rearm_required = True
        panel._manual_rearm_pending = False
        panel._manual_stop_retry_armed = True
        panel._manual_stop_retry_attempts = 0
        panel._manual_stop_ack = False
        panel._manual_stop_seq = None
        panel._manual_target_rpm = None
        panel._manual_wheel = 1
        panel._manual_last_send_at = [0.0, 0.0, 0.0]
        panel._set_manual_status = lambda *_args: None
        panel.refresh_capabilities = lambda: None
        scheduled = []
        panel.after = lambda delay, callback: scheduled.append((delay, callback))

        panel.command_rejected("STOP_WHEELS", "NOT_ALLOWED_NOW", "CAN_TX_FIFO_FULL")

        self.assertTrue(panel._manual_rearm_required)
        self.assertTrue(panel._manual_rearm_pending)
        self.assertEqual(len(scheduled), 1)
        self.assertEqual(scheduled[0][0], 150)
        self.assertEqual(station.sent, [])
        scheduled[0][1]()
        self.assertEqual(station.sent[0][0:2], ("STOP_WHEELS", {}))
        self.assertFalse(any(kind == "SET_WHEEL_RPM" for kind, *_ in station.sent))
        self.assertTrue(panel._manual_rearm_required)
        self.assertTrue(panel._manual_rearm_pending)

    def test_stop_retry_does_not_repeat_non_fifo_rejection(self):
        panel = object.__new__(WheelRpmControlPanel)
        panel._manual_stop_retry_armed = True
        panel._manual_stop_retry_attempts = 0
        panel._manual_rearm_required = True
        panel._manual_rearm_pending = False
        panel._manual_stop_seq = None
        panel._manual_target_rpm = None
        panel._set_manual_status = lambda message, *_args: setattr(
            panel, "_manual_status_message", message)
        panel.refresh_capabilities = lambda: None
        panel.timed_run = SimpleNamespace(command_rejected=lambda *_args: None)
        panel.run_state = SimpleNamespace(configure=lambda **_kwargs: None)
        scheduled = []
        panel.after = lambda delay, callback: scheduled.append((delay, callback))

        panel.command_rejected("STOP_WHEELS", "NOT_ALLOWED_NOW", "BATTERY_CRITICAL_LATCHED")

        self.assertEqual(scheduled, [])
        self.assertFalse(panel._manual_stop_retry_armed)
        self.assertTrue(panel._manual_rearm_required)
        self.assertIn("BATTERY_CRITICAL_LATCHED", panel._manual_status_message)

    def test_stop_retry_budget_exhaustion_remains_locked(self):
        panel = object.__new__(WheelRpmControlPanel)
        panel._manual_stop_retry_armed = True
        panel._manual_stop_retry_attempts = 3
        panel._manual_rearm_required = True
        panel._manual_rearm_pending = False
        panel._manual_stop_seq = None
        panel._manual_target_rpm = None
        panel._set_manual_status = lambda message, *_args: setattr(
            panel, "_manual_status_message", message)
        panel.refresh_capabilities = lambda: None
        panel.timed_run = SimpleNamespace(command_rejected=lambda *_args: None)
        panel.run_state = SimpleNamespace(configure=lambda **_kwargs: None)
        scheduled = []
        panel.after = lambda delay, callback: scheduled.append((delay, callback))

        panel.command_rejected("STOP_WHEELS", "NOT_ALLOWED_NOW", "CAN_TX_FIFO_FULL")

        self.assertEqual(scheduled, [])
        self.assertFalse(panel._manual_stop_retry_armed)
        self.assertTrue(panel._manual_rearm_required)
        self.assertIn("after 3 queue retries", panel._manual_status_message)

    def test_manual_target_refresh_uses_manual_path_at_lease_cadence(self):
        panel = object.__new__(WheelRpmControlPanel)
        station = Station()
        panel.station = station
        panel.capable = lambda: True
        panel._manual_rearm_required = False
        panel._manual_wheel = 1
        panel._manual_target_rpm = 1200.0
        panel._manual_last_send_at = [10.0, 10.0, 10.0]
        panel._manual_feedback_safe = lambda: "safe"
        panel._request_manual_stop = lambda reason: panel.abort_reasons.append(reason)
        panel.abort_reasons = []

        panel._refresh_manual_target(10.049)
        self.assertEqual(station.sent, [])
        panel._refresh_manual_target(10.05)

        self.assertEqual(station.sent, [(
            "SET_WHEEL_RPM", {"wheel_index": 1, "target_rpm": 1200.0}, True, False, True)])
        self.assertAlmostEqual(panel._manual_last_send_at[0], 10.05)

    def test_manual_target_stops_if_battery_becomes_locked(self):
        panel = object.__new__(WheelRpmControlPanel)
        station = Station()
        station.battery_motion_locked = True
        panel.station = station
        panel.capable = lambda: True
        panel._manual_rearm_required = False
        panel._manual_wheel = 1
        panel._manual_target_rpm = 1200.0
        panel._request_manual_stop = lambda reason: panel.abort_reasons.append(reason)
        panel.abort_reasons = []

        panel._refresh_manual_target(10.1)

        self.assertEqual(station.sent, [])
        self.assertEqual(len(panel.abort_reasons), 1)
        self.assertIn("battery telemetry is unsafe", panel.abort_reasons[0])

    def test_manual_target_stops_if_controller_fault_appears(self):
        panel = object.__new__(WheelRpmControlPanel)
        station = Station()
        panel.station = station
        panel.capable = lambda: True
        panel._manual_rearm_required = False
        panel._manual_wheel = 1
        panel._manual_target_rpm = 1200.0
        panel._manual_feedback_safe = lambda: "Wheel 1 controller fault 3"
        panel._request_manual_stop = lambda reason: panel.abort_reasons.append(reason)
        panel.abort_reasons = []

        panel._refresh_manual_target(10.1)

        self.assertEqual(station.sent, [])
        self.assertEqual(len(panel.abort_reasons), 1)
        self.assertIn("controller fault 3", panel.abort_reasons[0])

    def test_manual_link_loss_locks_rearm_and_clears_host_target(self):
        panel = object.__new__(WheelRpmControlPanel)
        panel.station = Station()
        panel.timed_run = SimpleNamespace(busy=False, state="idle")
        panel._manual_wheel = 1
        panel._manual_target_rpm = 1200.0
        panel._manual_rearm_required = False
        panel._manual_rearm_pending = False
        panel._manual_status_message = "running"
        panel._pending_stop_seq = 7
        panel._pending_timeout_seq = 8
        panel._last_send_at = [10.0, 10.0, 10.0]
        panel._timed_target_rpm = [1200.0, None, None]

        panel.clear_session()

        self.assertTrue(panel._manual_rearm_required)
        self.assertFalse(panel._manual_rearm_pending)
        self.assertIsNone(panel._manual_target_rpm)
        self.assertIn("LINK LOST", panel._manual_status_message)
        self.assertIsNone(panel._pending_stop_seq)
        self.assertIsNone(panel._pending_timeout_seq)

    def test_manual_rearm_only_unlocks_after_confirmed_stop_verdict(self):
        panel = object.__new__(WheelRpmControlPanel)
        panel._manual_rearm_pending = True
        panel._manual_rearm_required = True
        panel._manual_stop_seq = 4
        panel._manual_target_rpm = None
        panel._manual_wheel = None
        panel._manual_last_send_at = [10.0, 10.0, 10.0]
        panel._manual_start_acknowledged = False
        panel._manual_status_message = "stopping"
        panel._manual_rearm_feedback = lambda _now: "safe"
        panel._set_manual_status = lambda message, *_args: setattr(
            panel, "_manual_status_message", message)
        panel.refresh_capabilities = lambda: None
        panel.timed_run = SimpleNamespace(state="idle")

        panel._check_manual_rearm(12.0)

        self.assertFalse(panel._manual_rearm_pending)
        self.assertFalse(panel._manual_rearm_required)
        self.assertIsNone(panel._manual_stop_seq)
        self.assertIn("READY", panel._manual_status_message)

    def test_manual_rearm_timeout_keeps_controls_locked(self):
        panel = object.__new__(WheelRpmControlPanel)
        panel._manual_rearm_pending = True
        panel._manual_rearm_required = True
        panel._manual_stop_deadline = 10.0
        panel._manual_rearm_feedback = lambda _now: "Wheel 3 feedback is stale"
        panel._set_manual_status = lambda message, *_args: setattr(
            panel, "_manual_status_message", message)
        panel.refresh_capabilities = lambda: None

        panel._check_manual_rearm(10.1)

        self.assertFalse(panel._manual_rearm_pending)
        self.assertTrue(panel._manual_rearm_required)
        self.assertIn("Wheel 3 feedback is stale", panel._manual_status_message)

    def test_manual_refresh_stops_on_stale_feedback(self):
        panel = panel_fixture()
        panel.timed_run.state = "idle"
        panel._manual_rearm_required = False
        panel._manual_wheel = 1
        panel._manual_target_rpm = 1200.0
        panel._manual_start_acknowledged = True
        panel._manual_last_send_at = [10.0, 10.0, 10.0]
        panel._manual_feedback_safe = lambda: "Wheel 3 feedback is stale"
        panel._request_manual_stop = lambda reason: panel.abort_reasons.append(reason)
        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.2):
            panel._refresh_targets(Model())
        self.assertEqual(panel.station.sent, [])
        self.assertEqual(len(panel.abort_reasons), 1)
        self.assertIn("Wheel 3 feedback is stale", panel.abort_reasons[0])

    def test_active_manual_axis_uses_its_own_feedback_after_all_axis_preflight(self):
        active = SimpleNamespace(availability="LIVE", diagnostics_age_s=0.1,
                                  mode=10, fault=0, rpm=600.0, current_a=0.0)
        panel = object.__new__(WheelRpmControlPanel)
        panel.station = SimpleNamespace(
            caps=SimpleNamespace(wheel_indices=(1, 2, 3)),
            motor_telemetry=SimpleNamespace(
                max_fresh_age_s=0.5,
                rows=lambda _now: (active, None, None)))
        panel._manual_wheel = 1
        panel._battery_safe_fresh = lambda _now: True
        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.0):
            self.assertEqual(panel._manual_feedback_safe(), "safe")
            active.availability = "STALE"
            self.assertEqual(panel._manual_feedback_safe(), "Wheel 1 feedback is stale")

    def test_velocity_mode_is_tolerated_during_coastdown_but_faults_still_abort(self):
        row = SimpleNamespace(availability="LIVE", diagnostics_age_s=0.1,
                              mode=10, fault=0, rpm=700.0, age_s=0.1)
        telemetry = SimpleNamespace(max_fresh_age_s=0.5,
                                    rows=lambda _now: (row, None, None))
        panel = object.__new__(WheelRpmControlPanel)
        panel.station = SimpleNamespace(motor_telemetry=telemetry)
        panel.timed_run = SimpleNamespace(wheel=1, state="stopping")
        panel._battery_safe_fresh = lambda _now: True
        with patch("Ground_Station.ground_station.ui.features.wheel_rpm_control.time.monotonic",
                   return_value=10.0):
            self.assertEqual(panel._feedback_safe(), "safe")
            row.fault = 1
            self.assertEqual(panel._feedback_safe(), "controller fault")


if __name__ == "__main__":
    unittest.main()
