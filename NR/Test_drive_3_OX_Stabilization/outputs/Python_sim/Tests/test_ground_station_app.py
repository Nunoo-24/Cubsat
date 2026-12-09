"""Ground Station application logic with the real Tk window (skipped where no display is available)."""
import json
import pathlib
import tempfile
import unittest
from unittest import mock

try:
    import tkinter
except ImportError:  # Python built without Tk
    tkinter = None

HAVE_TK = False
if tkinter is not None:
    try:
        _probe = tkinter.Tk()
        _probe.destroy()
        HAVE_TK = True
    except tkinter.TclError:
        pass

if HAVE_TK:
    from Ground_Station.ground_station.protocol import capabilities as K
    from Ground_Station.ground_station.ui.main_window import GroundStation
    from Ground_Station.ground_station.ui.features.mission_controls import MissionPanel
    from Ground_Station.ground_station.ui.features.motor_check import MotorTestPanel
    from Ground_Station.ground_station.ui.features.pid_controls import TuningPanel
    from Ground_Station.ground_station.features.calibration.virtual_cube_calibration import save_face_calibration


class FakeSocket:
    def __init__(self):
        self.sent = []

    def sendall(self, data):
        self.sent.append(json.loads(data))

    def shutdown(self, how):
        pass

    def close(self):
        pass


class FakeByteLink(FakeSocket):
    """Capture exact wire bytes for serial transport assertions."""

    def sendall(self, data):
        self.sent.append(bytes(data))


def caps_payload(**over):
    base = {"device": "SIMULATOR", "icd": "0.5", "commands": ["STOP", "TURN_BY", "SPIN", "HOLD", "RETURN_TO_ZERO", "POINT_AT",
            "SEARCH_START", "SEARCH_STOP", "SET_CONTROL_GAINS", "SET_CONTROL_TELEMETRY", "GET_CAPABILITIES"],
            "limits": {"spin_rate_deg_s": [-20, 20]}, "sensors": ["MAGNETOMETER"],
            "zero_reference": "MAGNETIC_NORTH", "camera": "POINT_ONLY", "link_loss_action": "HOLD"}
    base.update(over)
    return base


def estimator_sources_status(*, gyro=True, magnetometer=True, camera=False,
                             gyro_configurable=False, magnetometer_configurable=True,
                             camera_configurable=False, applied=True, detail="Sources applied"):
    return {
        "gyro_enabled": gyro,
        "magnetometer_enabled": magnetometer,
        "camera_enabled": camera,
        "gyro_configurable": gyro_configurable,
        "magnetometer_configurable": magnetometer_configurable,
        "camera_configurable": camera_configurable,
        "applied": applied,
        "detail": detail,
    }


class AppCase(unittest.TestCase):
    def setUp(self):
        if not HAVE_TK:
            self.skipTest("no Tk display available")
        self.calibration_directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.calibration_directory.cleanup)
        self.calibration_path = pathlib.Path(self.calibration_directory.name) / "calibration.json"
        self.app = GroundStation(calibration_path=self.calibration_path)
        self.app.withdraw()
        self.addCleanup(self.app.destroy)
        self.sock = FakeSocket()
        self.app.sock, self.app.connected = self.sock, True
        self.box = mock.Mock()
        for module in (
            "Ground_Station.ground_station.ui.main_window",
            "Ground_Station.ground_station.application.session_controller",
            "Ground_Station.ground_station.features.pid.ground_station_controller",
        ):
            patcher = mock.patch(f"{module}.messagebox", self.box)
            patcher.start()
            self.addCleanup(patcher.stop)

    def rx(self, msg_id, data, seq=0):
        self.app._handle_rx({"version": 1, "seq": seq, "msg_id": msg_id, "t_ms": 0, "data": data}, 1.0)

    def sent_ids(self):
        return [m["msg_id"] for m in self.sock.sent]


@unittest.skipUnless(HAVE_TK, "no Tk display available")
class GroundStationAppTests(AppCase):
    def test_usb_tmtc_bootstrap_schedules_delayed_motor_capability_refresh(self):
        self.app.sock = self.sock
        self.app.connected = True
        self.app._active_link_mode = "USB Cable / Serial TMTC"
        self.app.transport_var.set("USB Cable / Serial TMTC")
        with (mock.patch.object(self.app, "get_capabilities") as get_caps,
              mock.patch.object(self.app, "get_status") as get_status,
              mock.patch.object(self.app, "after") as after):
            self.app._bootstrap_tmtc(self.sock)
        get_caps.assert_called_once_with(quiet=True)
        get_status.assert_called_once_with()
        after.assert_called_once_with(
            5000, self.app._retry_usb_motor_capabilities, self.sock)

    def test_usb_capability_retry_requests_again_only_when_wheel_rpm_is_missing(self):
        self.app._active_link_mode = "USB Cable / Serial TMTC"
        self.app.transport_var.set("USB Cable / Serial TMTC")
        self.app.caps = K.DeviceCapabilities(
            "CUBE", frozenset({"GET_CAPABILITIES", "GET_STATUS"}), {}, (),
            "NONE", "NONE", "NONE")
        with mock.patch.object(self.app, "get_capabilities") as refresh:
            self.app._retry_usb_motor_capabilities(self.sock)
            refresh.assert_called_once_with(quiet=True)

        self.app.caps = K.DeviceCapabilities(
            "CUBE", frozenset({"GET_CAPABILITIES", "GET_STATUS", "SET_WHEEL_RPM"}),
            {"wheel_rpm": (-3000.0, 3000.0)}, (), "NONE", "NONE", "NONE")
        with mock.patch.object(self.app, "get_capabilities") as refresh:
            self.app._retry_usb_motor_capabilities(self.sock)
            refresh.assert_not_called()

        self.app.connected = False
        with mock.patch.object(self.app, "get_capabilities") as refresh:
            self.app._retry_usb_motor_capabilities(self.sock)
            refresh.assert_not_called()

    def test_control_tab_keeps_pid_visible_and_stacks_wheel_plots(self):
        self.assertIsNotNone(self.app.tuning_panel)
        self.assertIsNotNone(self.app.motor_rpm_panel)
        self.assertIsNotNone(self.app.control_scroll_canvas)
        self.assertEqual(
            [canvas.master.grid_info()["row"]
             for canvas in self.app.motor_rpm_panel.canvases],
            [0, 1, 2],
        )
        self.assertIsNot(
            self.app.motor_test_panel.master,
            self.app.motor_rpm_panel.master,
        )

    def test_cube_pid_preset_actions_use_equal_width_rows(self):
        panel = self.app.tuning_panel
        self.assertEqual(panel.device_preset_picker.grid_info()["row"], 0)
        self.assertEqual(panel.device_refresh_button.grid_info()["row"], 0)
        self.assertEqual(panel.device_activate_button.grid_info()["row"], 1)
        self.assertEqual(panel.device_delete_button.grid_info()["row"], 1)
        self.assertEqual(panel.device_save_button.grid_info()["row"], 2)
        self.assertEqual(panel.device_save_button.grid_info()["columnspan"], 2)

    def test_read_only_session_allows_queries_and_blocks_state_changes(self):
        self.app.read_only = True

        query_seq = self.app._send("GET_CAPABILITIES", {}, quiet=True)
        self.assertEqual(query_seq, 0)
        config_seq = self.app._send(
            "GET_MOTEUS_CONFIG",
            {"wheel_index": 1, "parameter": "servo.max_velocity"},
            quiet=True,
        )
        self.assertEqual(config_seq, 1)
        self.assertEqual(self.sent_ids(), ["GET_CAPABILITIES", "GET_MOTEUS_CONFIG"])

        for msg_id, payload in (
            ("SET_CONTROL_TELEMETRY", {"enabled": True}),
            ("APPLY_SENSOR_CALIBRATION", {"timestamp_us": 1}),
            ("MOTOR_CHECK_START", {"power_percent": 10}),
        ):
            with self.subTest(msg_id=msg_id):
                self.assertIsNone(self.app._send(msg_id, payload, quiet=True))
        self.assertEqual(self.sent_ids(), ["GET_CAPABILITIES", "GET_MOTEUS_CONFIG"])

    def test_saved_three_face_calibration_loads_as_green_on_startup(self):
        g = 9.80665
        save_face_calibration(self.calibration_path, [
            {"face": "+X", "timestamp_us": 1_000_000, "accel": [g, 0, 0],
             "gyro_bias": [0.001, 0, 0], "mag": [20e-6, 0, -40e-6]},
            {"face": "+Y", "timestamp_us": 1_500_000, "accel": [0, g, 0],
             "gyro_bias": [0, 0.001, 0], "mag": [20e-6, 0, -40e-6]},
            {"face": "+Z", "timestamp_us": 2_000_000, "accel": [0, 0, g],
             "gyro_bias": [0, 0, 0.001], "mag": [20e-6, 0, -40e-6]},
        ])
        restored = GroundStation(calibration_path=self.calibration_path)
        restored.withdraw()
        self.addCleanup(restored.destroy)
        self.assertEqual(restored.face_calibration.phase, "done")
        self.assertEqual(set(restored.face_calibration.face_states.values()), {"green"})
        self.assertEqual(restored._calibration_status_state, "DONE")
        self.assertTrue(restored._calibration_persisted)
        self.assertIn("saved", restored._calibration_status_var.get())

    def test_completed_but_unsaved_calibration_stays_visibly_distinct(self):
        g = 9.80665
        self.app.face_calibration.restore([
            {"face": "+X", "timestamp_us": 1_000_000, "accel": [g, 0, 0],
             "gyro_bias": [0.001, 0, 0], "mag": [20e-6, 0, -40e-6]},
            {"face": "+Y", "timestamp_us": 1_500_000, "accel": [0, g, 0],
             "gyro_bias": [0, 0.001, 0], "mag": [20e-6, 0, -40e-6]},
            {"face": "+Z", "timestamp_us": 2_000_000, "accel": [0, 0, g],
             "gyro_bias": [0, 0, 0.001], "mag": [20e-6, 0, -40e-6]},
        ])
        self.app._calibration_status_state = "DONE_UNSAVED"
        self.app._calibration_persisted = False
        self.app._calibration_status_var.set("Calibration done · NOT saved")
        self.app._sync_calibration_ui()
        self.assertIn("NOT saved", self.app._calibration_status_var.get())
        self.assertEqual(self.app._calibration_status_state, "DONE_UNSAVED")

    def test_tcp_link_loss_schedules_reconnect_to_saved_hotspot_endpoint(self):
        self.app.transport_var.set("Wi-Fi / TCP")
        self.app._tcp_endpoint = ("192.168.4.1", 5000, "192.168.4.1:5000 (TCP)")
        self.app._tcp_reconnect_enabled = True
        self.app._tcp_connected_once = True
        self.app._active_link_mode = "Wi-Fi / TCP"
        callbacks = []
        with mock.patch.object(self.app, "after", side_effect=lambda ms, fn: callbacks.append((ms, fn)) or "job"):
            self.app.events.put(("lost", self.sock, "Wi-Fi dropped"))
            self.app._drain_events()
        self.assertEqual(callbacks[0][0], 1000)
        self.assertEqual(self.app._tcp_reconnect_attempt, 1)
        self.assertFalse(self.app.connected)
        self.assertTrue(self.app._tcp_reconnect_enabled)

    def test_usb_link_loss_schedules_reconnect_to_saved_serial_port(self):
        self.app.transport_var.set("USB Cable / Serial TMTC")
        self.app._usb_endpoint = (
            "USB Cable / Serial TMTC", "/dev/ttyACM0", 115200,
            "/dev/ttyACM0 @ 115200 baud (TMTC serial)")
        self.app._usb_reconnect_enabled = True
        self.app._usb_connected_once = True
        self.app._active_link_mode = "USB Cable / Serial TMTC"
        callbacks = []
        with mock.patch.object(self.app, "after",
                               side_effect=lambda ms, fn: callbacks.append((ms, fn)) or "usb-job"):
            self.app.events.put(("lost", self.sock, "USB serial removed"))
            self.app._drain_events()
        retry = next((entry for entry in callbacks if entry[1].__name__ == "_retry_usb_connection"), None)
        self.assertIsNotNone(retry)
        self.assertEqual(retry[0], 1000)
        self.assertEqual(self.app._usb_reconnect_attempt, 1)
        self.assertFalse(self.app.connected)
        self.assertTrue(self.app._usb_reconnect_enabled)

    def test_manual_disconnect_cancels_pending_usb_reconnect(self):
        self.app._usb_reconnect_enabled = True
        self.app._usb_connected_once = True
        self.app._usb_reconnect_after = "usb-retry-job"
        with mock.patch.object(self.app, "after_cancel") as cancel:
            self.app.disconnect()
        cancel.assert_called_once_with("usb-retry-job")
        self.assertFalse(self.app._usb_reconnect_enabled)
        self.assertFalse(self.app._usb_connected_once)
        self.assertIsNone(self.app._usb_reconnect_after)

    def test_initial_tcp_connect_failure_retries_before_first_success(self):
        self.app.transport_var.set("Wi-Fi / TCP")
        self.app._tcp_endpoint = ("127.0.0.1", 15000, "127.0.0.1:15000 (TCP)")
        self.app._tcp_reconnect_enabled = True
        self.app._tcp_connected_once = False
        self.app.connected = False
        self.app.sock = None
        callbacks = []
        with mock.patch.object(self.app, "after", side_effect=lambda ms, fn: callbacks.append((ms, fn)) or "job"):
            self.app.events.put(("error", "Connection failed: relay not ready"))
            self.app._drain_events()
        self.assertEqual(callbacks[0][0], 1000)
        self.assertEqual(self.app._tcp_reconnect_attempt, 1)
        self.assertTrue(self.app._tcp_reconnect_enabled)
        self.assertFalse(self.app.connected)

    def test_manual_disconnect_cancels_pending_tcp_reconnect(self):
        self.app._tcp_reconnect_enabled = True
        self.app._tcp_connected_once = True
        self.app._tcp_reconnect_after = "retry-job"
        with mock.patch.object(self.app, "after_cancel") as cancel:
            self.app.disconnect()
        cancel.assert_called_once_with("retry-job")
        self.assertFalse(self.app._tcp_reconnect_enabled)
        self.assertFalse(self.app._tcp_connected_once)
        self.assertIsNone(self.app._tcp_reconnect_after)

    def test_legacy_http_diagnostics_mode_is_read_only(self):
        self.app.transport_var.set("Wi-Fi / cubo HTTP diagnostics")
        self.app._apply_transport_widgets()
        self.assertEqual(str(self.app.stop_btn["state"]), "disabled")
        self.assertIsNone(self.app._send("MOTOR_CHECK_START", {"power_percent": 10}, quiet=True))
        self.assertEqual(self.sock.sent, [])

    def test_cube_pid_presets_are_requested_only_after_device_capability(self):
        self.rx("CAPABILITIES", caps_payload())
        self.assertNotIn("GET_PID_PRESETS", self.sent_ids())
        self.assertEqual(self.sent_ids().count("SET_CONTROL_TELEMETRY"), 1)
        supported = caps_payload(commands=caps_payload()["commands"] + [
            "GET_PID_PRESETS", "SAVE_PID_PRESET", "ACTIVATE_PID_PRESET", "DELETE_PID_PRESET"])
        self.rx("CAPABILITIES", supported, seq=1)
        self.assertEqual(self.sent_ids().count("GET_PID_PRESETS"), 1)
        self.assertEqual(self.sent_ids().count("SET_CONTROL_TELEMETRY"), 1)

    def test_stabilization_request_is_capability_calibration_and_cube_preset_gated(self):
        self.app.face_calibration.phase = "done"
        self.app.stabilization_face_var.set("+X")
        self.app.att3d = None
        self.app.usb_attitude_q = None
        self.app._start_stabilization_target()
        self.assertEqual(self.sock.sent, [])
        commands = caps_payload()["commands"] + ["STABILIZATION_COMMAND", "GET_STABILIZATION_STATUS",
                                                    "GET_ESTIMATOR_SOURCES", "SET_ESTIMATOR_SOURCES"]
        self.rx("CAPABILITIES", caps_payload(device="CUBE", commands=commands))
        self.rx("ESTIMATOR_SOURCES_STATUS", {
            **estimator_sources_status(camera=False, detail="Sources active"),
        })
        self.app.device_pid_active = "SAFE"
        self.app.device_pid_presets = [{"name": "SAFE"}]
        self.sock.sent.clear()
        self.app._start_stabilization_target()
        self.assertEqual(self.sock.sent[-1]["msg_id"], "STABILIZATION_COMMAND")
        self.assertEqual(self.sock.sent[-1]["data"], {"intent": "START", "face": "+X",
                         "origin_axis": "+OX", "pid_preset": "SAFE"})

    def test_stabilization_preview_does_not_compute_cube_target_error(self):
        self.app.face_calibration.phase = "done"
        self.app.stabilization_face_var.set("+X")
        self.app.att3d = None
        self.app.usb_attitude_q = None
        commands = caps_payload()["commands"] + ["STABILIZATION_COMMAND", "GET_STABILIZATION_STATUS"]
        self.rx("CAPABILITIES", caps_payload(device="CUBE", commands=commands))
        self.app._refresh_stabilization_preview()
        preview = self.app.stabilization_preview_var.get().lower()
        self.assertIn("selected target +x to +ox", preview)
        self.assertIn("cube calculates target", preview)
        self.assertNotIn("error", preview)

    def test_stabilization_status_is_reported_and_stop_is_sent_only_while_running(self):
        commands = caps_payload()["commands"] + ["STABILIZATION_COMMAND", "GET_STABILIZATION_STATUS"]
        self.rx("CAPABILITIES", caps_payload(device="CUBE", commands=commands))
        self.rx("STABILIZATION_STATUS", {"state": "RUNNING", "accepted": True,
            "stabilized": False, "intent": "START", "face": "+X", "origin_axis": "+OX",
            "pid_preset": "SAFE", "detail": "Holding target"})
        self.assertIn("running", self.app.stabilization_preview_var.get())
        self.sock.sent.clear()
        self.app._start_stabilization_target()
        self.assertEqual(self.sock.sent[-1]["data"], {"intent": "STOP"})

    def test_cube_pid_preset_catalog_and_activation_status_are_displayed(self):
        commands = caps_payload()["commands"] + ["GET_PID_PRESETS", "SAVE_PID_PRESET",
                                                    "ACTIVATE_PID_PRESET", "DELETE_PID_PRESET"]
        self.rx("CAPABILITIES", caps_payload(commands=commands))
        self.rx("PID_PRESETS", {"status": "OK", "corrupt_records": 0,
                                 "active_name": "SAFE",
                                 "presets": [{"name": "SAFE", "generation": 2,
                                              "values": [.08, 0.0, .06]}]}, seq=2)
        self.assertEqual([preset["name"] for preset in self.app.device_pid_presets], ["SAFE"])
        configuration = {"name": "SAFE", "generation": 2, "kp_rpm_per_rad": .08,
                         "ki_rpm_per_rad_s": 0.0, "kd_rpm_s_per_rad": .06}
        self.rx("PID_PRESET_STATUS", {"operation": "ACTIVATE", "status": "OK",
                                       "name": "SAFE", "configuration": configuration}, seq=3)
        self.assertEqual(self.app.device_pid_active, "SAFE")
        self.assertIn("generation 2", self.app.device_pid_status.get())

    def test_estimator_ablation_controls_are_capability_gated_and_report_applied_state(self):
        commands = caps_payload()["commands"] + ["GET_ESTIMATOR_SOURCES", "SET_ESTIMATOR_SOURCES"]
        self.rx("CAPABILITIES", caps_payload(commands=commands))
        # CAPABILITIES starts a GET_ESTIMATOR_SOURCES request; complete its ACK
        # before exercising the next readback so the in-flight guard is real.
        self.rx("ACK", {"ref_seq": self.sock.sent[-1]["seq"], "accepted": True})
        self.assertIn("GET_ESTIMATOR_SOURCES", self.sent_ids())
        self.rx("ESTIMATOR_SOURCES_STATUS", {
            **estimator_sources_status(camera=True, camera_configurable=True,
                                       detail="All aiding sources active"),
        })
        self.assertIsNone(self.app._estimator_sources_error())
        self.app.estimator_source_vars["magnetometer_enabled"].set(False)
        self.app._estimator_sources_changed()
        sent = self.sock.sent[-1]
        self.assertEqual(sent["msg_id"], "SET_ESTIMATOR_SOURCES")
        self.assertEqual(sent["data"], {"gyro_enabled": True, "magnetometer_enabled": False,
                                         "camera_enabled": True})
        self.assertTrue(self.app.estimator_sources_pending)
        self.app.pending[sent["seq"]] = 1.0
        self.app.pending_kind[sent["seq"]] = sent["msg_id"]
        self.rx("ACK", {"ref_seq": sent["seq"], "accepted": True}, seq=3)
        self.assertEqual(self.sock.sent[-1]["msg_id"], "GET_ESTIMATOR_SOURCES")
        self.rx("ESTIMATOR_SOURCES_STATUS", {
            **estimator_sources_status(magnetometer=False, camera=True,
                                       camera_configurable=True,
                                       detail="Magnetometer aiding ablated"),
        }, seq=4)
        self.assertFalse(self.app.estimator_sources_pending)
        self.assertFalse(self.app.estimator_source_vars["magnetometer_enabled"].get())
        self.assertIsNone(self.app._estimator_sources_error())

    def test_estimator_source_ui_locks_gyro_and_unsupported_camera(self):
        commands = caps_payload()["commands"] + ["GET_ESTIMATOR_SOURCES", "SET_ESTIMATOR_SOURCES"]
        self.rx("CAPABILITIES", caps_payload(commands=commands))
        status = estimator_sources_status()
        self.rx("ESTIMATOR_SOURCES_STATUS", status)
        self.assertEqual(str(self.app.estimator_source_controls["gyro_enabled"]["state"]), "disabled")
        self.assertEqual(str(self.app.estimator_source_controls["magnetometer_enabled"]["state"]), "normal")
        self.assertEqual(str(self.app.estimator_source_controls["camera_enabled"]["state"]), "disabled")
        self.assertTrue(self.app.estimator_source_vars["gyro_enabled"].get())
        self.assertFalse(self.app.estimator_source_vars["camera_enabled"].get())
        self.app.estimator_source_vars["camera_enabled"].set(True)
        self.app._estimator_sources_changed()
        self.assertEqual(self.sent_ids().count("SET_ESTIMATOR_SOURCES"), 0)
        self.assertFalse(self.app.estimator_source_vars["camera_enabled"].get())

    def test_estimator_source_readback_keeps_pending_until_applied_or_timeout(self):
        commands = caps_payload()["commands"] + ["GET_ESTIMATOR_SOURCES", "SET_ESTIMATOR_SOURCES"]
        self.rx("CAPABILITIES", caps_payload(commands=commands))
        self.rx("ACK", {"ref_seq": self.sock.sent[-1]["seq"], "accepted": True})
        self.rx("ESTIMATOR_SOURCES_STATUS", estimator_sources_status())
        self.app.pending.clear()
        self.app.pending_kind.clear()
        self.app.estimator_source_vars["magnetometer_enabled"].set(False)
        self.app._estimator_sources_changed()
        sent = self.app.sock.sent[-1]
        self.rx("ACK", {"ref_seq": sent["seq"], "accepted": True})
        started = self.app.estimator_sources_readback.started_at
        self.assertTrue(self.app.estimator_sources_pending)
        self.rx("ESTIMATOR_SOURCES_STATUS", estimator_sources_status(
            applied=False, detail="Waiting for owner-task apply"))
        self.assertTrue(self.app.estimator_sources_pending)
        self.app.pending.clear()
        self.app.pending_kind.clear()
        before = self.sent_ids().count("GET_ESTIMATOR_SOURCES")
        self.app._poll_estimator_sources_readback(self.app.estimator_sources_readback.next_at)
        self.assertEqual(self.sent_ids().count("GET_ESTIMATOR_SOURCES"), before + 1)
        self.rx("ESTIMATOR_SOURCES_STATUS", estimator_sources_status(
            magnetometer=False, applied=True, detail="Applied"))
        self.assertFalse(self.app.estimator_sources_pending)
        self.assertFalse(self.app.estimator_sources_readback.active)

        self.app.pending.clear()
        self.app.pending_kind.clear()
        self.app.estimator_source_vars["magnetometer_enabled"].set(True)
        self.app._estimator_sources_changed()
        sent = self.app.sock.sent[-1]
        self.rx("ACK", {"ref_seq": sent["seq"], "accepted": True})
        started = self.app.estimator_sources_readback.started_at
        self.app._poll_estimator_sources_readback(started + self.app.estimator_sources_readback.timeout_s)
        self.assertFalse(self.app.estimator_sources_pending)
        self.assertIn("timeout", self.app.estimator_sources_status_var.get())

    def test_stabilization_is_inhibited_without_cube_reported_required_aiding(self):
        commands = caps_payload()["commands"] + ["GET_ESTIMATOR_SOURCES", "SET_ESTIMATOR_SOURCES",
                                                    "STABILIZATION_COMMAND", "GET_STABILIZATION_STATUS"]
        self.rx("CAPABILITIES", caps_payload(commands=commands))
        self.app.face_calibration.phase = "done"
        self.app.stabilization_face_var.set("+X")
        self.app.estimator_sources_status = {
            **estimator_sources_status(camera=True, camera_configurable=True),
        }
        self.app._refresh_estimator_sources_controls()
        self.assertEqual(str(self.app.stabilize_button["state"]), "normal")
        self.app.estimator_sources_status["gyro_enabled"] = False
        self.app._refresh_stabilization_controls()
        self.assertEqual(str(self.app.stabilize_button["state"]), "disabled")

    def test_device_preset_save_and_delete_send_device_commands(self):
        commands = caps_payload()["commands"] + ["GET_PID_PRESETS", "SAVE_PID_PRESET",
                                                    "ACTIVATE_PID_PRESET", "DELETE_PID_PRESET"]
        self.rx("CAPABILITIES", caps_payload(commands=commands))
        self.app.device_pid_selection.set("SAFE")
        self.app.delete_device_pid_preset()
        self.assertEqual(self.sock.sent[-1]["msg_id"], "DELETE_PID_PRESET")
        self.assertEqual(self.sock.sent[-1]["data"], {"name": "SAFE"})

    def test_stop_is_sent_immediately_and_quietly(self):
        self.assertIsNotNone(self.app.stop())
        self.assertEqual((self.sock.sent[-1]["msg_id"], self.sock.sent[-1]["data"]), ("STOP", {}))
        self.app.sock, self.app.connected = None, False
        self.assertIsNone(self.app.stop())          # not connected: no exception, no modal dialog
        self.box.showwarning.assert_not_called()
        self.box.showerror.assert_not_called()

    def test_stop_while_disconnected_says_so_instead_of_failing_silently(self):
        self.app.sock, self.app.connected = None, False
        self.assertIsNone(self.app.stop())
        self.assertIn("STOP NOT SENT", self.app.footer.get())
        self.box.showwarning.assert_not_called()                  # still no modal dialog

    def test_turn_by_and_spin_build_valid_frames(self):
        self.rx("CAPABILITIES", caps_payload())
        self.sock.sent.clear()
        self.app.tx_seq = 0
        self.app.turn_by("PITCH", -30.0, 15.0)
        self.app.spin("ROLL", 12.5)
        self.app.return_to_zero()
        self.assertEqual([(m["msg_id"], m["data"]) for m in self.sock.sent],
                         [("TURN_BY", {"axis": "PITCH", "delta_deg": -30.0, "rate_deg_s": 15.0}),
                          ("SPIN", {"axis": "ROLL", "rate_deg_s": 12.5}), ("RETURN_TO_ZERO", {})])
        self.assertEqual([m["seq"] for m in self.sock.sent], [0, 1, 2])

    def test_invalid_commands_are_refused_before_sending(self):
        self.rx("CAPABILITIES", caps_payload())
        self.sock.sent.clear()
        self.assertIsNone(self.app.turn_by("YAW", 0.0))
        self.assertIsNone(self.app.spin("YAW", 0.2))
        self.assertEqual(self.sock.sent, [])

    def test_unadvertised_motion_is_not_sent(self):
        self.assertIsNone(self.app.turn_by("YAW", 10.0))
        self.rx("CAPABILITIES", caps_payload(commands=["STOP"]))
        self.assertIsNone(self.app.spin("ROLL", 10.0))
        self.assertEqual(self.sock.sent, [])

    def test_device_limits_block_out_of_range_rates(self):
        self.rx("CAPABILITIES", caps_payload())
        self.assertEqual(self.app.caps.device, "SIMULATOR")
        self.sock.sent.clear()
        self.assertIsNone(self.app.spin("YAW", 30.0))
        self.assertEqual(self.sock.sent, [])
        self.assertIsNotNone(self.app.spin("YAW", 15.0))

    def test_capabilities_garbage_missing_and_rejected_leave_the_gs_usable(self):
        self.rx("CAPABILITIES", {"device": "ROVER"})                      # garbage: ignored, logged
        self.assertIs(self.app.caps, K.UNKNOWN)
        self.app.pending_kind[3] = "GET_CAPABILITIES"                     # ACK accepted=false: stays UNKNOWN
        self.rx("ACK", {"ref_seq": 3, "accepted": False})
        self.assertIs(self.app.caps, K.UNKNOWN)
        self.rx("CAPABILITIES", caps_payload(commands=["STOP", "FUTURE_COMMAND"]))   # unknown name ignored
        self.assertEqual(self.app.caps.commands, frozenset({"STOP"}))
        self.assertIsNotNone(self.app.stop())

    def test_command_rejected_is_stored_with_its_reason(self):
        self.app.pending_kind[7] = "SET_CONTROL_GAINS"
        self.rx("ACK", {"ref_seq": 7, "accepted": False})
        self.rx("COMMAND_REJECTED", {"ref_seq": 7, "reason": "OUT_OF_RANGE", "detail": "kp too large"}, seq=1)
        self.assertEqual(self.app.last_rejection, ("SET_CONTROL_GAINS", "OUT_OF_RANGE", "kp too large"))

    def test_accepted_gains_refresh_the_capabilities(self):
        self.app.pending_kind[4] = "SET_CONTROL_GAINS"
        self.rx("ACK", {"ref_seq": 4, "accepted": True})
        self.assertEqual(self.sent_ids(), ["GET_CAPABILITIES"])

    def test_connecting_bootstraps_capabilities_and_status_before_optional_telemetry(self):
        self.app.sock, self.app.connected = None, False
        self.app._reader_loop = lambda *args: None
        self.app.events.put(("connected", self.sock, "127.0.0.1", 5000))
        self.app._drain_events()
        self.assertEqual(self.sent_ids(), ["GET_CAPABILITIES", "GET_STATUS"])
        self.assertIs(self.app.caps, K.UNKNOWN)
        self.rx("CAPABILITIES", caps_payload())
        self.assertEqual(self.sent_ids(), ["GET_CAPABILITIES", "GET_STATUS", "SET_CONTROL_TELEMETRY"])

    def test_a_new_connection_resets_the_capabilities(self):
        self.rx("CAPABILITIES", caps_payload())
        self.app._clear_current()
        self.assertIs(self.app.caps, K.UNKNOWN)

    def test_wifi_retry_preserves_last_telemetry_while_resetting_link_state(self):
        self.app.cubo_diagnostics["Battery voltage"] = "13.1 V"
        self.app.cubo_imu_latest = {"gyro": (0.01, 0.02, 0.03), "accel": (0, 0, 9.8)}
        self.app.cubo_imu_samples.append((1.0, (0.01, 0.02, 0.03), (0, 0, 9.8), 1000))
        self.app.pending_kind[8] = "GET_STATUS"
        self.app._clear_current(preserve_telemetry=True)
        self.assertEqual(self.app.cubo_diagnostics["Battery voltage"], "13.1 V")
        self.assertEqual(self.app.cubo_imu_latest["gyro"], (0.01, 0.02, 0.03))
        self.assertEqual(len(self.app.cubo_imu_samples), 1)
        self.assertFalse(self.app.pending_kind)
        self.assertIs(self.app.caps, K.UNKNOWN)

    def test_status_and_ack_are_validated_before_updating_state(self):
        self.rx("SYSTEM_STATUS", {"mode": "STANDBY", "uptime_ms": 100})
        self.app.pending_kind[7] = "GET_STATUS"
        with self.assertRaises(ValueError):
            self.rx("ACK", {"ref_seq": 7, "accepted": 1})
        self.assertEqual(self.app.pending_kind[7], "GET_STATUS")
        self.assertIsNone(self.app.last_ack)
        with self.assertRaises(ValueError):
            self.rx("SYSTEM_STATUS", {"mode": "STANDBY"})
        self.assertEqual(self.app.status, {"mode": "STANDBY", "uptime_ms": 100})
        self.rx("ACK", {"ref_seq": 7, "accepted": True})
        self.assertEqual(self.app.last_ack[:2], (7, True))

    def test_removed_simulation_calls_are_gone(self):
        for name in ("place_point", "clear_point", "reset_simulation", "place_point_from_ui", "reset_simulation_from_ui"):
            self.assertFalse(hasattr(self.app, name), name)


def widget_texts(widget):
    out = []
    try:
        out.append(str(widget.cget("text")))
    except tkinter.TclError:
        pass
    for child in widget.winfo_children():
        out.extend(widget_texts(child))
    return out


@unittest.skipUnless(HAVE_TK, "no Tk display available")
class GroundStationUiTests(AppCase):
    def mission(self):
        return next(p for p in self.app.panels if isinstance(p, MissionPanel))

    def state(self, panel, msg_id):
        return str(panel.buttons[msg_id]["state"])

    def test_motion_buttons_follow_the_capabilities(self):
        panel = self.mission()
        panel.refresh()
        for msg_id in ("TURN_BY", "SPIN", "RETURN_TO_ZERO", "HOLD", "POINT_AT", "SEARCH_START"):
            self.assertEqual(self.state(panel, msg_id), "disabled", msg_id)     # UNKNOWN device: no motion
        self.rx("CAPABILITIES", caps_payload(commands=["STOP", "TURN_BY", "HOLD"]))
        panel.refresh()
        self.assertEqual(self.state(panel, "TURN_BY"), "normal")
        for msg_id in ("SPIN", "RETURN_TO_ZERO", "POINT_AT", "SEARCH_START"):
            self.assertEqual(self.state(panel, msg_id), "disabled", msg_id)

    def test_the_panel_shows_limits_zero_note_and_last_rejection(self):
        panel = self.mission()
        self.rx("CAPABILITIES", caps_payload())
        self.app.last_rejection = ("TURN_BY", "NOT_ALLOWED_NOW", "stopped: send HOLD to re-arm")
        panel.refresh()
        text = panel.note.cget("text") + " " + panel.limits.cget("text")
        for expected in ("magnetometer", "NOT_ALLOWED_NOW", "-20", "20"):
            self.assertIn(expected, text)

    def test_turn_by_and_spin_from_ui_send_the_selected_axis_and_values(self):
        self.rx("CAPABILITIES", caps_payload())
        self.sock.sent.clear()
        self.app.tx_seq = 0
        self.app.motion_axis.set("ROLL")
        self.app.turn_delta.set("-25")
        self.app.turn_rate.set("30")
        self.app.spin_rate.set("12")
        self.app.turn_by_from_ui()
        self.app.spin_from_ui()
        self.assertEqual([(m["msg_id"], m["data"]) for m in self.sock.sent],
                         [("TURN_BY", {"axis": "ROLL", "delta_deg": -25.0, "rate_deg_s": 30.0}),
                          ("SPIN", {"axis": "ROLL", "rate_deg_s": 12.0})])

    def test_escape_sends_stop(self):
        self.assertTrue(self.app.bind_all("<Escape>"))
        self.app._escape_stop()
        self.assertEqual(self.sock.sent[-1]["msg_id"], "STOP")

    def test_stop_button_is_in_the_header_and_always_enabled(self):
        self.assertEqual(self.app.stop_btn.cget("text"), "STOP")
        self.assertEqual(str(self.app.stop_btn["state"]), "normal")
        self.app._teardown()
        self.assertEqual(str(self.app.stop_btn["state"]), "normal")          # also while disconnected
        self.app.sock, self.app.connected = self.sock, True
        self.app.stop_btn.invoke()
        self.assertEqual(self.sock.sent[-1]["msg_id"], "STOP")

    def test_motor_check_is_gated_then_sends_bounded_test_and_abort(self):
        panel = next(p for p in self.app.panels if isinstance(p, MotorTestPanel))
        self.app.transport_var.set("USB Cable / cubo diagnostics")
        panel.refresh()
        self.assertEqual(str(panel.start_button["state"]), "disabled")
        self.assertEqual(panel.power_var.get(), "10")

        self.app.transport_var.set("TCP / TMTC")
        cube_caps = caps_payload(device="CUBE", commands=["MOTOR_CHECK_START", "MOTOR_CHECK_ABORT"],
                                limits={"motor_check_power_percent": [1, 50]})
        self.rx("CAPABILITIES", cube_caps)
        panel.refresh()
        self.assertEqual(str(panel.start_button["state"]), "normal")
        panel.start()
        self.assertEqual(self.sock.sent[-1]["msg_id"], "MOTOR_CHECK_START")
        self.assertEqual(self.sock.sent[-1]["data"], {"power_percent": 10.0})
        self.rx("MOTOR_CHECK_STATUS", {"state": "RUNNING", "motor_number": 1,
                                        "power_percent": 10.0, "detail": "Motor 1"})
        self.assertEqual(str(panel.abort_button["state"]), "normal")
        panel.abort()
        self.assertEqual(self.sock.sent[-1]["msg_id"], "MOTOR_CHECK_ABORT")
        self.rx("MOTOR_CHECK_STATUS", {"state": "ABORTED", "motor_number": 0,
                                        "power_percent": 10.0, "detail": "Aborted"})
        panel.start()
        self.rx("MOTOR_CHECK_STATUS", {"state": "RUNNING", "motor_number": 1,
                                        "power_percent": 10.0, "detail": "Motor 1"})
        self.rx("MOTOR_CHECK_STATUS", {"state": "COMPLETE", "motor_number": 0,
                                        "power_percent": 10.0, "detail": "Complete"})
        self.assertEqual(float(panel.power.cget("to")), 20.0)
        panel.power_var.set("20")
        panel.start()
        self.assertEqual(self.sock.sent[-1]["data"], {"power_percent": 20.0})

    def test_usb_serial_motor_check_requires_capabilities_and_uses_exact_tmtc_frames(self):
        panel = next(p for p in self.app.panels if isinstance(p, MotorTestPanel))
        link = FakeByteLink()
        self.app.sock, self.app.connected = link, True
        self.app.transport_var.set("USB Cable / Serial TMTC")

        # Unknown capability state is fail-closed, including direct method calls.
        panel.refresh()
        self.assertEqual(str(panel.start_button["state"]), "disabled")
        panel.start()
        self.assertEqual(link.sent, [])

        # A complete advertised contract enables the serial command path.
        self.rx("CAPABILITIES", caps_payload(
            device="CUBE", commands=["MOTOR_CHECK_START", "MOTOR_CHECK_ABORT"],
            limits={"motor_check_power_percent": [1, 30]}))
        panel.refresh()
        self.assertEqual(str(panel.start_button["state"]), "normal")
        with mock.patch("Shared.python.tmtc_protocol.time.monotonic_ns", return_value=123_000_000):
            panel.start()
            self.assertEqual(link.sent, [
                b'{"version":1,"seq":0,"msg_id":"MOTOR_CHECK_START","t_ms":123,'
                b'"data":{"power_percent":10}}\n',
            ])

            self.rx("MOTOR_CHECK_STATUS", {"state": "RUNNING", "motor_number": 1,
                                            "power_percent": 10.0, "detail": "Motor 1"})
            self.assertEqual(str(panel.abort_button["state"]), "normal")
            panel.abort()
        self.assertEqual(link.sent, [
            b'{"version":1,"seq":0,"msg_id":"MOTOR_CHECK_START","t_ms":123,'
            b'"data":{"power_percent":10}}\n',
            b'{"version":1,"seq":1,"msg_id":"MOTOR_CHECK_ABORT","t_ms":123,"data":{}}\n',
        ])

    def test_usb_motor_check_fails_closed_for_unadvertised_or_invalid_capabilities(self):
        panel = next(p for p in self.app.panels if isinstance(p, MotorTestPanel))
        link = FakeByteLink()
        self.app.sock, self.app.connected = link, True
        self.app.transport_var.set("USB Cable / Serial TMTC")

        invalid_contracts = (
            caps_payload(device="SIMULATOR", commands=["MOTOR_CHECK_START", "MOTOR_CHECK_ABORT"],
                         limits={"motor_check_power_percent": [1, 30]}),
            caps_payload(device="CUBE", commands=["MOTOR_CHECK_START"],
                         limits={"motor_check_power_percent": [1, 30]}),
            caps_payload(device="CUBE", commands=["MOTOR_CHECK_START", "MOTOR_CHECK_ABORT"],
                         limits={"motor_check_power_percent": [0, 30]}),
        )
        for payload in invalid_contracts:
            self.rx("CAPABILITIES", payload)
            panel.refresh()
            self.assertEqual(str(panel.start_button["state"]), "disabled")
            panel.start()
            self.assertEqual(link.sent, [])

        # A malformed discovery response does not replace UNKNOWN with permission.
        previous_caps = self.app.caps
        self.rx("CAPABILITIES", {"device": "CUBE"})
        self.assertIs(self.app.caps, previous_caps)
        panel.refresh()
        self.assertEqual(str(panel.start_button["state"]), "disabled")
        self.assertEqual(link.sent, [])

    def test_usb_diagnostics_stays_receive_only_even_with_motor_capabilities(self):
        panel = next(p for p in self.app.panels if isinstance(p, MotorTestPanel))
        link = FakeByteLink()
        self.app.sock, self.app.connected = link, True
        self.app.transport_var.set("USB Cable / cubo diagnostics")
        self.rx("CAPABILITIES", caps_payload(
            device="CUBE", commands=["MOTOR_CHECK_START", "MOTOR_CHECK_ABORT"],
            limits={"motor_check_power_percent": [1, 30]}))

        panel.refresh()
        self.assertEqual(str(panel.start_button["state"]), "disabled")
        self.assertIsNone(self.app.command("MOTOR_CHECK_START", {"power_percent": 10.0}, quiet=True))
        self.assertIsNone(self.app.command("MOTOR_CHECK_ABORT", {}, quiet=True))
        self.assertEqual(link.sent, [])

    def test_no_simulation_buttons_or_simulator_only_wording_remain(self):
        texts = widget_texts(self.app)
        for banned in ("PLACE POINT", "CLEAR POINT", "RESET SIMULATION", "SIMULATOR"):
            self.assertFalse([t for t in texts if banned in t], banned)
        self.assertTrue([t for t in texts if "TURN BY" in t])
        self.assertTrue([t for t in texts if "RETURN TO ZERO" in t])


class PresetUiTests(AppCase):
    def setUp(self):
        super().setUp()
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.app.presets_path = pathlib.Path(tmp.name) / "presets.json"
        self.app.reload_user_presets()
        self.tuning = next(p for p in self.app.panels if isinstance(p, TuningPanel))

    def ask(self, name):
        patcher = mock.patch(
            "Ground_Station.ground_station.features.pid.ground_station_controller.simpledialog.askstring",
            return_value=name)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_save_preset_stores_the_slider_values_and_lists_it(self):
        self.app.gain_vars["kp_nm_rad"].set(.2)
        self.ask("MY PRESET")
        self.app.save_preset_from_ui()
        self.assertEqual([p.name for p in self.app.user_presets], ["MY PRESET"])
        self.assertEqual(self.app.user_presets[0].gains["kp_nm_rad"], .2)
        self.assertIn("MY PRESET", self.tuning.preset_buttons)
        self.assertEqual(self.app.presets_path.exists(), True)

    def test_applying_a_user_preset_moves_the_sliders(self):
        self.app.gain_vars["kp_nm_rad"].set(.2)
        self.ask("MY PRESET")
        self.app.save_preset_from_ui()
        self.app.apply_preset("AGGRESSIVE")
        self.assertAlmostEqual(self.app.gain_vars["kp_nm_rad"].get(), .5)
        self.app.apply_preset("MY PRESET")
        self.assertAlmostEqual(self.app.gain_vars["kp_nm_rad"].get(), .2)

    def test_a_bad_name_shows_an_error_and_saves_nothing(self):
        self.ask("BALANCED")
        self.app.save_preset_from_ui()
        self.box.showerror.assert_called_once()
        self.assertEqual(self.app.user_presets, [])
        self.assertFalse(self.app.presets_path.exists())

    def test_cancelling_the_name_dialog_does_nothing(self):
        self.ask(None)
        self.app.save_preset_from_ui()
        self.assertEqual(self.app.user_presets, [])


if __name__ == "__main__":
    unittest.main()
