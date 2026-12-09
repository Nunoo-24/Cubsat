"""Real Tk Ground Station and simulator TCP interoperability, no physical device."""
import os
import threading
import time
import unittest
from unittest.mock import patch

from test_ground_station_app import HAVE_TK
from Simulator.endpoint import SimulatorEndpoint
from Simulator.fixtures import FixtureScenario
from Simulator.pointing3d import ThreeAxisTrackingScenario
from Simulator.server import SimulatorServer

if HAVE_TK:
    from Ground_Station.ground_station.ui.main_window import GroundStation
    from Ground_Station.ground_station.protocol import capabilities as K


@unittest.skipUnless(os.environ.get("ADCS_NETWORK_TESTS") == "1" and HAVE_TK,
                     "requires opt-in loopback TCP and a Tk display")
class GroundStationNetworkTests(unittest.TestCase):
    def setUp(self):
        self.app = GroundStation()
        self.app.withdraw()
        self.addCleanup(self.close_app)
        self.dialogs = patch("Ground_Station.ground_station.ui.main_window.messagebox").start()
        patch("Ground_Station.ground_station.application.session_controller.messagebox", self.dialogs).start()
        patch("Ground_Station.ground_station.features.pid.ground_station_controller.messagebox", self.dialogs).start()
        self.addCleanup(patch.stopall)

    def close_app(self):
        self.app.disconnect()
        for callback in self.app.tk.splitlist(self.app.tk.call("after", "info")):
            self.app.after_cancel(callback)
        self.app.destroy()

    def start_server(self, scenario):
        server = SimulatorServer(SimulatorEndpoint(scenario), port=0)
        server.start()
        stop = threading.Event()
        errors = []

        def run():
            try:
                server.serve(stop)
            except BaseException as error:
                errors.append(error)

        thread = threading.Thread(target=run, daemon=True)
        thread.start()

        def cleanup():
            stop.set()
            thread.join(timeout=3)
            self.assertFalse(thread.is_alive())
            self.assertEqual(errors, [])

        self.addCleanup(cleanup)
        self.app.port_var.set(str(server.address[1]))
        return server

    def wait_for(self, predicate, description, seconds=8):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.app.update()
            if predicate():
                return
            time.sleep(0.01)
        self.fail(f"Timed out: {description}")

    def status_query(self):
        seq = self.app.tx_seq
        previous = self.app.status_rx
        self.app.get_status()
        self.wait_for(lambda: self.app.last_ack is not None
                      and self.app.last_ack[:2] == (seq, True)
                      and self.app.status_rx is not None
                      and self.app.status_rx != previous, "GET_STATUS transaction")
        self.assertEqual(self.app.status["mode"], "STANDBY")

    def test_legacy_status_legacy_attitude_dropout_and_reconnection(self):
        scenario = FixtureScenario("static", dropout_start_us=2_000_000,
                                   dropout_duration_us=2_000_000)
        server = self.start_server(scenario)
        self.app.connect()
        self.wait_for(lambda: self.app.connected and not self.app.pending
                      and self.app.availability(self.app.att1d_rx) == "LIVE",
                      "legacy connection and initial attitude")
        self.assertIs(self.app.caps, K.UNKNOWN)
        self.assertFalse(self.app.control_supported)
        self.assertIsNone(self.app.att3d)
        self.assertEqual(self.app.availability(self.app.att3d_rx), "NO DATA")
        self.status_query()
        self.wait_for(lambda: self.app.availability(self.app.att1d_rx) == "STALE",
                      "legacy sample dropout")
        self.status_query()  # status remains available without current attitude
        self.wait_for(lambda: self.app.availability(self.app.att1d_rx) == "LIVE",
                      "legacy sample recovery")
        self.app.disconnect()
        self.assertEqual(self.app.availability(self.app.att1d_rx), "DISCONNECTED")
        self.wait_for(lambda: server.connection is None, "server releases prior session")
        previous_seq = self.app.tx_seq
        self.app.connect()
        self.wait_for(lambda: self.app.connected and not self.app.pending
                      and self.app.availability(self.app.att1d_rx) == "LIVE",
                      "manual reconnection")
        self.assertGreater(self.app.tx_seq, previous_seq)
        self.assertIsNone(self.app.att3d)
        self.status_query()
        self.dialogs.showerror.assert_not_called()

    def test_full_simulator_telemetry_and_capabilities(self):
        self.start_server(ThreeAxisTrackingScenario())
        self.app.connect()
        self.wait_for(lambda: self.app.connected and self.app.caps.device == "SIMULATOR"
                      and self.app.availability(self.app.att3d_rx) == "LIVE"
                      and self.app.availability(self.app.control_rx) == "LIVE"
                      and self.app.availability(self.app.camera_rx) == "LIVE",
                      "full simulator telemetry and discovery")
        self.assertEqual(len(self.app.att3d["wheels"]), 3)
        self.assertTrue(self.app.control_supported)
        self.status_query()
        self.app.disconnect()
        self.assertIs(self.app.caps, K.UNKNOWN)
        self.assertEqual(self.app.availability(self.app.att3d_rx), "DISCONNECTED")
        self.dialogs.showerror.assert_not_called()
