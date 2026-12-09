"""Opt-in loopback tests for the simulator's separate local graphical view."""
import json
import os
import socket
import threading
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from Simulator.dashboard import Dashboard, DashboardState
from Simulator.endpoint import SimulatorEndpoint
from Simulator.fixtures import FixtureScenario
from Simulator.server import SimulatorServer


@unittest.skipUnless(os.environ.get("ADCS_NETWORK_TESTS") == "1",
                     "set ADCS_NETWORK_TESTS=1 for local diagnostic HTTP checks")
class DashboardNetworkTests(unittest.TestCase):
    def setUp(self):
        self.state = DashboardState()
        self.endpoint = SimulatorEndpoint(FixtureScenario("unavailable"))
        self.server = SimulatorServer(self.endpoint, port=0, diagnostics=self.state)
        self.stop = threading.Event()
        self.errors = []
        self.server.start()
        def run():
            try:
                self.server.serve(self.stop)
            except BaseException as error:
                self.errors.append(error)
        self.worker = threading.Thread(target=run, daemon=True)
        self.worker.start()
        self.dashboard = Dashboard(self.state, port=0)
        self.url = self.dashboard.start()

    def tearDown(self):
        self.dashboard.close()
        self.stop.set()
        self.worker.join(timeout=3)
        self.assertFalse(self.worker.is_alive())
        self.assertEqual(self.errors, [])

    def get(self, route="api/state"):
        with urlopen(self.url + route, timeout=2) as response:
            return response.status, response.headers, response.read()

    def wait_state(self, predicate=lambda data: data.get("running")):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            data = json.loads(self.get()[2])
            if predicate(data):
                return data
            time.sleep(.02)
        self.fail("diagnostic state did not update")

    def test_page_assets_and_state_are_local_and_available(self):
        data = self.wait_state()
        self.assertFalse(data["attitude"]["usable"])
        self.assertIsNone(data["attitude"]["yaw_rad"])
        for route, content_type in (("", "text/html"), ("dashboard.css", "text/css"),
                                    ("dashboard.js", "text/javascript")):
            with self.subTest(route=route):
                status, headers, body = self.get(route)
                self.assertEqual(status, 200)
                self.assertIn(content_type, headers["Content-Type"])
                self.assertGreater(len(body), 100)
        self.assertTrue(self.url.startswith("http://127.0.0.1:"))

    def test_inspection_and_rejected_post_do_not_consume_gs_slot_or_wire_sequence(self):
        for _ in range(10):
            self.wait_state()
        with self.assertRaises(HTTPError) as captured:
            urlopen(Request(self.url + "api/state", data=b'{"reset":true}',
                            method="POST"), timeout=2)
        self.assertEqual(captured.exception.code, 405)
        view = self.wait_state()
        self.assertFalse(view["link"]["connected"])
        self.assertEqual(self.endpoint.next_seq, 0)
        with socket.create_connection(self.server.address, timeout=2) as client:
            client.sendall(b'{"version":1,"seq":7,"msg_id":"GET_STATUS","t_ms":0,"data":{}}\n')
            with client.makefile("rb") as reader:
                ack = json.loads(reader.readline())
                status = json.loads(reader.readline())
            self.assertEqual(ack["data"], {"ref_seq": 7, "accepted": True})
            self.assertEqual(status["data"]["mode"], "STANDBY")
            self.assertTrue(self.wait_state(
                lambda data: data.get("link", {}).get("connected"))["link"]["connected"])

    def test_current_zero_and_unavailable_states_are_distinguished(self):
        self.endpoint.scenario = FixtureScenario("static")
        data = self.wait_state(lambda data: data.get("attitude", {}).get("usable"))
        self.assertEqual(data["attitude"]["yaw_rad"], 0.0)
        self.endpoint.scenario = FixtureScenario("unavailable")
        data = self.wait_state(lambda data: data.get("attitude", {}).get("check") == "Unavailable")
        self.assertIsNone(data["attitude"]["yaw_rad"])

    def test_unlisted_routes_do_not_expose_source_files(self):
        for route in ("fixtures.py", "../server.py", "api/control", "api/state?reset=1"):
            with self.subTest(route=route), self.assertRaises(HTTPError) as captured:
                self.get(route)
            self.assertEqual(captured.exception.code, 404)
