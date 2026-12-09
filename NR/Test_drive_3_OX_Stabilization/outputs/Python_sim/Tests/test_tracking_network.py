"""Opt-in real local scenario-input/TCP/HTTP tests; no real webcam."""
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
from Simulator.scenario_input import ScenarioInbox
from Simulator.server import SimulatorServer
from Simulator.tracking import TrackingScenario


@unittest.skipUnless(os.environ.get("ADCS_NETWORK_TESTS") == "1", "set ADCS_NETWORK_TESTS=1")
class TrackingNetworkTests(unittest.TestCase):
    model_factory = staticmethod(TrackingScenario)

    def setUp(self):
        self.inbox = ScenarioInbox()
        self.endpoint = SimulatorEndpoint(self.model_factory())
        self.view = DashboardState()
        self.server = SimulatorServer(self.endpoint, port=0, diagnostics=self.view, scenario_input=self.inbox)
        self.server.start()
        self.stop = threading.Event(); self.errors = []
        def serve():
            try: self.server.serve(self.stop)
            except BaseException as error: self.errors.append(error)
        self.thread = threading.Thread(target=serve, daemon=True); self.thread.start()
        self.dashboard = Dashboard(self.view, port=0, scenario_input=self.inbox)
        self.url = self.dashboard.start()

    def tearDown(self):
        self.dashboard.close(); self.stop.set(); self.thread.join(3)
        self.assertFalse(self.thread.is_alive()); self.assertEqual(self.errors, [])

    def request(self, route, data=None, **headers):
        req = Request(self.url+route, data=None if data is None else json.dumps(data).encode(),
                      headers={"Origin": self.url[:-1], "Content-Type": "application/json", **headers})
        with urlopen(req, timeout=2) as response: return response.status, response.read()

    def wait(self, predicate):
        end = time.monotonic()+2
        while time.monotonic() < end:
            data = json.loads(self.request("api/state")[1])
            if data.get("running") and predicate(data): return data
            time.sleep(.01)
        self.fail("state did not reach expected condition")

    def start(self):
        status, body = self.request("api/scenario/session", dict(source="replay", hfov_deg=60,
            center_fraction=.5, sign=-1, feedback="reference"))
        self.assertEqual(status, 202)
        return json.loads(body)["session"]

    def frame(self, session):
        return dict(session=session, seq=0, capture_ms=1, age_ms=0, width=320, height=240,
                    point={"x_px": 250, "y_px": 120, "confidence": .8})

    def test_scenario_input_causes_physics_and_same_truth_reaches_tcp(self):
        session = self.start()
        self.request("api/scenario/frame", self.frame(session))
        data = self.wait(lambda d: d["attitude"]["yaw_rad"] < -.0001)
        self.assertFalse(data["link"]["connected"])
        self.assertEqual(self.endpoint.next_seq, 0)
        self.assertLess(data["tracking"]["target_world_rad"], 0)
        torques = data["dynamics"].get("motor_torque_nm", [data["dynamics"].get("applied_motor_torque_nm", 0)])
        self.assertTrue(all(abs(t) <= .01 for t in torques))
        with socket.create_connection(self.server.address, timeout=2) as client:
            client.sendall(b'{"version":1,"seq":7,"msg_id":"GET_STATUS","t_ms":0,"data":{}}\n')
            reader = client.makefile("rb")
            frames = [json.loads(reader.readline()) for _ in range(3)]
            self.assertEqual([f["msg_id"] for f in frames], ["ACK", "SYSTEM_STATUS", "ATTITUDE_DATA"])
            attitude = frames[2]["data"]
            self.assertEqual(set(attitude), {"yaw_rad", "yaw_rate_rad_s"})
            self.assertLess(attitude["yaw_rad"], 0.)
            reader.close()

    def test_stop_releases_input_and_reports_hold(self):
        session = self.start(); self.request("api/scenario/frame", self.frame(session))
        old = self.wait(lambda d: d["tracking"]["target_world_rad"] is not None)
        self.request("api/scenario/stop", {"session": session})
        held = self.wait(lambda d: "Stopped" in d["tracking"]["state"])
        self.assertEqual(held["tracking"]["target_world_rad"], old["tracking"]["target_world_rad"])
        with self.assertRaises(HTTPError) as exc: self.request("api/scenario/frame", self.frame(session))
        self.assertEqual(exc.exception.code, 409)

    def test_cross_origin_wrong_content_type_and_large_bodies_are_rejected(self):
        for route, data, headers, code in (
            ("api/scenario/session", {}, {"Origin":"https://other.invalid"}, 403),
            ("api/scenario/session", {}, {"Content-Type":"text/plain"}, 415),
            ("api/scenario/session", {"padding":"x"*5000}, {}, 413),
            ("api/state", {}, {}, 405),
            ("api/scenario/reset", {}, {}, 405)):
            with self.subTest(route=route, code=code):
                with self.assertRaises(HTTPError) as exc:
                    self.request(route, data, **headers)
                self.assertEqual(exc.exception.code, code)
        self.assertEqual(self.endpoint.next_seq, 0)

    def test_invalid_and_nonfinite_frame_cannot_change_target(self):
        session = self.start()
        for point in ({"x_px": float("nan"), "y_px": 120, "confidence": .8},
                      {"x_px": 1000, "y_px": 120, "confidence": .8}):
            data = self.frame(session); data["point"] = point
            with self.assertRaises(HTTPError) as exc: self.request("api/scenario/frame", data)
            self.assertEqual(exc.exception.code, 400)
        data = self.wait(lambda d: d["tracking"]["session"] is not None)
        self.assertIsNone(data["tracking"]["target_world_rad"])

    def test_new_assets_and_existing_diagnostic_routes_remain_available(self):
        for path in ("", "dashboard.js", "dashboard.css", "point-detector.js", "webcam.js"):
            self.assertEqual(self.request(path)[0], 200)
        self.assertIn(b"THREE-WHEEL DEMO", self.request("")[1])
        self.assertEqual(self.endpoint.next_seq, 0)


if __name__ == "__main__": unittest.main()
