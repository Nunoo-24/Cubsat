"""Simulator-only scene control (point, reset): never part of the TMTC protocol."""
import json
import os
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from Simulator.dashboard import Dashboard, DashboardState
from Simulator.pointing3d import ThreeAxisTrackingScenario
from Simulator.scenario_input import InputError, ScenarioInbox
from Simulator.server import parse_scene_point
from test_control_commands import run


class SceneMethodTests(unittest.TestCase):
    def test_scene_place_point_makes_the_cube_hold_and_the_camera_sees_it(self):
        m = ThreeAxisTrackingScenario()
        m.scene_place_point(0., 0.)
        self.assertEqual(m.control_status()["mode"], "HOLD")
        run(m, 1)
        self.assertIsNotNone(m.camera_data()["point"])

    def test_scene_place_point_validates_ranges(self):
        m = ThreeAxisTrackingScenario()
        for az, el in ((181, 0), (0, 91), (float("nan"), 0)):
            with self.subTest(az=az, el=el), self.assertRaises(ValueError):
                m.scene_place_point(az, el)

    def test_scene_clear_while_locked_holds(self):
        m = ThreeAxisTrackingScenario()
        m.scene_place_point(30., 0.)
        m.apply_command("SEARCH_START", {"pattern": "YAW_CIRCLE"})
        run(m, 4)
        self.assertEqual(m._cmd_mode, "LOCKED")
        m.scene_clear_point()
        self.assertEqual((m._cmd_mode, m._target), ("HOLD", None))

    def test_scene_reset_returns_to_external_and_keeps_gains(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("SET_CONTROL_GAINS", {"kp_nm_rad": .2})
        m.scene_place_point(30., 0.)
        m.scene_reset()
        self.assertEqual(m.control_status()["mode"], "EXTERNAL")
        self.assertEqual(m.controller.kp_nm_rad, .2)
        self.assertIsNone(m._target)


class SceneInboxTests(unittest.TestCase):
    def test_actions_are_validated(self):
        inbox = ScenarioInbox(scene_enabled=True)
        self.assertTrue(inbox.submit("scene_point", {"azimuth_deg": 10, "elevation_deg": -5})["accepted"])
        self.assertTrue(inbox.submit("scene_clear", {})["accepted"])
        self.assertTrue(inbox.submit("scene_reset", {})["accepted"])
        for action, data in (("scene_point", {"azimuth_deg": 200, "elevation_deg": 0}),
                             ("scene_point", {"azimuth_deg": float("nan"), "elevation_deg": 0}),
                             ("scene_point", {"azimuth_deg": 0}), ("scene_point", {"azimuth_deg": True, "elevation_deg": 0}),
                             ("scene_clear", {"x": 1}), ("scene_reset", {"x": 1})):
            with self.subTest(action=action, data=data), self.assertRaises(InputError):
                inbox.submit(action, data)
        self.assertEqual([e.kind for e in inbox.drain()], ["scene_point", "scene_clear", "scene_reset"])

    def test_disabled_inbox_answers_404(self):
        with self.assertRaises(InputError) as ctx:
            ScenarioInbox().submit("scene_clear", {})
        self.assertEqual(ctx.exception.status, 404)

    def test_scene_events_apply_in_commanded_mode(self):
        inbox = ScenarioInbox(scene_enabled=True, clock_ns=lambda: 0)   # events are due immediately
        m = ThreeAxisTrackingScenario()
        m.apply_command("POINT_AT", {"azimuth_deg": 60., "elevation_deg": 0.})
        inbox.submit("scene_point", {"azimuth_deg": 10, "elevation_deg": 0})
        m.enqueue(inbox.drain(), process_origin_ns=0)
        run(m, 1)
        self.assertIsNotNone(m._target)
        self.assertEqual(m.control_status()["mode"], "POINT")

    def test_scene_reset_event_resets_the_plant_after_the_step(self):
        inbox = ScenarioInbox(scene_enabled=True, clock_ns=lambda: 0)
        m = ThreeAxisTrackingScenario()
        m.apply_command("POINT_AT", {"azimuth_deg": 60., "elevation_deg": 0.})
        run(m, 2)
        inbox.submit("scene_reset", {})
        m.enqueue(inbox.drain(), process_origin_ns=0)
        run(m, 1)
        self.assertEqual(m.control_status()["mode"], "EXTERNAL")
        self.assertLess(m.time_us, 1_000_000)
        run(m, 1)                                    # keeps stepping normally afterwards


class SceneFlagTests(unittest.TestCase):
    def test_scene_point_flag_parses(self):
        self.assertEqual(parse_scene_point("120,10"), (120.0, 10.0))
        for bad in ("x", "200,0", "0,91", "1,2,3", "nan,0"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                parse_scene_point(bad)


@unittest.skipUnless(os.environ.get("ADCS_NETWORK_TESTS") == "1", "set ADCS_NETWORK_TESTS=1")
class SceneRouteTests(unittest.TestCase):
    def make(self, scene_enabled):
        self.inbox = ScenarioInbox(scene_enabled=scene_enabled)
        self.dashboard = Dashboard(DashboardState(), port=0, scenario_input=self.inbox)
        self.url = self.dashboard.start()
        self.addCleanup(self.dashboard.close)

    def post(self, route, data, **headers):
        req = Request(self.url + route, data=json.dumps(data).encode(),
                      headers={"Origin": self.url[:-1], "Content-Type": "application/json", **headers})
        with urlopen(req, timeout=2) as response:
            return response.status

    def test_routes_accept_valid_bodies(self):
        self.make(True)
        self.assertEqual(self.post("api/scene/point", {"azimuth_deg": 120, "elevation_deg": 5}), 202)
        self.assertEqual(self.post("api/scene/clear", {}), 202)
        self.assertEqual(self.post("api/scene/reset", {}), 202)
        self.assertEqual(len(self.inbox.drain()), 3)

    def test_same_origin_and_validation_apply(self):
        self.make(True)
        with self.assertRaises(HTTPError) as ctx:
            self.post("api/scene/point", {"azimuth_deg": 0, "elevation_deg": 0}, Origin="https://other.invalid")
        self.assertEqual(ctx.exception.code, 403)
        with self.assertRaises(HTTPError) as ctx:
            self.post("api/scene/point", {"azimuth_deg": 500, "elevation_deg": 0})
        self.assertEqual(ctx.exception.code, 400)

    def test_disabled_scene_is_404(self):
        self.make(False)
        with self.assertRaises(HTTPError) as ctx:
            self.post("api/scene/clear", {})
        self.assertEqual(ctx.exception.code, 404)


if __name__ == "__main__":
    unittest.main()
