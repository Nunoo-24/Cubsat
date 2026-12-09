"""Read-only diagnostic snapshots must not become simulator inputs."""
from dataclasses import replace
import json
import unittest

from Simulator.dashboard import DashboardState, capture_state
from Simulator.endpoint import SimulatorEndpoint
from Simulator.fixtures import FixtureScenario


class DashboardSnapshotTests(unittest.TestCase):
    def test_snapshot_reads_neither_step_scenario_nor_consume_sender_sequence(self):
        scenario = FixtureScenario()
        endpoint = SimulatorEndpoint(scenario)
        original = scenario.snapshot()
        for _ in range(100):
            data = capture_state(endpoint, uptime_us=100_000, address=("127.0.0.1", 5000))
            self.assertFalse(data["link"]["connected"])
            self.assertEqual(data["link"]["next_seq"], 0)
        self.assertIs(scenario.snapshot(), original)
        self.assertEqual(scenario.time_us, 0)

    def test_unusable_samples_are_null_not_storage_zeros_or_nan(self):
        scenario = FixtureScenario("static")
        endpoint = SimulatorEndpoint(scenario)
        original = scenario.snapshot()
        for sample, expected in (
            (None, "Unavailable"),
            (replace(original, validity="Unavailable"), "Unavailable"),
            (replace(original, yaw_rad=float("nan")), "InvalidData"),
            (replace(original, timestamp_us=1), "FutureTimestamp"),
            (replace(original, epoch=99), "ClockMismatch"),
        ):
            with self.subTest(expected=expected):
                scenario._sample = sample
                data = capture_state(endpoint, uptime_us=0, address=("127.0.0.1", 5000))
                self.assertEqual(data["attitude"]["check"], expected)
                self.assertFalse(data["attitude"]["usable"])
                self.assertIsNone(data["attitude"]["yaw_rad"])
                self.assertIsNone(data["attitude"]["body_yaw_rate_rad_s"])
                json.dumps(data, allow_nan=False)

    def test_zero_is_usable_and_published_bytes_are_immutable(self):
        endpoint = SimulatorEndpoint(FixtureScenario("static"))
        data = capture_state(endpoint, uptime_us=1000, address=("127.0.0.1", 5000))
        self.assertTrue(data["attitude"]["usable"])
        self.assertEqual(data["attitude"]["yaw_rad"], 0.0)
        store = DashboardState()
        store.publish(data)
        first = store.read()
        data["attitude"]["yaw_rad"] = 2.0
        self.assertIs(store.read(), first)
        self.assertEqual(json.loads(store.read())["attitude"]["yaw_rad"], 0.0)

    def test_diagnostic_link_fields_do_not_appear_in_wire_attitude(self):
        endpoint = SimulatorEndpoint(FixtureScenario("static"))
        view = capture_state(endpoint, uptime_us=0, address=("127.0.0.1", 5000),
                             connected=True, pending_bytes=123)
        self.assertTrue(view["link"]["connected"])
        self.assertEqual(view["link"]["pending_bytes"], 123)
        wire = json.loads(endpoint.attitude(t_ms=0)[0])
        self.assertEqual(set(wire["data"]), {"yaw_rad", "yaw_rate_rad_s"})
        self.assertEqual(wire["seq"], 0)
