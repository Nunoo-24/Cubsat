"""Physical plant -> scenario -> scheduler -> diagnostics/TMTC verification."""
import json
import io
from contextlib import redirect_stderr
import math
import os
import socket
import subprocess
import sys
import threading
import time
import unittest
from urllib.request import urlopen

from Simulator.dashboard import Dashboard, DashboardState, capture_state
from Simulator.dynamics import AppliedTorques, InitialState, Parameters
from Simulator.endpoint import SimulatorEndpoint
from Simulator.physical import DynamicsScenario
from Simulator.samples import check_sample
from Simulator.server import MAX_PHYSICS_ADVANCE_US, SimulatorServer, main
from Shared.python.tmtc_protocol import create_message, encode_message


def scenario(**kwargs):
    return DynamicsScenario(Parameters(.02, .001), InitialState(0, 0, 0),
                            AppliedTorques(.002), **kwargs)


class PhysicalScenarioTests(unittest.TestCase):
    def test_truth_provenance_and_endpoint_payload_at_known_instant(self):
        model = scenario()
        self.assertEqual(model.snapshot().source, "SimulatedGroundTruth")
        self.assertEqual(check_sample(model.snapshot(), 0, 0), "Usable")
        sample = model.step(1_000_000)
        truth = model.ground_truth()
        self.assertAlmostEqual(sample.yaw_rad, -.05, places=12)
        self.assertAlmostEqual(sample.body_yaw_rate_rad_s, -.1, places=12)
        self.assertAlmostEqual(truth.wheel_speed_relative_rad_s, 2.1, places=11)
        self.assertAlmostEqual(truth.wheel_speed_absolute_rad_s, 2, places=11)
        self.assertAlmostEqual(truth.total_angular_momentum_kg_m2_rad_s, 0, places=14)
        message = json.loads(SimulatorEndpoint(model).attitude(t_ms=999)[0])
        self.assertEqual(set(message["data"]), {"yaw_rad", "yaw_rate_rad_s"})
        self.assertAlmostEqual(message["data"]["yaw_rad"], -.05, places=12)
        self.assertAlmostEqual(message["data"]["yaw_rate_rad_s"], -.1, places=12)

    def test_pulse_boundary_is_split_even_inside_nonmultiple_interval(self):
        pulse = .123457
        model = scenario(motor_torque_duration_us=123457)
        model.step(1_000_000)
        truth = model.ground_truth()
        self.assertAlmostEqual(truth.body_yaw_rate_rad_s, -.1*pulse, places=12)
        expected_angle = -.05*pulse*pulse - .1*pulse*(1-pulse)
        self.assertAlmostEqual(truth.body_yaw_continuous_rad, expected_angle, places=12)
        self.assertAlmostEqual(truth.wheel_speed_absolute_rad_s, 2*pulse, places=12)
        self.assertEqual(model.applied_torques().applied_motor_torque_nm, 0)
        zero = scenario(motor_torque_duration_us=0)
        zero.step(1000)
        self.assertEqual(zero.ground_truth().body_yaw_rate_rad_s, 0)

    def test_exact_pulse_end_and_external_impulse_continue_after_motor_stops(self):
        model = DynamicsScenario(Parameters(.02, .001), InitialState(0, 0, 0),
                                 AppliedTorques(.002, .001), motor_torque_duration_us=100000)
        model.step(100000)
        self.assertEqual(model.applied_torques().applied_motor_torque_nm, 0)
        model.step(900000)
        self.assertAlmostEqual(model.ground_truth().body_yaw_rate_rad_s, .04, places=12)
        self.assertAlmostEqual(model.ground_truth().total_angular_momentum_kg_m2_rad_s,
                               .001, places=14)

    def test_dropout_gates_publication_but_not_physics_or_truth(self):
        model = scenario(dropout_start_us=100000, dropout_duration_us=200000)
        endpoint = SimulatorEndpoint(model)
        model.step(100000)
        self.assertEqual(endpoint.attitude(0), ())
        data = capture_state(endpoint, uptime_us=100000, address=("127.0.0.1", 5000))
        self.assertFalse(data["attitude"]["usable"])
        self.assertIsNone(data["attitude"]["yaw_rad"])
        self.assertAlmostEqual(data["dynamics"]["body_yaw_rate_rad_s"], -.01, places=12)
        model.step(200000)
        self.assertEqual(len(endpoint.attitude(0)), 1)
        self.assertAlmostEqual(model.ground_truth().body_yaw_rate_rad_s, -.03, places=12)

    def test_reset_replays_pulse_and_clears_old_epoch(self):
        model, other = scenario(motor_torque_duration_us=50000), scenario()
        model.step(100000)
        original = model.ground_truth()
        old_sample = model.snapshot()
        model.reset()
        self.assertEqual(model.time_us, 0)
        self.assertEqual(model.epoch, 1)
        self.assertEqual(check_sample(old_sample, 0, model.epoch), "ClockMismatch")
        self.assertEqual(model.applied_torques().applied_motor_torque_nm, .002)
        model.step(100000)
        self.assertEqual(model.ground_truth().body_yaw_continuous_rad,
                         original.body_yaw_continuous_rad)
        self.assertEqual(other.time_us, 0)

    def test_adapter_failure_across_pulse_boundary_is_atomic(self):
        model = DynamicsScenario(Parameters(.02, .001), InitialState(0, 0, 0),
                                 AppliedTorques(.002, 1e306),
                                 motor_torque_duration_us=1000000, max_substep_us=1000000)
        truth, sample = model.ground_truth(), model.snapshot()
        with self.assertRaises(ValueError):
            model.step(3000000)
        self.assertEqual(model.ground_truth(), truth)
        self.assertIs(model.snapshot(), sample)
        for dt in (0, -1, True, .1):
            with self.assertRaises(ValueError):
                model.step(dt)
            self.assertEqual(model.ground_truth(), truth)

    def test_invalid_scenario_configuration_and_cli_rejected_before_listening(self):
        for kwargs in ({"motor_torque_duration_us": -1}, {"motor_torque_duration_us": True},
                       {"dropout_duration_us": 1}):
            with self.assertRaises(ValueError):
                scenario(**kwargs)
        for args in (["--body-inertia-kg-m2", "0"], ["--motor-torque-nm", "nan"],
                     ["--plant-substep-us", "0"], ["--motor-torque-duration-s", "-1"]):
            with self.subTest(args=args), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as result:
                main(["--profile", "dynamics", *args])
            self.assertEqual(result.exception.code, 2)

    def test_diagnostics_reads_preserve_physics_and_sequence(self):
        model = scenario()
        endpoint = SimulatorEndpoint(model)
        truth = model.ground_truth()
        for _ in range(10):
            view = capture_state(endpoint, uptime_us=0, address=("127.0.0.1", 5000))
            json.dumps(view, allow_nan=False)
        self.assertEqual(model.ground_truth(), truth)
        self.assertEqual(endpoint.next_seq, 0)
        self.assertEqual(view["source"], "SimulatedGroundTruth")
        self.assertIn("Hypothetical", view["dynamics"]["parameter_provenance"])


class PhysicalSchedulerTests(unittest.TestCase):
    def setUp(self):
        self.model = scenario(motor_torque_duration_us=123457)
        self.server = SimulatorServer(SimulatorEndpoint(self.model))
        self.addCleanup(self.server.close)

    def test_host_delay_retains_all_integration_intervals_with_bounded_work(self):
        self.server.advance_scenario(1_000_000)
        self.assertEqual(self.model.time_us, MAX_PHYSICS_ADVANCE_US)
        self.assertEqual(self.server.simulation_lag_us, 950000)
        for _ in range(19):
            self.server.advance_scenario(1_000_000)
        reference = scenario(motor_torque_duration_us=123457)
        reference.step(1_000_000)
        self.assertEqual(self.model.time_us, 1_000_000)
        self.assertEqual(self.server.simulation_lag_us, 0)
        self.assertAlmostEqual(self.model.ground_truth().body_yaw_continuous_rad,
                               reference.ground_truth().body_yaw_continuous_rad, places=12)

    def test_reset_reanchors_model_time_without_resetting_wire_sequence(self):
        self.server.advance_scenario(50000)
        self.server.endpoint.attitude(0)
        seq = self.server.endpoint.next_seq
        self.model.reset()
        self.server.advance_scenario(5_000_000)
        self.assertEqual(self.model.time_us, 0)
        self.server.advance_scenario(5_010_000)
        self.assertEqual(self.model.time_us, 10000)
        self.assertEqual(self.server.endpoint.next_seq, seq)

    def test_millisecond_grid_and_fixture_profile_regression(self):
        self.server.advance_scenario(1999)
        self.assertEqual(self.model.time_us, 1000)
        self.server.advance_scenario(1999)
        self.assertEqual(self.model.time_us, 1000)
        from Simulator.fixtures import FixtureScenario
        self.server.endpoint.scenario = FixtureScenario()
        self.server.advance_scenario(2000)
        self.server.advance_scenario(1002000)
        self.assertEqual(self.server.endpoint.scenario.time_us, 1000000)


@unittest.skipUnless(os.environ.get("ADCS_NETWORK_TESTS") == "1",
                     "set ADCS_NETWORK_TESTS=1 for physical HTTP/TCP checks")
class PhysicalNetworkTests(unittest.TestCase):
    def test_real_dashboard_and_tcp_follow_the_same_physical_solution(self):
        model = scenario()
        store = DashboardState()
        server = SimulatorServer(SimulatorEndpoint(model, telemetry_period_us=10000),
                                  port=0, diagnostics=store)
        dashboard = Dashboard(store, port=0)
        stop, errors = threading.Event(), []
        server.start()
        def serve():
            try:
                server.serve(stop)
            except BaseException as error:
                errors.append(error)
        worker = threading.Thread(target=serve, daemon=True)
        worker.start()
        dashboard.start()
        client = None
        try:
            client = socket.create_connection(server.address, timeout=2)
            client.settimeout(2)
            client.sendall(encode_message(create_message(0, "GET_STATUS", {}, t_ms=0)))
            frames, pending = [], b""
            while len([m for m in frames if m["msg_id"] == "ATTITUDE_DATA"]) < 3:
                pending += client.recv(4096)
                while b"\n" in pending:
                    frame, pending = pending.split(b"\n", 1)
                    frames.append(json.loads(frame))
            names = [m["msg_id"] for m in frames]
            self.assertIn("ACK", names)
            self.assertIn("SYSTEM_STATUS", names)
            attitudes = [m["data"] for m in frames if m["msg_id"] == "ATTITUDE_DATA"]
            for sample in attitudes:
                # Eliminate time: theta = -0.05*t^2 and rate = -0.1*t.
                self.assertLess(sample["yaw_rate_rad_s"], 0)
                self.assertAlmostEqual(sample["yaw_rad"],
                                       -5*sample["yaw_rate_rad_s"]**2, places=10)
            deadline = time.monotonic()+2
            while time.monotonic() < deadline:
                with urlopen(dashboard.url+"api/state", timeout=2) as response:
                    view = json.load(response)
                if view.get("simulation_s", 0) >= .1:
                    break
                time.sleep(.01)
            self.assertEqual(view["source"], "SimulatedGroundTruth")
            t = view["simulation_s"]
            self.assertGreaterEqual(t, .1)
            self.assertAlmostEqual(view["attitude"]["yaw_rad"], -.05*t*t, places=10)
            self.assertAlmostEqual(view["dynamics"]["wheel_speed_relative_rad_s"], 2.1*t, places=10)
            self.assertAlmostEqual(view["dynamics"]["total_angular_momentum_kg_m2_rad_s"], 0, places=12)
            self.assertTrue(view["link"]["connected"])
        finally:
            if client:
                client.close()
            dashboard.close()
            stop.set()
            worker.join(timeout=3)
            self.assertFalse(worker.is_alive())
            self.assertEqual(errors, [])

    def test_cli_physical_profile_and_gui_are_connected_end_to_end(self):
        # Reserve two distinct ports while selecting, release before child bind.
        probes = [socket.socket(), socket.socket()]
        try:
            for probe in probes:
                probe.bind(("127.0.0.1", 0))
            port, gui_port = [probe.getsockname()[1] for probe in probes]
        finally:
            for probe in probes:
                probe.close()
        child = subprocess.Popen([
            sys.executable, "-B", "-m", "Simulator", "--profile", "dynamics", "--gui", "--no-browser",
            "--port", str(port), "--gui-port", str(gui_port), "--motor-torque-duration-s", ".05",
        ], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            deadline = time.monotonic()+5
            view = None
            while time.monotonic() < deadline and child.poll() is None:
                try:
                    with urlopen(f"http://127.0.0.1:{gui_port}/api/state", timeout=.5) as response:
                        view = json.load(response)
                    if view.get("simulation_s", 0) > .1:
                        break
                except OSError:
                    pass
                time.sleep(.02)
            self.assertIsNotNone(view, "CLI never published diagnostic state")
            self.assertEqual(view["source"], "SimulatedGroundTruth")
            self.assertGreater(view["simulation_s"], .1)
            self.assertAlmostEqual(view["attitude"]["body_yaw_rate_rad_s"], -.005, places=11)
            self.assertEqual(view["dynamics"]["applied_motor_torque_nm"], 0)
        finally:
            if child.poll() is None:
                child.terminate()
            child.communicate(timeout=3)
