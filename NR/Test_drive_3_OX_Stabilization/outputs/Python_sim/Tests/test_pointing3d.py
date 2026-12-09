"""Full physical pose -> two-angle visual demo -> motor allocation -> plant."""
import json
import math
import unittest
import io
import socket
from contextlib import redirect_stderr

from Simulator.dynamics.three_axis import InitialState3D, quaternion_from_euler, rotate_vector
from Simulator.dashboard import capture_state
from Simulator.endpoint import SimulatorEndpoint, SequenceExhausted
from Simulator.server import main
from Simulator.tracking import DemoController
from Simulator.pointing3d import (ThreeAxisTrackingScenario, attitude_error_body, angular_distance,
    limit_attitude, ray_from_pixel, render_virtual_point)
from Simulator.vision import detect_point
from Shared.python.tmtc_protocol import MAX_WIRE_INTEGER, create_message, encode_message, validate_attitude_3d
from test_tracking import Rig, SESSION
import test_tracking_network as network_tests


class Rig3D(Rig):
    def __init__(self, **kwargs):
        super().__init__()
        self.model = ThreeAxisTrackingScenario(**kwargs)

    def frame(self, x=240., y=120., *, available=True):
        data = dict(session=1, seq=self.seq, capture_ms=self.model.time_us/1000+1,
            age_ms=0., width=320, height=240,
            point={"x_px": x, "y_px": y, "confidence": .8} if available else None)
        self.seq += 1
        return self.submit("frame", data)


class Pointing3DTests(unittest.TestCase):
    def test_horizontal_vertical_and_diagonal_targets_drive_physical_axes_and_converge(self):
        for x, y, moving_axes in ((240, 119.5, (2,)), (159.5, 50, (1,)), (240, 50, (1, 2))):
            with self.subTest(x=x, y=y):
                rig = Rig3D(); rig.start(); rig.frame(x, y)
                rig.model.step(100_000)
                truth = rig.model.ground_truth()
                for axis in moving_axes:
                    self.assertGreater(abs(truth.body_rate_rad_s[axis]), 1e-4)
                    self.assertGreater(abs(truth.wheel_speed_relative_rad_s[axis]), 1e-4)
                self.assertNotEqual(truth.quaternion_wxyz, (1., 0., 0., 0.))
                rig.model.step(10_000_000)
                self.assertLess(rig.model.diagnostics()["target_error_rad"], .004)
                self.assertAlmostEqual(math.hypot(*rig.model.ground_truth().quaternion_wxyz), 1., places=12)

    def test_roll_uses_world_up_ideal_state_and_is_not_camera_observability(self):
        rig = Rig3D(initial_state=InitialState3D(quaternion_from_euler(.4, 0, 0)))
        rig.start(); rig.frame(159.5, 119.5)
        rig.model.step(300_000)
        self.assertGreater(abs(rig.model.ground_truth().wheel_speed_relative_rad_s[0]), .01)
        rig.model.step(10_000_000)
        self.assertLess(abs(rig.model.ground_truth().roll_rad), .003)
        self.assertIn("not observed by point", rig.model.diagnostics()["roll_reference"])

    def test_momentum_balance_and_bounded_motor_torques_with_coupled_initial_motion(self):
        rig = Rig3D(initial_state=InitialState3D(body_rate_rad_s=(.2, -.15, .1)))
        initial = rig.model.ground_truth().angular_momentum_world_kg_m2_rad_s
        rig.start(); rig.frame(240, 80)
        for _ in range(100):
            rig.model.step(20_000)
            self.assertTrue(all(abs(t) <= .01 for t in rig.model.applied_torques().motor_torque_nm))
        truth = rig.model.ground_truth()
        for actual, expected in zip(truth.angular_momentum_world_kg_m2_rad_s, initial):
            self.assertAlmostEqual(actual, expected, delta=2e-10)

    def test_virtual_camera_responds_to_pitch_yaw_and_roll_and_closes_both_errors(self):
        config = SESSION
        direction = ray_from_pixel(220, 60, 320, 240, config)
        frame = render_virtual_point(direction, (1., 0., 0., 0.))
        before = detect_point(frame, 160, 120)
        rolled = detect_point(render_virtual_point(direction, quaternion_from_euler(.5, 0, 0)), 160, 120)
        self.assertNotAlmostEqual(before.x_px, rolled.x_px, places=1)
        self.assertNotAlmostEqual(before.y_px, rolled.y_px, places=1)
        rig = Rig3D(); rig.start(feedback="virtual"); rig.frame(240, 70)
        rig.model.step(10_000_000)
        diag = rig.model.diagnostics()
        self.assertLess(diag["target_error_rad"], .012)
        v = diag["virtual_camera"]
        self.assertTrue(v["usable"])
        recovered = rotate_vector(v["quaternion_at_capture_wxyz"], v["direction_body"])
        self.assertLess(angular_distance(recovered, diag["target_direction_world"]), .012)

    def test_lost_stale_and_reacquired_target_preserve_world_direction_and_limit_quaternion_reference(self):
        rig = Rig3D(); rig.start(); rig.frame(250, 60); rig.model.step(300_000)
        self.assertIn("Stale", rig.model.diagnostics()["state"])
        target = rig.model.diagnostics()["target_direction_world"]
        rig.frame(available=False); rig.model.step(2_000_000)
        self.assertEqual(rig.model.diagnostics()["target_direction_world"], target)
        self.assertIn("Lost", rig.model.diagnostics()["state"])
        reference = rig.model.diagnostics()["reference_quaternion_wxyz"]
        rig.frame(60, 180); rig.model.step(10_000)
        new_reference = rig.model.diagnostics()["reference_quaternion_wxyz"]
        self.assertLessEqual(math.hypot(*attitude_error_body(reference, new_reference)), math.radians(.3)+1e-10)

    def test_quaternion_reference_crosses_wrap_without_long_rotation_and_handles_antipodes(self):
        a, b = quaternion_from_euler(0, 0, math.radians(179)), quaternion_from_euler(0, 0, math.radians(-179))
        error = attitude_error_body(a, b)
        self.assertAlmostEqual(error[2], math.radians(2))
        limited = limit_attitude(a, b, math.radians(.5))
        self.assertAlmostEqual(math.hypot(*attitude_error_body(a, limited)), math.radians(.5), places=10)
        self.assertLess(math.hypot(*attitude_error_body(a, tuple(-v for v in a))), 1e-10)

    def test_soft_wheel_guard_reports_exceedance_without_clipping_physical_state(self):
        rig = Rig3D(initial_state=InitialState3D(quaternion_from_euler(.3, 0, 0),
            (.01, -.02, .03), (1.01, 0., 0.)), controller=DemoController(max_wheel_relative_rad_s=1.))
        initial = rig.model.ground_truth().angular_momentum_world_kg_m2_rad_s
        rig.start(); rig.frame(159.5,119.5);rig.model.step(1000)
        diag = rig.model.diagnostics()
        self.assertTrue(diag["wheel_limited"])
        self.assertTrue(diag["wheel_limit_exceeded"])
        self.assertGreater(rig.model.ground_truth().wheel_speed_relative_rad_s[0], 1.)
        self.assertEqual(rig.model.applied_torques().motor_torque_nm[0], 0.)
        for actual, expected in zip(rig.model.ground_truth().angular_momentum_world_kg_m2_rad_s, initial):
            self.assertAlmostEqual(actual, expected, delta=1e-12)

    def test_invalid_or_inapplicable_cli_configuration_is_rejected_before_sockets(self):
        for args in (["--profile","sine","--pitch-deg","10"],
                     ["--profile","webcam3d","--tracking-max-torque-nm","nan"],
                     ["--profile","webcam3d","--body-inertia-kg-m2",".04"],
                     ["--profile","webcam3d","--dropout-start-s","2"],
                     ["--profile","webcam3d","--plant-substep-us","2000"]):
            with self.subTest(args=args), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as result:
                main(args)
            self.assertEqual(result.exception.code, 2)

    def test_diagnostics_reset_atomic_invalid_steps_and_legacy_singularity(self):
        rig = Rig3D(initial_state=InitialState3D(quaternion_from_euler(0, math.pi/2, 0)))
        endpoint = SimulatorEndpoint(rig.model)
        frames = [json.loads(frame) for frame in endpoint.attitude(0)]
        self.assertEqual([f["msg_id"] for f in frames], ["ATTITUDE_3D_DATA"])
        view = capture_state(endpoint, uptime_us=0, address=("127.0.0.1",5000))
        json.dumps(view, allow_nan=False)
        self.assertFalse(view["attitude"]["usable"])
        self.assertEqual(view["dynamics"]["dimensions"], 3)
        truth = rig.model.ground_truth()
        for dt in (0, -1, True):
            with self.assertRaises(ValueError): rig.model.step(dt)
            self.assertEqual(rig.model.ground_truth(), truth)
        rig.model.step(1000); rig.model.reset()
        self.assertEqual(rig.model.time_us, 0)
        self.assertEqual(rig.model.epoch, truth.epoch+1)


class Wire3DTests(unittest.TestCase):
    def test_full_pose_and_legacy_projection_are_atomic_distinct_finite_payloads(self):
        model = ThreeAxisTrackingScenario(initial_state=InitialState3D(quaternion_from_euler(.2,.3,.4), (.1,.2,.3)))
        endpoint = SimulatorEndpoint(model)
        frames = endpoint.attitude(1)
        decoded = [json.loads(f) for f in frames]
        self.assertEqual([f["msg_id"] for f in decoded], ["ATTITUDE_DATA", "ATTITUDE_3D_DATA"])
        self.assertEqual([f["seq"] for f in decoded], [0, 1])
        self.assertEqual(set(decoded[0]["data"]), {"yaw_rad", "yaw_rate_rad_s"})
        self.assertNotAlmostEqual(decoded[0]["data"]["yaw_rate_rad_s"], .3)
        validate_attitude_3d(decoded[1]["data"])
        self.assertTrue(all(len(frame)-1 <= 1024 for frame in frames))
        endpoint.next_seq = MAX_WIRE_INTEGER
        with self.assertRaises(SequenceExhausted): endpoint.attitude(2)
        self.assertTrue(endpoint.exhausted)

    def test_3d_response_in_command_direction_closes_without_ack(self):
        endpoint = SimulatorEndpoint(ThreeAxisTrackingScenario())
        session = endpoint.new_session(0)
        result = session.receive(encode_message(create_message(3,"ATTITUDE_3D_DATA",{},t_ms=0)), t_ms=1, uptime_us=1)
        self.assertTrue(result.close); self.assertEqual(result.frames, ())
        self.assertEqual(endpoint.next_seq, 0)

    def test_invalid_payload_shapes_nonfinite_boolean_norm_and_extra_keys(self):
        valid = ThreeAxisTrackingScenario().attitude_3d()
        mutations = [dict(valid, quaternion_wxyz=[0,0,0,0]), dict(valid, body_rate_rad_s=[0,0]),
            dict(valid, body_rate_rad_s=[0,False,0]), dict(valid, body_rate_rad_s=[0,float("nan"),0]),
            dict(valid, body_rate_rad_s=[0,float("inf"),0]), dict(valid, extra=0)]
        for payload in mutations:
            with self.subTest(payload=payload), self.assertRaises(ValueError): validate_attitude_3d(payload)


class Tracking3DNetworkTests(network_tests.TrackingNetworkTests):
    model_factory = staticmethod(ThreeAxisTrackingScenario)

    def test_horizontal_vertical_input_reaches_full_pose_and_additive_wire_message(self):
        session = self.start()
        frame = self.frame(session); frame["point"]["y_px"] = 60
        self.request("api/scenario/frame", frame)
        data = self.wait(lambda d: abs(d["dynamics"]["pitch_rad"]) > .0001)
        self.assertEqual(data["dynamics"]["dimensions"], 3)
        self.assertGreater(data["tracking"]["target_elevation_rad"], 0.)
        self.assertLess(data["dynamics"]["pitch_rad"], 0.)
        self.assertEqual(data["tracking"]["config"]["source"], "replay")
        with socket.create_connection(self.server.address, timeout=2) as client:
            with client.makefile("rb") as reader:
                frames = [json.loads(reader.readline()), json.loads(reader.readline())]
            full = next(frame for frame in frames if frame["msg_id"] == "ATTITUDE_3D_DATA")
            validate_attitude_3d(full["data"])
            self.assertEqual(len(full["data"]["wheel_speed_relative_rad_s"]), 3)
            self.assertLess(full["data"]["body_rate_rad_s"][1], 0.)


if __name__ == "__main__": unittest.main()
