"""Deterministic Yaw-only demo tests. No camera or hardware required."""
import json
import math
import unittest

from Simulator.dashboard import capture_state
from Simulator.dynamics import InitialState
from Simulator.endpoint import SimulatorEndpoint
from Simulator.scenario_input import InputError, MAX_EVENTS, ScenarioInbox
from Simulator.server import SimulatorServer
from Simulator.tracking import DemoController, TrackingScenario
from Simulator.vision import bearing_from_pixel, detect_point, virtual_frame, wrap


SESSION = dict(source="replay", hfov_deg=60., center_fraction=.5, sign=-1, feedback="reference")


class Rig:
    def __init__(self, **kwargs):
        self.origin = 1_000_000_000_000
        self.now = self.origin
        self.inbox = ScenarioInbox(clock_ns=lambda: self.now, session_seed=0)
        self.model = TrackingScenario(**kwargs)
        self.seq = 0

    def submit(self, kind, data):
        self.now = self.origin + self.model.time_us*1000
        result = self.inbox.submit(kind, data)
        self.model.enqueue(self.inbox.drain(), process_origin_ns=self.origin)
        return result

    def start(self, **config):
        return self.submit("session", {**SESSION, **config})

    def frame(self, x=240., *, point=True, **extra):
        data = dict(session=1, seq=self.seq, capture_ms=self.model.time_us/1000+1,
                    age_ms=0., width=320, height=240,
                    point={"x_px": x, "y_px": 120., "confidence": .8} if point else None)
        self.seq += 1
        return self.submit("frame", {**data, **extra})


class VisionTests(unittest.TestCase):
    def test_detector_centroid_blank_ambiguity_and_dark_background(self):
        frame = virtual_frame(.2, 0.)
        point = detect_point(frame, 160, 90)
        self.assertIsNotNone(point)
        self.assertLess(point.x_px, 79.5)
        self.assertAlmostEqual(bearing_from_pixel(point.x_px, 160, 100.), .2, delta=.006)
        self.assertIsNone(detect_point(bytearray([255])*14400, 160, 90))
        self.assertIsNone(detect_point(bytearray(14400), 160, 90))
        for y in range(42, 49):
            for x in range(110, 117): frame[y*160+x] = 0
        self.assertIsNone(detect_point(frame, 160, 90))

    def test_pinhole_sign_center_mirror_choice_and_invalid_mapping(self):
        self.assertEqual(bearing_from_pixel(159.5, 320), 0.)
        self.assertLess(bearing_from_pixel(250, 320), 0.)
        self.assertGreater(bearing_from_pixel(250, 320, sign=1), 0.)
        self.assertAlmostEqual(bearing_from_pixel(100, 320), -bearing_from_pixel(219, 320))
        for kwargs in ({"hfov_deg": float("nan")}, {"sign": True}, {"hfov_deg": 180}, {"center_fraction": 0}):
            with self.assertRaises(ValueError): bearing_from_pixel(100, 320, **kwargs)

    def test_virtual_image_moves_with_body_and_disappears_outside_fov(self):
        far = detect_point(virtual_frame(.3, 0), 160, 90)
        near = detect_point(virtual_frame(.3, .25), 160, 90)
        self.assertGreater(near.x_px, far.x_px)
        self.assertIsNone(detect_point(virtual_frame(math.pi, 0), 160, 90))
        self.assertAlmostEqual(wrap(math.radians(-179)-math.radians(179)), math.radians(2))


class IngressTests(unittest.TestCase):
    def setUp(self):
        self.box = ScenarioInbox(clock_ns=lambda: 1_000_000_000, session_seed=0)

    def frame(self, **extra):
        return dict(session=1, seq=0, capture_ms=100., age_ms=0., width=320, height=240,
                    point={"x_px": 10., "y_px": 120., "confidence": .8}, **extra)

    def test_session_then_capture_mapping_and_detached_immutable_events(self):
        config = dict(SESSION)
        self.assertEqual(self.box.submit("session", config)["session"], 1)
        config["sign"] = 1
        frame = self.frame()
        frame["age_ms"] = 20.
        self.box.submit("frame", frame)
        frame["point"]["x_px"] = 300
        events = self.box.drain()
        self.assertEqual(events[0].data["sign"], -1)
        self.assertEqual(events[1].data["point"]["x_px"], 10.)
        self.assertEqual(events[1].received_ns-events[1].capture_host_ns, 20_000_000)
        self.assertEqual(self.box.drain(), ())

    def test_stale_future_nonfinite_out_of_order_and_old_sessions_are_rejected(self):
        self.box.submit("session", SESSION)
        for key, value in (("age_ms", 251), ("age_ms", -1), ("capture_ms", float("nan")),
                           ("width", True), ("width", 10000), ("seq", 1.0)):
            data = self.frame(); data[key] = value
            with self.subTest(key=key, value=value), self.assertRaises(InputError):
                self.box.submit("frame", data)
        self.box.submit("frame", self.frame())
        with self.assertRaises(InputError): self.box.submit("frame", self.frame())
        self.box.submit("session", SESSION)
        with self.assertRaises(InputError): self.box.submit("frame", self.frame())
        self.box.submit("stop", {"session": 2})
        with self.assertRaises(InputError): self.box.submit("stop", {"session": 2})

    def test_queue_is_bounded_and_invalid_config_cannot_open_session(self):
        for data in ({**SESSION, "sign": 0}, {**SESSION, "source": "upload"},
                     {**SESSION, "feedback": "firmware"}, {**SESSION, "hfov_deg": 0}):
            with self.assertRaises(InputError): self.box.submit("session", data)
        for _ in range(MAX_EVENTS): self.box.submit("session", SESSION)
        with self.assertRaises(InputError) as result: self.box.submit("session", SESSION)
        self.assertEqual(result.exception.status, 429)
        self.assertEqual(len(self.box.drain()), MAX_EVENTS)

    def test_old_browser_session_does_not_attach_to_a_restarted_input_instance(self):
        old = ScenarioInbox(session_seed=10)
        new = ScenarioInbox(session_seed=100)
        old_session = old.submit("session", SESSION)["session"]
        new.submit("session", SESSION)
        frame = self.frame();frame["session"] = old_session
        with self.assertRaises(InputError) as error: new.submit("frame", frame)
        self.assertEqual(error.exception.status, 409)


class ClosedLoopTests(unittest.TestCase):
    def test_body_motion_is_physical_with_correct_sign_and_converges_both_directions(self):
        for x, sign in ((240., -1), (80., 1)):
            with self.subTest(x=x):
                rig = Rig(); rig.start(); rig.frame(x)
                truth = rig.model.ground_truth()
                rig.model.step(1000)
                first = rig.model.ground_truth()
                self.assertEqual(truth.body_yaw_continuous_rad, 0.)
                self.assertLess(abs(first.body_yaw_continuous_rad), 1e-6)
                self.assertGreater(sign*first.body_yaw_rate_rad_s, 0)
                self.assertLess(sign*first.wheel_speed_relative_rad_s, 0)
                rig.model.step(8_000_000)
                diag = rig.model.diagnostics()
                self.assertLess(abs(diag["target_error_rad"]), .003)
                self.assertLess(abs(rig.model.ground_truth().total_angular_momentum_kg_m2_rad_s), 1e-13)

    def test_loss_two_seconds_hold_and_reacquisition_slew_without_zero_error(self):
        rig = Rig(); rig.start(); rig.frame(250)
        rig.model.step(150_000)
        before = rig.model.diagnostics()
        rig.frame(point=False)
        rig.model.step(2_000_000)
        lost = rig.model.diagnostics()
        self.assertIn("Lost", lost["state"])
        self.assertEqual(lost["target_world_rad"], before["target_world_rad"])
        self.assertIsNotNone(lost["target_error_rad"])
        old_ref = lost["reference_rad"]
        rig.frame(50); rig.model.step(10_000)
        recovered = rig.model.diagnostics()
        self.assertEqual(recovered["state"], "Tracking")
        self.assertLessEqual(abs(wrap(recovered["reference_rad"]-old_ref)), math.radians(.3)+1e-10)
        self.assertLessEqual(abs(rig.model.applied_torques().applied_motor_torque_nm), .01)

    def test_stale_and_stop_hold_without_stopping_physics_or_resetting_pose(self):
        rig = Rig(); rig.start(); rig.frame()
        rig.model.step(300_000)
        self.assertIn("Stale", rig.model.diagnostics()["state"])
        angle = rig.model.ground_truth().body_yaw_continuous_rad
        target = rig.model.diagnostics()["target_world_rad"]
        rig.submit("stop", {"session": 1}); rig.model.step(100_000)
        self.assertIn("Stopped", rig.model.diagnostics()["state"])
        self.assertEqual(rig.model.diagnostics()["target_world_rad"], target)
        self.assertNotEqual(rig.model.ground_truth().body_yaw_continuous_rad, angle)

    def test_synthetic_visual_feedback_converges_and_records_capture_pose(self):
        rig = Rig(); rig.start(feedback="virtual"); rig.frame(250)
        rig.model.step(8_000_000)
        diag = rig.model.diagnostics()
        self.assertLess(abs(diag["target_error_rad"]), .009)
        v = diag["virtual_camera"]
        self.assertTrue(v["usable"])
        self.assertLess(abs(v["bearing_rad"]), .009)
        self.assertLess(v["capture_simulation_us"], rig.model.time_us)
        self.assertAlmostEqual(wrap(v["body_yaw_at_capture_rad"]+v["bearing_rad"]),
                               diag["target_world_rad"], delta=.009)

    def test_wrap_boundary_uses_shortest_arc_and_initial_center_anchors_to_body(self):
        rig = Rig(initial_state=InitialState(math.radians(179), 0, 0))
        rig.start(); rig.frame(130); rig.model.step(1000)
        diag = rig.model.diagnostics()
        self.assertLess(diag["target_world_rad"], 0.)
        self.assertGreater(rig.model.ground_truth().body_yaw_rate_rad_s, 0.)
        self.assertLess(abs(wrap(diag["reference_rad"]-math.radians(179))), .01)

    def test_jitter_bounded_torque_reference_and_wheel_speed_limit(self):
        rig = Rig(controller=DemoController(max_wheel_relative_rad_s=.2))
        rig.start(); limited = False
        for i in range(80):
            rig.frame(290+(i%2)*2)
            rig.model.step(20_000)
            d = rig.model.diagnostics()
            limited |= d["wheel_limited"]
            self.assertLessEqual(abs(rig.model.applied_torques().applied_motor_torque_nm), .01+1e-15)
            self.assertLessEqual(abs(rig.model.ground_truth().wheel_speed_relative_rad_s), .2+1e-12)
        self.assertTrue(limited)

    def test_backlog_integrates_all_intervals_and_inputs_do_not_act_retroactively(self):
        rig = Rig(); rig.now = rig.origin+200_000_000
        rig.inbox.submit("session", SESSION)
        rig.inbox.submit("frame", dict(session=1, seq=0, capture_ms=10, age_ms=0,
            width=320, height=240, point={"x_px": 250, "y_px": 120, "confidence": .8}))
        server = SimulatorServer(SimulatorEndpoint(rig.model), scenario_input=rig.inbox)
        server.started_ns = rig.origin
        for _ in range(4): server.advance_scenario(500_000)
        self.assertEqual(rig.model.time_us, 200_000)
        self.assertEqual(rig.model.ground_truth().body_yaw_continuous_rad, 0.)
        self.assertIsNone(rig.model.diagnostics()["target_world_rad"])
        for _ in range(6): server.advance_scenario(500_000)
        self.assertEqual(rig.model.time_us, 500_000)
        self.assertEqual(server.simulation_lag_us, 0)
        self.assertIsNotNone(rig.model.diagnostics()["target_world_rad"])
        self.assertLess(rig.model.ground_truth().body_yaw_continuous_rad, 0.)
        server.close()

    def test_reset_invalid_step_and_diagnostic_reads_preserve_boundaries(self):
        rig = Rig(); rig.start(); rig.frame(); rig.model.step(100_000)
        endpoint = SimulatorEndpoint(rig.model)
        truth = rig.model.ground_truth()
        view = capture_state(endpoint, uptime_us=100_000, address=("127.0.0.1", 5000))
        self.assertEqual(view["source"], "SimulatedGroundTruth")
        self.assertEqual(endpoint.next_seq, 0)
        json.dumps(view, allow_nan=False)
        view["tracking"]["config"]["sign"] = 1
        self.assertEqual(rig.model.diagnostics()["config"]["sign"], -1)
        for dt in (0, -1, True, 1.2):
            with self.assertRaises(ValueError): rig.model.step(dt)
            self.assertEqual(rig.model.ground_truth(), truth)
        rig.model.reset()
        self.assertEqual(rig.model.time_us, 0)
        self.assertEqual(rig.model.epoch, truth.epoch+1)
        self.assertIsNone(rig.model.diagnostics()["target_world_rad"])
        self.assertEqual(rig.model.applied_torques().applied_motor_torque_nm, 0.)


if __name__ == "__main__":
    unittest.main()
