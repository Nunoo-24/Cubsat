"""ICD 0.5 simulator control commands; socket tests are explicitly opt-in."""
import json
import math
import os
import socket
import time
import unittest

from Simulator.dynamics.three_axis import rotate_vector
from Simulator.endpoint import SimulatorEndpoint
from Simulator.fixtures import FixtureScenario
from Simulator.server import SimulatorServer, _Connection
from Simulator.pointing3d import (
    ThreeAxisTrackingScenario, advance_search, angular_distance, direction_from_angles, SearchState,
)
from Simulator.tracking import DemoController
from Shared.python.tmtc_commands import (COMMANDS, GAIN_FIELDS, MOTOR_CHECK_COMMANDS, CommandError, validate_camera_data, validate_capabilities,
                           validate_command, validate_command_rejected, validate_control_status)
from Shared.python.tmtc_protocol import create_message, decode_message, encode_message
from test_pointing3d import Rig3D


def run(model, seconds):
    for _ in range(round(seconds*100)):
        model.step(10_000)


def pointing_error_deg(model, direction):
    return math.degrees(angular_distance(rotate_vector(model.ground_truth().quaternion_wxyz, (1., 0., 0.)), direction))


class ScenarioCommandTests(unittest.TestCase):
    def test_gains_apply_partially_and_survive_reset(self):
        m = ThreeAxisTrackingScenario()
        self.assertTrue(m.apply_command("SET_CONTROL_GAINS", {"kp_nm_rad": .2, "max_reference_rate_deg_s": 90.}))
        self.assertEqual((m.controller.kp_nm_rad, m.controller.kd_nm_s_rad), (.2, .06))
        self.assertAlmostEqual(m.controller.max_reference_rate_rad_s, math.radians(90))
        m.apply_command("SET_CONTROL_GAINS", {"ki_nm_per_rad_s": .03, "max_wheel_rad_s": 80.})
        m.reset()
        self.assertEqual((m.controller.kp_nm_rad, m.controller.ki_nm_per_rad_s, m.controller.max_wheel_relative_rad_s),
                         (.2, .03, 80.))

    def test_invalid_command_changes_nothing(self):
        m = ThreeAxisTrackingScenario()
        before = m.controller
        for msg_id, data in (("SET_CONTROL_GAINS", {"kp_nm_rad": -1}), ("POINT_AT", {}), ("NOPE", {})):
            with self.assertRaises(ValueError):
                m.apply_command(msg_id, data)
        self.assertIs(m.controller, before)
        self.assertIsNone(m._cmd_mode)

    def test_point_at_converges_and_hold_stops_motion(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("POINT_AT", {"azimuth_deg": 60., "elevation_deg": 15.})
        run(m, 20)
        self.assertLess(pointing_error_deg(m, direction_from_angles(60, 15)), 1.)
        m.apply_command("HOLD", {})
        run(m, 3)
        self.assertEqual(m.control_status()["mode"], "HOLD")
        self.assertLess(max(abs(r) for r in m.ground_truth().body_rate_rad_s), 1e-3)

    def test_all_presets_converge_without_saturating_the_wheels(self):
        presets = ({"kp_nm_rad": .03, "ki_nm_per_rad_s": 0, "kd_nm_s_rad": .05, "max_torque_nm": .004,
                    "max_reference_rate_deg_s": 12, "max_wheel_rad_s": 40},
                   {"kp_nm_rad": .5, "ki_nm_per_rad_s": .05, "kd_nm_s_rad": .2, "max_torque_nm": .04,
                    "max_reference_rate_deg_s": 140, "max_wheel_rad_s": 200})
        for gains in presets:
            with self.subTest(kp=gains["kp_nm_rad"]):
                m = ThreeAxisTrackingScenario()
                m.apply_command("SET_CONTROL_GAINS", gains)
                m.apply_command("POINT_AT", {"azimuth_deg": 60., "elevation_deg": 15.})
                run(m, 25)
                self.assertLess(pointing_error_deg(m, direction_from_angles(60, 15)), .5)

    def test_integral_stays_off_for_large_errors_and_is_bounded(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("SET_CONTROL_GAINS", {"ki_nm_per_rad_s": .05})
        m.apply_command("POINT_AT", {"azimuth_deg": 150., "elevation_deg": 0.})
        run(m, 3)
        self.assertEqual(m._integral, (0., 0., 0.))       # reference is still slewing: no windup
        run(m, 30)
        limit = .5*m.controller.max_torque_nm/m.controller.ki_nm_per_rad_s
        self.assertTrue(all(abs(i) <= limit for i in m._integral))

    def test_search_finds_locks_and_tracks_the_point_with_each_pattern(self):
        cases = (("YAW_CIRCLE", 150, 20), ("PITCH_CIRCLE", 0, 80), ("COMBINED", -100, 0), ("COMBINED", 0, 80))
        for pattern, az, el in cases:
            with self.subTest(pattern=pattern, az=az, el=el):
                m = ThreeAxisTrackingScenario()
                m.scene_place_point(az, el)
                self.assertEqual(m.control_status()["mode"], "HOLD")   # placing a point does not move the cube
                m.apply_command("SEARCH_START", {"pattern": pattern, "rate_deg_s": 20., "elevation_deg": 0.})
                for _ in range(4000):
                    m.step(10_000)
                    if m._cmd_mode == "LOCKED":
                        break
                self.assertEqual(m._cmd_mode, "LOCKED")
                run(m, 8)
                self.assertLess(pointing_error_deg(m, direction_from_angles(az, el)), 3.)

    def test_search_without_a_point_keeps_searching_and_never_locks(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("SEARCH_START", {"pattern": "YAW_CIRCLE", "rate_deg_s": 30.})
        run(m, 30)
        status = m.control_status()
        self.assertEqual((status["mode"], status["search_pattern"], status["point_visible"]),
                         ("SEARCH", "YAW_CIRCLE", False))

    def test_lost_point_resumes_search_and_relocks(self):
        m = ThreeAxisTrackingScenario()
        m.scene_place_point(40., 0.)
        m.apply_command("SEARCH_START", {"pattern": "COMBINED", "rate_deg_s": 20.})
        run(m, 6)
        self.assertEqual(m._cmd_mode, "LOCKED")
        m.scene_place_point(-140., 10.)
        run(m, 4)
        self.assertEqual(m._cmd_mode, "SEARCH")
        run(m, 40)
        self.assertEqual(m._cmd_mode, "LOCKED")

    def test_scene_commands_alone_never_run_the_session_controller(self):
        m = ThreeAxisTrackingScenario()
        m.scene_place_point(10., 0.)
        run(m, 1)                          # regression: used to raise without a browser session
        self.assertEqual(m.control_status()["mode"], "HOLD")
        m2 = ThreeAxisTrackingScenario()
        m2.scene_clear_point()
        run(m2, 1)
        self.assertEqual(m2.control_status()["mode"], "HOLD")

    def test_clear_point_while_locked_holds(self):
        m = ThreeAxisTrackingScenario()
        m.scene_place_point(30., 0.)
        m.apply_command("SEARCH_START", {"pattern": "YAW_CIRCLE"})
        run(m, 4)
        self.assertEqual(m._cmd_mode, "LOCKED")
        m.scene_clear_point()
        self.assertEqual((m._cmd_mode, m._target, m.camera_data()["point"]), ("HOLD", None, None))

    def test_search_rate_is_clamped_below_the_reference_slew_limit(self):
        state = SearchState("YAW_CIRCLE", math.radians(90), 0., "YAW", 0., approaching=False)
        _, new = advance_search(state, (1., 0., 0., 0.), 1.0, math.radians(30))
        self.assertAlmostEqual(new.phase_rad, math.radians(24))

    def test_reset_clears_commands_and_browser_session_takes_over(self):
        rig = Rig3D()
        rig.start()
        rig.model.step(10_000)
        self.assertEqual(rig.model.control_status()["mode"], "EXTERNAL")
        rig.model.apply_command("POINT_AT", {"azimuth_deg": 30., "elevation_deg": 0.})
        rig.frame()                       # browser frames are ignored while commanded
        rig.model.step(10_000)
        self.assertEqual((rig.model.control_status()["mode"], rig.model._target), ("POINT", None))
        rig.start()                       # a new browser session hands control back
        rig.model.step(10_000)
        self.assertEqual(rig.model.control_status()["mode"], "EXTERNAL")
        rig.model.apply_command("HOLD", {})
        rig.model.scene_reset()
        self.assertEqual(rig.model.control_status()["mode"], "EXTERNAL")

    def test_default_controller_is_unchanged_and_ki_defaults_to_zero(self):
        c = DemoController()
        self.assertEqual(c.ki_nm_per_rad_s, 0.)
        self.assertEqual(c.request(.1, .2), -c.kp_nm_rad*.1 + c.kd_nm_s_rad*.2)
        with self.assertRaises(ValueError):
            DemoController(ki_nm_per_rad_s=-1.)

    def test_status_and_camera_payloads_are_valid_and_small(self):
        m = ThreeAxisTrackingScenario()
        m.scene_place_point(10., 0.)
        run(m, 1)
        for data, check in ((m.control_status(), validate_control_status), (m.camera_data(), validate_camera_data)):
            check(data)
            self.assertLess(len(json.dumps(data)), 600)
        self.assertEqual(set(m.control_status()["gains"]), set(GAIN_FIELDS))
        self.assertIsNotNone(m.camera_data()["point"])       # dot dead ahead of the camera


def forward(model):
    return rotate_vector(model.ground_truth().quaternion_wxyz, (1., 0., 0.))


def yaw_rate(model):
    return model.ground_truth().body_rate_rad_s[2]


class MotionCommandTests(unittest.TestCase):
    def test_turn_by_yaw_90_ends_in_hold_facing_world_plus_y(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("TURN_BY", {"axis": "YAW", "delta_deg": 90.})
        self.assertEqual(m.control_status()["mode"], "TURN")
        run(m, 20)
        self.assertLess(math.degrees(angular_distance(forward(m), (0., 1., 0.))), 2.)
        status = m.control_status()
        self.assertEqual(status["mode"], "HOLD")
        self.assertIn("complete", status["detail"])

    def test_two_turns_compose_relative_to_the_current_attitude(self):
        m = ThreeAxisTrackingScenario()
        for _ in range(2):
            m.apply_command("TURN_BY", {"axis": "YAW", "delta_deg": 45.})
            run(m, 12)
        self.assertLess(math.degrees(angular_distance(forward(m), (0., 1., 0.))), 2.5)

    def test_turn_by_respects_its_rate(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("TURN_BY", {"axis": "YAW", "delta_deg": 90., "rate_deg_s": 10.})
        run(m, 4)
        self.assertEqual(m.control_status()["mode"], "TURN")
        self.assertLess(math.degrees(angular_distance(forward(m), (1., 0., 0.))), 45.)

    def test_turn_by_zero_is_rejected_and_180_works_both_ways(self):
        m = ThreeAxisTrackingScenario()
        with self.assertRaises(CommandError) as ctx:
            m.apply_command("TURN_BY", {"axis": "YAW", "delta_deg": 0.})
        self.assertEqual(ctx.exception.reason, "OUT_OF_RANGE")
        for delta in (180., -180.):
            with self.subTest(delta=delta):
                m = ThreeAxisTrackingScenario()
                m.apply_command("TURN_BY", {"axis": "YAW", "delta_deg": delta})
                run(m, 30)
                self.assertLess(math.degrees(angular_distance(forward(m), (-1., 0., 0.))), 2.)
                self.assertEqual(m.control_status()["mode"], "HOLD")

    def test_spin_reaches_the_requested_rate(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("SPIN", {"axis": "YAW", "rate_deg_s": 15.})
        self.assertEqual(m.control_status()["mode"], "SPIN")
        run(m, 12)
        rates = []
        for _ in range(300):
            m.step(10_000)
            rates.append(yaw_rate(m))
        self.assertAlmostEqual(sum(rates)/len(rates), math.radians(15.), delta=math.radians(1.5))

    def test_spin_rate_is_clamped_and_reported(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("SET_CONTROL_GAINS", {"max_reference_rate_deg_s": 20.})
        m.apply_command("SPIN", {"axis": "YAW", "rate_deg_s": 60.})
        self.assertIn("16.0", m.control_status()["detail"])
        m.apply_command("SPIN", {"axis": "ROLL", "rate_deg_s": -60.})
        self.assertIn("-16.0", m.control_status()["detail"])

    def test_spin_that_saturates_a_wheel_reports_it_and_stays_valid(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("SET_CONTROL_GAINS", {"max_wheel_rad_s": 5.})
        m.apply_command("SPIN", {"axis": "YAW", "rate_deg_s": 40.})
        limited = False
        for _ in range(1000):
            m.step(10_000)
            status = m.control_status()
            validate_control_status(status)
            limited = limited or status["wheel_limited"]
            self.assertTrue(all(math.isfinite(r) for r in m.ground_truth().body_rate_rad_s))
        self.assertTrue(limited)

    def test_return_to_zero_reaches_identity_and_holds(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("TURN_BY", {"axis": "YAW", "delta_deg": 120.})
        run(m, 20)
        m.apply_command("TURN_BY", {"axis": "PITCH", "delta_deg": 30.})
        run(m, 20)
        m.apply_command("RETURN_TO_ZERO", {})
        self.assertEqual(m.control_status()["mode"], "RETURN")
        run(m, 30)
        self.assertLess(math.degrees(angular_distance(forward(m), (1., 0., 0.))), 2.)
        self.assertLess(abs(m.ground_truth().roll_rad), math.radians(2.))
        self.assertEqual(m.control_status()["mode"], "HOLD")

    def test_stop_zeroes_torque_and_keeps_the_body_rate(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("SPIN", {"axis": "YAW", "rate_deg_s": 15.})
        run(m, 12)
        m.apply_command("STOP", {})
        rate = yaw_rate(m)
        self.assertGreater(rate, .1)
        for _ in range(200):
            m.step(10_000)
            self.assertEqual(m._applied.motor_torque_nm, (0., 0., 0.))
        self.assertAlmostEqual(yaw_rate(m), rate, delta=1e-6)
        self.assertEqual(m.control_status()["mode"], "STOPPED")

    def test_stop_is_idempotent_and_accepted_in_every_mode(self):
        starts = (None, ("HOLD", {}), ("POINT_AT", {"azimuth_deg": 30., "elevation_deg": 0.}),
                  ("SEARCH_START", {"pattern": "YAW_CIRCLE"}), ("TURN_BY", {"axis": "YAW", "delta_deg": 90.}),
                  ("SPIN", {"axis": "PITCH", "rate_deg_s": 10.}), ("RETURN_TO_ZERO", {}))
        for start in starts:
            with self.subTest(start=start):
                m = ThreeAxisTrackingScenario()
                if start is not None:
                    m.apply_command(*start)
                run(m, 1)
                self.assertTrue(m.apply_command("STOP", {}))
                self.assertTrue(m.apply_command("STOP", {}))
                run(m, 1)
                self.assertEqual(m.control_status()["mode"], "STOPPED")

    def test_stopped_latch_blocks_motion_until_hold(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("STOP", {})
        for msg_id, data in (("TURN_BY", {"axis": "YAW", "delta_deg": 10.}), ("SPIN", {"axis": "YAW", "rate_deg_s": 5.}),
                             ("RETURN_TO_ZERO", {}), ("POINT_AT", {"azimuth_deg": 0., "elevation_deg": 0.}),
                             ("SEARCH_START", {"pattern": "COMBINED"})):
            with self.subTest(msg_id=msg_id), self.assertRaises(CommandError) as ctx:
                m.apply_command(msg_id, data)
            self.assertEqual(ctx.exception.reason, "NOT_ALLOWED_NOW")
        self.assertTrue(m.apply_command("SEARCH_STOP", {}))
        self.assertEqual(m.control_status()["mode"], "STOPPED")
        self.assertTrue(m.apply_command("SET_CONTROL_GAINS", {"kp_nm_rad": .1}))
        self.assertTrue(m.apply_command("HOLD", {}))
        self.assertEqual(m.control_status()["mode"], "HOLD")
        self.assertTrue(m.apply_command("TURN_BY", {"axis": "YAW", "delta_deg": 10.}))

    def test_link_lost_holds_active_motions_only(self):
        for start, expected in ((("SPIN", {"axis": "YAW", "rate_deg_s": 10.}), "HOLD"),
                                (("TURN_BY", {"axis": "YAW", "delta_deg": 90.}), "HOLD"),
                                (("RETURN_TO_ZERO", {}), "HOLD"), (("SEARCH_START", {"pattern": "COMBINED"}), "HOLD"),
                                (("POINT_AT", {"azimuth_deg": 40., "elevation_deg": 0.}), "HOLD"),
                                (("STOP", {}), "STOPPED"), (("HOLD", {}), "HOLD"), (None, "EXTERNAL")):
            with self.subTest(start=start):
                m = ThreeAxisTrackingScenario()
                if start:
                    m.apply_command(*start)
                run(m, 1)
                m.link_lost()
                self.assertEqual(m.control_status()["mode"], expected)

    def test_capabilities_payload(self):
        m = ThreeAxisTrackingScenario()
        caps = m.capabilities()
        self.assertTrue(validate_capabilities(caps))
        self.assertEqual((caps["device"], caps["zero_reference"], caps["sensors"]), ("SIMULATOR", "MAGNETIC_NORTH", ["MAGNETOMETER"]))
        self.assertEqual(set(caps["commands"]), set(COMMANDS) - set(MOTOR_CHECK_COMMANDS))
        self.assertEqual(caps["limits"]["spin_rate_deg_s"], [-24.0, 24.0])      # 30 deg/s slew limit * 0.8
        m.apply_command("SET_CONTROL_GAINS", {"max_reference_rate_deg_s": 200.})
        self.assertEqual(m.capabilities()["limits"]["spin_rate_deg_s"], [-90.0, 90.0])
        self.assertEqual(m.capabilities()["limits"]["turn_rate_deg_s"], [1.0, 90.0])


class FinalReviewFixTests(unittest.TestCase):
    def test_stop_latch_survives_a_new_browser_session(self):
        rig = Rig3D()
        rig.start()
        rig.model.apply_command("SPIN", {"axis": "YAW", "rate_deg_s": 10.})
        rig.model.step(10_000)
        rig.model.apply_command("STOP", {})
        rig.start()                                  # a new webcam session on the simulator page
        rig.model.step(10_000)
        self.assertEqual(rig.model.control_status()["mode"], "STOPPED")
        with self.assertRaises(CommandError) as ctx:
            rig.model.apply_command("SPIN", {"axis": "YAW", "rate_deg_s": 10.})
        self.assertEqual(ctx.exception.reason, "NOT_ALLOWED_NOW")

    def test_a_spin_the_wheels_cannot_deliver_does_not_make_the_body_swing_back_and_forth(self):
        m = ThreeAxisTrackingScenario()
        m.apply_command("SET_CONTROL_GAINS", {"max_reference_rate_deg_s": 90., "max_wheel_rad_s": 5.})
        m.apply_command("SPIN", {"axis": "YAW", "rate_deg_s": 72.})
        rates, errors = [], []
        for step in range(2000):
            m.step(10_000)
            if step >= 300:
                rates.append(yaw_rate(m))
                errors.append(m.control_status()["error_rad"])
        self.assertGreater(min(rates), -math.radians(1.))      # never reverses
        self.assertLess(max(errors), 2.1)                      # the reference may lead by at most ~2 rad


@unittest.skipUnless(__import__("os").environ.get("ADCS_NETWORK_TESTS") == "1", "set ADCS_NETWORK_TESTS=1")
class LinkKeepaliveTests(unittest.TestCase):
    def test_accepted_gs_connections_use_tcp_keepalive_so_a_vanished_peer_ends_the_session(self):
        server = SimulatorServer(SimulatorEndpoint(ThreeAxisTrackingScenario()), port=0)
        server.start()
        self.addCleanup(server.close)
        client = socket.create_connection(server.address, timeout=2)
        self.addCleanup(client.close)
        deadline = time.monotonic() + 2.0
        while server.connection is None and time.monotonic() < deadline:
            server._accept(0)
            if server.connection is None:
                time.sleep(0.005)
        self.assertIsNotNone(server.connection, "queued GS connection was not accepted")
        sock = server.connection.sock
        self.assertTrue(sock.getsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE))


def cmd(endpoint_session, seq, msg_id, data=None, t=1):
    result = endpoint_session.receive(encode_message(create_message(seq, msg_id, data or {}, t_ms=0)), t_ms=t, uptime_us=t)
    return result, [decode_message(f) for f in result.frames]


class EndpointRejectionTests(unittest.TestCase):
    def setUp(self):
        self.endpoint = SimulatorEndpoint(ThreeAxisTrackingScenario())
        self.session = self.endpoint.new_session(0)

    def test_rejected_command_is_followed_by_command_rejected(self):
        _, frames = cmd(self.session, 5, "SET_CONTROL_GAINS", {"kp_nm_rad": 99})
        self.assertEqual([f["msg_id"] for f in frames], ["ACK", "COMMAND_REJECTED"])
        self.assertEqual(frames[0]["data"], {"ref_seq": 5, "accepted": False})
        self.assertEqual(frames[1]["seq"], frames[0]["seq"] + 1)
        self.assertTrue(validate_command_rejected(frames[1]["data"]))
        self.assertEqual((frames[1]["data"]["ref_seq"], frames[1]["data"]["reason"]), (5, "OUT_OF_RANGE"))

    def test_rejection_reasons(self):
        _, frames = cmd(self.session, 0, "HOLD", {"x": 1})
        self.assertEqual(frames[1]["data"]["reason"], "BAD_PAYLOAD")
        cmd(self.session, 1, "STOP")
        _, frames = cmd(self.session, 2, "TURN_BY", {"axis": "YAW", "delta_deg": 10.})
        self.assertEqual(frames[1]["data"]["reason"], "NOT_ALLOWED_NOW")
        legacy = SimulatorEndpoint(FixtureScenario()).new_session(0)
        for seq, (msg_id, data) in enumerate((("HOLD", {}), ("SET_CONTROL_TELEMETRY", {"enabled": True}),
                                              ("GET_CAPABILITIES", {}))):
            _, frames = cmd(legacy, seq, msg_id, data)
            self.assertEqual([f["msg_id"] for f in frames], ["ACK", "COMMAND_REJECTED"], msg_id)
            self.assertEqual(frames[1]["data"]["reason"], "UNSUPPORTED", msg_id)

    def test_unknown_ids_and_bad_get_status_only_get_an_ack(self):
        for seq, (msg_id, data) in enumerate((("SET_MODE", {}), ("GET_STATUS", {"x": 1}))):
            _, frames = cmd(self.session, seq, msg_id, data)
            self.assertEqual([f["msg_id"] for f in frames], ["ACK"], msg_id)
            self.assertFalse(frames[0]["data"]["accepted"])

    def test_removed_simulation_commands_are_unknown_ids_with_only_an_ack(self):
        for seq, (msg_id, data) in enumerate((("RESET_SIMULATION", {}), ("CLEAR_POINT", {}),
                                              ("PLACE_POINT", {"azimuth_deg": 0, "elevation_deg": 0}))):
            _, frames = cmd(self.session, seq, msg_id, data)
            self.assertEqual([f["msg_id"] for f in frames], ["ACK"], msg_id)
            self.assertFalse(frames[0]["data"]["accepted"])

    def test_get_capabilities_answers_ack_then_capabilities(self):
        result, frames = cmd(self.session, 0, "GET_CAPABILITIES")
        self.assertEqual([f["msg_id"] for f in frames], ["ACK", "CAPABILITIES"])
        self.assertTrue(frames[0]["data"]["accepted"])
        self.assertEqual(frames[1]["seq"], frames[0]["seq"] + 1)
        self.assertTrue(validate_capabilities(frames[1]["data"]))
        self.assertLessEqual(max(len(f) for f in result.frames), 1025)      # frame limit incl. the line feed

    def test_new_downlink_ids_are_reserved_in_the_command_direction(self):
        for msg_id in ("CAPABILITIES", "COMMAND_REJECTED"):
            result, frames = cmd(self.endpoint.new_session(0), 0, msg_id)
            self.assertTrue(result.close, msg_id)
            self.assertEqual(frames, [])

    @unittest.skipUnless(os.environ.get("ADCS_NETWORK_TESTS") == "1",
                         "set ADCS_NETWORK_TESTS=1 for socket link-loss checks")
    def test_link_loss_during_spin_holds_and_reconnect_does_not_resume(self):
        scenario = self.endpoint.scenario
        server = SimulatorServer(self.endpoint)
        cmd(self.session, 0, "SET_CONTROL_TELEMETRY", {"enabled": True})
        cmd(self.session, 1, "SPIN", {"axis": "YAW", "rate_deg_s": 15.})
        run(scenario, 2)
        self.assertEqual(scenario.control_status()["mode"], "SPIN")
        near, far = socket.socketpair()
        self.addCleanup(far.close)
        server.connection = _Connection(near, self.session)
        server._disconnect()
        self.assertEqual(scenario.control_status()["mode"], "HOLD")
        run(scenario, 2)
        self.assertEqual(scenario.control_status()["mode"], "HOLD")
        self.assertFalse(self.endpoint.new_session(0).control_telemetry)


class EndpointCommandTests(unittest.TestCase):
    def setUp(self):
        self.endpoint = SimulatorEndpoint(ThreeAxisTrackingScenario())
        self.session = self.endpoint.new_session(0)

    def test_ack_semantics_for_valid_invalid_and_unsupported_commands(self):
        for seq, (msg_id, data, accepted) in enumerate((
                ("SET_CONTROL_GAINS", {"kp_nm_rad": .1}, True), ("SET_CONTROL_GAINS", {"kp_nm_rad": 99}, False),
                ("POINT_AT", {"azimuth_deg": 10., "elevation_deg": 0.}, True), ("POINT_AT", {}, False),
                ("HOLD", {}, True), ("HOLD", {"x": 1}, False), ("SET_MODE", {}, False))):
            with self.subTest(msg_id=msg_id, data=data):
                result, frames = cmd(self.session, seq, msg_id, data)
                self.assertFalse(result.close)
                # a rejected ICD 0.5 command is followed by COMMAND_REJECTED; an unknown ID only gets the ACK
                follows = not accepted and msg_id in COMMANDS
                self.assertEqual([f["msg_id"] for f in frames], ["ACK"] + ["COMMAND_REJECTED"]*follows)
                self.assertEqual(frames[0]["data"], {"ref_seq": seq, "accepted": accepted})

    def test_control_telemetry_is_opt_in_per_session_and_atomic(self):
        base = [decode_message(f)["msg_id"] for f in self.endpoint.attitude(0)]
        self.assertEqual(base, ["ATTITUDE_DATA", "ATTITUDE_3D_DATA"])
        cmd(self.session, 0, "SET_CONTROL_TELEMETRY", {"enabled": True})
        frames = [decode_message(f) for f in self.session.publish_due(t_ms=5, uptime_us=10**9)]
        self.assertEqual([f["msg_id"] for f in frames],
                         ["ATTITUDE_DATA", "ATTITUDE_3D_DATA", "CONTROL_STATUS", "CAMERA_DATA"])
        seqs = [f["seq"] for f in frames]
        self.assertEqual(seqs, list(range(seqs[0], seqs[0]+4)))
        self.assertTrue(all(len(json.dumps(f)) <= 1024 for f in frames))
        cmd(self.session, 1, "SET_CONTROL_TELEMETRY", {"enabled": False})
        again = [decode_message(f)["msg_id"] for f in self.session.publish_due(t_ms=6, uptime_us=2*10**9)]
        self.assertEqual(again, ["ATTITUDE_DATA", "ATTITUDE_3D_DATA"])
        fresh = self.endpoint.new_session(0)                   # reconnect: opt-in does not persist
        self.assertFalse(fresh.control_telemetry)

    def test_legacy_profiles_reject_every_control_command(self):
        session = SimulatorEndpoint(FixtureScenario()).new_session(0)
        for seq, (msg_id, data) in enumerate((("SET_CONTROL_TELEMETRY", {"enabled": True}),
                                              ("SET_CONTROL_GAINS", {"kp_nm_rad": .1}), ("HOLD", {}),
                                              ("TURN_BY", {"axis": "YAW", "delta_deg": 5.}))):
            _, frames = cmd(session, seq, msg_id, data)
            self.assertFalse(frames[0]["data"]["accepted"], msg_id)

    def test_new_downlink_ids_are_reserved_in_the_command_direction(self):
        for msg_id in ("CONTROL_STATUS", "CAMERA_DATA"):
            result, frames = cmd(self.endpoint.new_session(0), 0, msg_id)
            self.assertTrue(result.close)
            self.assertEqual(frames, [])


class SingleMotorPulseVocabularyTests(unittest.TestCase):
    def test_pulse_command_has_no_host_selected_slot_current_or_duration(self):
        self.assertEqual(validate_command("MOTOR_PULSE_START", {}), {})
        self.assertEqual(validate_command("MOTOR_PULSE_ABORT", {}), {})
        for data in ({"slot": 1}, {"current_a": 0.5}, {"duration_ms": 1000}):
            with self.subTest(data=data), self.assertRaises(CommandError):
                validate_command("MOTOR_PULSE_START", data)

    def test_pulse_status_is_reserved_downlink(self):
        from Shared.python.tmtc_commands import RESPONSES
        self.assertIn("MOTOR_PULSE_STATUS", RESPONSES)


class MoteusConfigReadVocabularyTests(unittest.TestCase):
    def test_controller_config_read_is_narrowly_whitelisted(self):
        self.assertEqual(validate_command("GET_MOTEUS_CONFIG", {
            "wheel_index": 2, "parameter": "servo.max_velocity"}), {
                "wheel_index": 2, "parameter": "servo.max_velocity"})
        self.assertEqual(validate_command("GET_MOTEUS_CONFIG", {
            "wheel_index": 3, "parameter": "servo.enable_motor_temperature"}), {
                "wheel_index": 3, "parameter": "servo.enable_motor_temperature"})
        for data in (
                {"wheel_index": 0, "parameter": "servo.max_velocity"},
                {"wheel_index": 1, "parameter": "conf set servo.max_velocity 10"},
                {"wheel_index": 1, "parameter": "servo.max_velocity", "write": True},
                {"wheel_index": 1}):
            with self.subTest(data=data), self.assertRaises(CommandError):
                validate_command("GET_MOTEUS_CONFIG", data)

    def test_config_data_is_reserved_as_a_downlink(self):
        from Shared.python.tmtc_commands import RESPONSES
        self.assertIn("MOTEUS_CONFIG_DATA", RESPONSES)


if __name__ == "__main__":
    unittest.main()
