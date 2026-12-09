"""Pure Cube Simulator tests; no firmware, native core or socket dependency."""
from dataclasses import replace
import math
import unittest

from Simulator.endpoint import SequenceExhausted, SimulatorEndpoint
from Simulator.fixtures import (
    FixtureSample, FixtureScenario, MAX_INTERNAL_TIME_US, check_fixture,
)
from Shared.python.tmtc_protocol import (
    MAX_WIRE_INTEGER, create_message, decode_message, encode_message,
)


def command(seq=0, msg_id="GET_STATUS", data=None):
    return encode_message(create_message(
        seq, msg_id, {} if data is None else data, t_ms=777))


def unpack(frames):
    return [decode_message(frame) for frame in frames]


class FixtureTests(unittest.TestCase):
    def test_repeatable_steps_reset_and_independent_instances(self):
        first, second = FixtureScenario(), FixtureScenario()
        initial = first.snapshot()
        run = []
        for _ in range(50):
            run.append(first.step(10_000))
            self.assertEqual(first.snapshot(), second.step(10_000))
        first.reset()
        self.assertNotEqual(first.epoch, initial.epoch)
        for expected in run:
            actual = first.step(10_000)
            self.assertEqual((actual.yaw_rad, actual.body_yaw_rate_rad_s, actual.timestamp_us),
                             (expected.yaw_rad, expected.body_yaw_rate_rad_s, expected.timestamp_us))
        self.assertEqual(second.time_us, 500_000)

    def test_reads_do_not_generate_noise_or_advance_time(self):
        scenario = FixtureScenario()
        before = scenario.snapshot()
        for _ in range(100):
            self.assertIs(scenario.snapshot(), before)
        self.assertEqual(scenario.time_us, 0)
        self.assertEqual(before.source, "Fixture")

    def test_sine_rate_is_derivative_and_all_published_angles_in_range(self):
        scenario = FixtureScenario(amplitude_rad=0.5, period_s=2.0)
        first = scenario.snapshot()
        self.assertAlmostEqual(first.body_yaw_rate_rad_s, 0.5 * math.pi)
        at_peak = scenario.step(500_000)
        self.assertAlmostEqual(at_peak.yaw_rad, 0.5)
        self.assertAlmostEqual(at_peak.body_yaw_rate_rad_s, 0.0, places=12)

    def test_zero_fixture_is_valid_and_timestamp_zero_is_usable(self):
        scenario = FixtureScenario("static")
        self.assertEqual(check_fixture(scenario.snapshot(), 0, scenario.epoch), "Usable")

    def test_availability_check_order_and_boundary_ages(self):
        base = FixtureSample(0.0, 0.0, 0, 0)
        self.assertEqual(check_fixture(None, 0, 0), "Unavailable")
        cases = (
            (replace(base, validity="Unavailable", yaw_rad=float("nan")), 0, 0, "Unavailable"),
            (replace(base, validity="Invalid", clock_domain="Monotonic"), 0, 0, "InvalidData"),
            (replace(base, yaw_rad=float("nan")), 0, 0, "InvalidData"),
            (replace(base, body_yaw_rate_rad_s=float("inf")), 0, 0, "InvalidData"),
            (replace(base, yaw_rad=math.pi), 0, 0, "InvalidData"),
            (replace(base, yaw_rad=True), 0, 0, "InvalidData"),
            (replace(base, clock_domain="Monotonic", timestamp_us=1), 0, 0, "ClockMismatch"),
            (base, 0, 1, "ClockMismatch"),
            (replace(base, timestamp_us=1), 0, 0, "FutureTimestamp"),
            (base, 250_000, 0, "Usable"),
            (base, 250_001, 0, "Stale"),
            (replace(base, yaw_rad=-math.pi), 0, 0, "Usable"),
        )
        for sample, now, epoch, expected in cases:
            with self.subTest(expected=expected, sample=sample):
                self.assertEqual(check_fixture(sample, now, epoch), expected)

    def test_dropout_interval_and_reset_clear_availability(self):
        scenario = FixtureScenario("static", dropout_start_us=100_000,
                                   dropout_duration_us=200_000)
        self.assertEqual(scenario.step(100_000).validity, "Unavailable")
        self.assertEqual(scenario.step(199_999).validity, "Unavailable")
        self.assertEqual(scenario.step(1).validity, "Valid")
        old = scenario.snapshot()
        scenario.reset()
        self.assertEqual(check_fixture(old, 0, scenario.epoch), "ClockMismatch")
        self.assertEqual(scenario.snapshot().validity, "Valid")

    def test_invalid_configuration_and_time_overflow(self):
        for kwargs in ({"period_s": 0}, {"amplitude_rad": math.pi},
                       {"yaw_rad": float("nan")}, {"dropout_duration_us": 1}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                FixtureScenario(**kwargs)
        for dt in (0, -1, True, 0.01):
            with self.subTest(dt=dt), self.assertRaises(ValueError):
                FixtureScenario().step(dt)
        scenario = FixtureScenario("static")
        scenario.step(MAX_INTERNAL_TIME_US)
        with self.assertRaises(ValueError):
            scenario.step(1)


class EndpointTests(unittest.TestCase):
    def setUp(self):
        self.scenario = FixtureScenario("static")
        self.endpoint = SimulatorEndpoint(self.scenario)
        self.session = self.endpoint.new_session(0)

    def receive(self, raw):
        return self.session.receive(raw, t_ms=12_345, uptime_us=2_000_000)

    def test_get_status_exact_transaction_and_distinct_clocks_sequences(self):
        result = self.receive(command(seq=42))
        self.assertFalse(result.close)
        self.assertEqual(unpack(result.frames), [
            {"version": 1, "seq": 0, "msg_id": "ACK", "t_ms": 12_345,
             "data": {"ref_seq": 42, "accepted": True}},
            {"version": 1, "seq": 1, "msg_id": "SYSTEM_STATUS", "t_ms": 12_345,
             "data": {"mode": "STANDBY", "uptime_ms": 2000}},
        ])
        self.assertEqual(self.scenario.time_us, 0)

    def test_invalid_command_payload_and_unknown_command_keep_connection(self):
        for raw in (command(data={"extra": 1}), command(msg_id="PING"),
                    command(msg_id="SET_MODE"), command(msg_id="get_status")):
            with self.subTest(raw=raw):
                result = self.receive(raw)
                self.assertFalse(result.close)
                self.assertEqual([m["msg_id"] for m in unpack(result.frames)], ["ACK"])
                self.assertFalse(unpack(result.frames)[0]["data"]["accepted"])
        self.assertTrue(unpack(self.receive(command()).frames)[0]["data"]["accepted"])

    def test_reserved_direction_closes_without_response_or_later_dispatch(self):
        for name in ("ACK", "SYSTEM_STATUS", "ATTITUDE_DATA"):
            with self.subTest(name=name):
                session = self.endpoint.new_session(0)
                result = session.receive(command(msg_id=name) + command(),
                                         t_ms=0, uptime_us=0)
                self.assertTrue(result.close)
                self.assertEqual(result.frames, ())

    def test_valid_then_invalid_then_valid_preserves_only_prefix(self):
        result = self.receive(command(seq=4) + b'{"bad":true}\n' + command(seq=5))
        self.assertTrue(result.close)
        messages = unpack(result.frames)
        self.assertEqual([m["msg_id"] for m in messages], ["ACK", "SYSTEM_STATUS"])
        self.assertEqual(messages[0]["data"]["ref_seq"], 4)
        self.assertEqual(self.receive(command(seq=6)).frames, ())

    def test_valid_then_reserved_then_valid_preserves_only_prefix(self):
        result = self.receive(command() + command(msg_id="ACK") + command())
        self.assertTrue(result.close)
        self.assertEqual(len(result.frames), 2)

    def test_fragmented_and_batched_commands_in_order(self):
        raw = command(seq=7) + command(seq=3)
        self.assertEqual(self.receive(raw[:20]).frames, ())
        result = self.receive(raw[20:])
        messages = unpack(result.frames)
        self.assertEqual([m["seq"] for m in messages], [0, 1, 2, 3])
        self.assertEqual([m["data"]["ref_seq"] for m in messages if m["msg_id"] == "ACK"],
                         [7, 3])

    def test_invalid_envelope_closes_without_fabricated_ack(self):
        for raw in (b"\xff\n", b"[]\n", command().replace(b'"data":{}', b'"data":[]'),
                    b"x" * 1025, command().replace(b'"version":1', b'"version":1.0')):
            with self.subTest(raw=raw):
                result = self.endpoint.new_session(0).receive(raw, t_ms=0, uptime_us=0)
                self.assertTrue(result.close)
                self.assertEqual(result.frames, ())

    def test_publication_period_payload_and_no_catchup_burst(self):
        self.assertEqual(self.session.publish_due(t_ms=0, uptime_us=99_999), ())
        frames = self.session.publish_due(t_ms=1000, uptime_us=100_000)
        message = unpack(frames)[0]
        self.assertEqual(message["msg_id"], "ATTITUDE_DATA")
        self.assertEqual(message["data"], {"yaw_rad": 0.0, "yaw_rate_rad_s": 0.0})
        self.assertEqual(self.session.publish_due(t_ms=1000, uptime_us=100_000), ())
        self.assertEqual(len(self.session.publish_due(t_ms=2000, uptime_us=2_000_000)), 1)
        self.assertEqual(self.session.publish_due(t_ms=2000, uptime_us=2_000_001), ())

    def test_invalid_unavailable_future_stale_or_old_epoch_suppresses_attitude(self):
        original = self.scenario.snapshot()
        self.scenario.time_us = 300_000
        for sample in (None, original, replace(original, yaw_rad=float("nan")),
                       replace(original, timestamp_us=300_001),
                       replace(original, timestamp_us=300_000, epoch=10),
                       replace(original, validity="Unavailable")):
            with self.subTest(sample=sample):
                self.scenario._sample = sample
                self.assertEqual(self.endpoint.attitude(t_ms=0), ())
        result = self.receive(command())
        self.assertEqual([m["msg_id"] for m in unpack(result.frames)], ["ACK", "SYSTEM_STATUS"])

    def test_reconnection_keeps_process_sequence_and_resets_receive_buffer(self):
        self.receive(command())
        self.receive(command()[:10])
        new = self.endpoint.new_session(5_000_000)
        result = new.receive(command(seq=0), t_ms=5000, uptime_us=5_000_000)
        self.assertEqual([m["seq"] for m in unpack(result.frames)], [2, 3])
        self.assertEqual(unpack(result.frames)[1]["data"]["uptime_ms"], 5000)
        self.assertEqual(new.next_publication_us, 5_100_000)

    def test_sequence_exhaustion_never_wraps_or_partially_emits_transaction(self):
        self.endpoint.next_seq = MAX_WIRE_INTEGER
        result = self.receive(command())
        self.assertTrue(result.close)
        self.assertEqual(result.frames, ())
        self.assertTrue(self.endpoint.exhausted)
        self.assertTrue(self.endpoint.new_session(0).closed)

    def test_last_two_sequence_values_complete_transaction_then_close(self):
        self.endpoint.next_seq = MAX_WIRE_INTEGER - 1
        result = self.receive(command())
        self.assertEqual([m["seq"] for m in unpack(result.frames)],
                         [MAX_WIRE_INTEGER - 1, MAX_WIRE_INTEGER])
        self.assertTrue(result.close)

    def test_invalid_outgoing_clock_cannot_mutate_sender_sequence(self):
        for t_ms in (-1, True, 1.0, MAX_WIRE_INTEGER + 1):
            with self.subTest(t_ms=t_ms), self.assertRaises(ValueError):
                self.endpoint.emit((("ACK", {"ref_seq": 0, "accepted": True}),), t_ms)
        self.assertEqual(self.endpoint.next_seq, 0)

    def test_invalid_publisher_configuration_is_rejected_before_startup(self):
        for kwargs in ({"telemetry_period_us": 0}, {"telemetry_period_us": True},
                       {"max_age_us": -1}, {"max_age_us": True},
                       {"max_age_us": MAX_INTERNAL_TIME_US + 1}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                SimulatorEndpoint(self.scenario, **kwargs)
