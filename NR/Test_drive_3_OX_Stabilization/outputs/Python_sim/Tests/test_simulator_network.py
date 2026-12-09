"""Opt-in real loopback TCP tests; no Ground Station or hardware required.

Set ADCS_NETWORK_TESTS=1 to run. A permission failure then fails the test rather
than being reported as a successful network check.
"""
import os
import socket
import subprocess
import sys
import threading
import time
import unittest

from Simulator.endpoint import SimulatorEndpoint
from Simulator.fixtures import FixtureScenario
from Simulator.server import SimulatorServer
from Shared.python.tmtc_protocol import (
    MAX_WIRE_INTEGER, create_message, decode_message, encode_message,
    validate_message,
)


def request(seq=0, msg_id="GET_STATUS", data=None):
    return encode_message(create_message(
        seq, msg_id, {} if data is None else data, t_ms=0))


class Reader:
    def __init__(self, sock):
        self.sock = sock
        self.pending = bytearray()

    def one(self):
        while b"\n" not in self.pending:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise EOFError("connection closed")
            self.pending.extend(chunk)
        frame, _, tail = self.pending.partition(b"\n")
        self.pending = bytearray(tail)
        message = decode_message(bytes(frame) + b"\n")
        validate_message(message)
        return message

    def closed_messages(self):
        messages = []
        while True:
            try:
                messages.append(self.one())
            except EOFError:
                self_test_tail = bytes(self.pending)
                if self_test_tail:
                    raise AssertionError("server closed with a truncated response")
                return messages


@unittest.skipUnless(os.environ.get("ADCS_NETWORK_TESTS") == "1",
                     "set ADCS_NETWORK_TESTS=1 for real loopback TCP checks")
class SimulatorTCPTests(unittest.TestCase):
    def setUp(self):
        self.endpoint = SimulatorEndpoint(FixtureScenario("unavailable"))
        self.server = SimulatorServer(self.endpoint, port=0)
        self.stop = threading.Event()
        self.errors = []
        self.clients = []
        try:
            self.server.start()
        except BaseException:
            self.server.close()
            raise
        def run():
            try:
                self.server.serve(self.stop)
            except BaseException as error:
                self.errors.append(error)
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()

    def tearDown(self):
        for client in self.clients:
            client.close()
        self.stop.set()
        self.thread.join(timeout=3)
        self.assertFalse(self.thread.is_alive(), "server failed to stop")
        self.assertEqual(self.errors, [])

    def connect(self):
        client = socket.create_connection(self.server.address, timeout=2)
        self.clients.append(client)
        return client, Reader(client)

    def wait_disconnected(self):
        deadline = time.monotonic() + 2
        while self.server.connection is not None and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertIsNone(self.server.connection)

    def test_status_works_without_any_attitude_or_onboard_process(self):
        client, reader = self.connect()
        client.sendall(request(seq=83))
        ack, status = reader.one(), reader.one()
        self.assertEqual(ack["data"], {"ref_seq": 83, "accepted": True})
        self.assertEqual(status["data"]["mode"], "STANDBY")
        self.assertEqual((ack["seq"], status["seq"]), (0, 1))
        client.settimeout(0.15)
        with self.assertRaises(socket.timeout):
            reader.one()

    def test_cli_process_runs_from_repository_root(self):
        # Reserve a local test port before spawning the real module entry point.
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        process = subprocess.Popen(
            [sys.executable, "-B", "-m", "Simulator", "--profile", "unavailable",
             "--port", str(port)], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        client = None
        try:
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline and process.poll() is None:
                try:
                    client = socket.create_connection(("127.0.0.1", port), timeout=0.2)
                    break
                except (ConnectionRefusedError, TimeoutError):
                    time.sleep(0.01)
            if client is None:
                if process.poll() is None:
                    process.terminate()
                _, error_output = process.communicate(timeout=3)
                self.fail("CLI did not start a TCP listener: " +
                          error_output.decode(errors="replace"))
            client.settimeout(2)
            client.sendall(b'{"version":1,"seq":0,"msg_id":"GET_STATUS",'
                           b'"t_ms":0,"data":{}}\n')
            reader = Reader(client)
            self.assertEqual(reader.one()["data"], {"ref_seq": 0, "accepted": True})
            self.assertEqual(reader.one()["data"]["mode"], "STANDBY")
        finally:
            if client is not None:
                client.close()
            if process.poll() is None:
                process.terminate()
            process.communicate(timeout=3)

    def test_negative_ack_keeps_connection_for_next_query(self):
        client, reader = self.connect()
        client.sendall(request(seq=2, data={"extra": True}) +
                       request(seq=3, msg_id="PING") + request(seq=4))
        messages = [reader.one() for _ in range(4)]
        self.assertEqual([m["msg_id"] for m in messages],
                         ["ACK", "ACK", "ACK", "SYSTEM_STATUS"])
        self.assertEqual([m["data"]["accepted"] for m in messages[:3]], [False, False, True])

    def test_fragmented_and_batched_input(self):
        client, reader = self.connect()
        raw = encode_message(create_message(8, "GET_STATUS", {}, t_ms=0,)) + request(seq=9)
        for piece in (raw[:1], raw[1:17], raw[17:52], raw[52:]):
            client.sendall(piece)
        messages = [reader.one() for _ in range(4)]
        self.assertEqual([m["seq"] for m in messages], [0, 1, 2, 3])
        self.assertEqual([m["data"]["ref_seq"] for m in messages[::2]], [8, 9])

    def test_valid_prefix_survives_fatal_frame_then_session_closes(self):
        client, reader = self.connect()
        client.sendall(request(seq=5) + b"malformed\n" + request(seq=6))
        messages = reader.closed_messages()
        self.assertEqual([m["msg_id"] for m in messages], ["ACK", "SYSTEM_STATUS"])
        self.assertEqual(messages[0]["data"]["ref_seq"], 5)

    def test_invalid_or_reserved_input_closes_without_reply(self):
        malformed = (
            b"\xff\n", b"x" * 1025, b"[]\n",
            request().replace(b'"data":{}', b'"data":[]'),
            request().replace(b'"seq":0', b'"seq":9007199254740992'),
            request(msg_id="ACK"), request(msg_id="SYSTEM_STATUS"),
            request(msg_id="ATTITUDE_DATA"),
        )
        for raw in malformed:
            with self.subTest(raw=raw[:80]):
                client, reader = self.connect()
                client.sendall(raw)
                self.assertEqual(reader.closed_messages(), [])
                self.wait_disconnected()
                client.close()

    def test_half_close_drains_prior_responses_without_reply_to_truncated_tail(self):
        client, reader = self.connect()
        client.sendall(request(seq=12) + b'{"version":')
        client.shutdown(socket.SHUT_WR)
        messages = reader.closed_messages()
        self.assertEqual([m["msg_id"] for m in messages], ["ACK", "SYSTEM_STATUS"])

    def test_manual_reconnect_preserves_output_sequence_and_uptime(self):
        first, first_reader = self.connect()
        first.sendall(request())
        previous = [first_reader.one(), first_reader.one()]
        first.close()
        self.wait_disconnected()
        second, second_reader = self.connect()
        second.sendall(request(seq=0))
        current = [second_reader.one(), second_reader.one()]
        self.assertEqual([m["seq"] for m in current], [2, 3])
        self.assertGreaterEqual(current[1]["data"]["uptime_ms"],
                                previous[1]["data"]["uptime_ms"])

    def test_only_one_gs_connection_is_active(self):
        first, reader = self.connect()
        first.sendall(request())
        reader.one()
        reader.one()
        second, other = self.connect()
        self.assertEqual(other.closed_messages(), [])
        first.sendall(request(seq=1))
        self.assertEqual(reader.one()["data"], {"ref_seq": 1, "accepted": True})
        self.assertEqual(reader.one()["msg_id"], "SYSTEM_STATUS")

    def test_static_zero_attitude_is_sent_at_publication_opportunities(self):
        self.endpoint.scenario = FixtureScenario("static")
        client, reader = self.connect()
        messages = [reader.one() for _ in range(4)]
        self.assertEqual([m["msg_id"] for m in messages], ["ATTITUDE_DATA"] * 4)
        self.assertEqual([m["seq"] for m in messages], [0, 1, 2, 3])
        for message in messages:
            self.assertEqual(message["data"], {"yaw_rad": 0.0, "yaw_rate_rad_s": 0.0})
        self.assertGreaterEqual(messages[-1]["t_ms"] - messages[0]["t_ms"], 200)
        self.assertEqual([m["t_ms"] for m in messages],
                         sorted(m["t_ms"] for m in messages))

    def test_dropout_suppresses_attitude_long_enough_for_staleness_then_recovers(self):
        self.endpoint.scenario = FixtureScenario(
            "static", dropout_start_us=300_000, dropout_duration_us=700_000)
        client, reader = self.connect()
        first, second, recovered = reader.one(), reader.one(), reader.one()
        self.assertEqual([m["msg_id"] for m in (first, second, recovered)],
                         ["ATTITUDE_DATA"] * 3)
        self.assertGreaterEqual(recovered["t_ms"] - second["t_ms"], 500)
        self.assertGreaterEqual(self.endpoint.scenario.time_us, 1_000_000)

    def test_sender_sequence_exhaustion_drains_last_transaction_and_stops(self):
        self.endpoint.next_seq = MAX_WIRE_INTEGER - 1
        client, reader = self.connect()
        client.sendall(request())
        messages = reader.closed_messages()
        self.assertEqual([m["seq"] for m in messages],
                         [MAX_WIRE_INTEGER - 1, MAX_WIRE_INTEGER])
        self.thread.join(timeout=2)
        self.assertFalse(self.thread.is_alive())

    def test_many_batched_queries_preserve_response_order_with_bounded_output(self):
        client, reader = self.connect()
        client.sendall(b"".join(request(seq=index) for index in range(300)))
        for index in range(300):
            ack, status = reader.one(), reader.one()
            self.assertEqual(ack["data"]["ref_seq"], index)
            self.assertEqual((ack["seq"], status["seq"]), (2 * index, 2 * index + 1))
            if self.server.connection is not None:
                self.assertLessEqual(len(self.server.connection.pending), 65_536)
