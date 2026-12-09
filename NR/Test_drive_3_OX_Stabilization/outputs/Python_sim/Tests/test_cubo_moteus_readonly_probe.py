import base64
import json
import os
from pathlib import Path
import socket
import tempfile
import unittest

from tools.cubo_moteus_readonly_probe import (
    QUERY_LINE,
    probe_once,
)


class FakeConnection:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.sent = []
        self.timeouts = []

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        return False

    def settimeout(self, value):
        self.timeouts.append(value)

    def sendall(self, data):
        self.sent.append(data)

    def recv(self, _size):
        if self.chunks:
            return self.chunks.pop(0)
        raise socket.timeout()


class TestCuboMoteusReadonlyProbe(unittest.TestCase):
    def test_sends_only_fixed_query_and_labels_unparsed_bytes_unverified(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "query.jsonl"
            connection = FakeConnection([b"ACK\n", b"FRAME:010203\n"])

            def connector(address, timeout):
                self.assertEqual(address, ("192.0.2.10", 5560))
                self.assertEqual(timeout, 1.0)
                return connection

            result, count = probe_once(
                "192.0.2.10", 5560, 1.0, path, connector=connector,
            )

            self.assertEqual((result, count), ("reply_bytes_unclassified", 17))
            self.assertEqual(connection.sent, [QUERY_LINE])
            row = json.loads(path.read_text())
            self.assertEqual(row["result"], "reply_bytes_unclassified")
            self.assertEqual(base64.b64decode(row["response_b64"]),
                             b"ACK\nFRAME:010203\n")
            self.assertEqual(row["response_bytes"], 17)
            self.assertEqual(os.stat(path).st_mode & 0o777, 0o600)

            with self.assertRaises(FileExistsError):
                probe_once("192.0.2.10", 5560, 1.0, path,
                           connector=connector)

    def test_bridge_ok_is_not_labeled_as_controller_response(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "query.jsonl"
            connection = FakeConnection([b"OK\n"])

            result, count = probe_once(
                "192.0.2.10", 5560, 0.1, path,
                connector=lambda _address, timeout: connection,
            )

            self.assertEqual((result, count), ("bridge_ack_only", 3))
            row = json.loads(path.read_text())
            self.assertEqual(row["result"], "bridge_ack_only")

    def test_connection_error_is_recorded_without_socket_details(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "query.jsonl"

            def connector(_address, timeout):
                raise OSError("private platform detail")

            result, count = probe_once(
                "192.0.2.10", 5561, 1.0, path, connector=connector,
            )

            self.assertEqual((result, count), ("connection_error", 0))
            contents = path.read_text()
            row = json.loads(contents)
            self.assertEqual(row["error"], "OSError")
            self.assertNotIn("private platform detail", contents)

    def test_rejects_non_ipv4_target_invalid_port_and_unbounded_timeout(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "query.jsonl"
            for args in (
                ("cube.local", 5560, 1.0),
                ("192.0.2.10", 5555, 1.0),
                ("192.0.2.10", 5560, 5.1),
            ):
                with self.subTest(args=args), self.assertRaises(ValueError):
                    probe_once(*args, path)
            self.assertFalse(path.exists())


if __name__ == "__main__":
    unittest.main()
