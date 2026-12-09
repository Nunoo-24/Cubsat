import base64
from contextlib import redirect_stderr
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import tools.cubo_tcp_capture_proxy as proxy

from tools.cubo_tcp_capture_proxy import (
    _open_log,
    _validate_listen_port,
    _validate_target_ip,
    main,
    relay_streams,
)


class FakeSocket:
    def __init__(self, inbound=()):
        self.inbound = list(inbound)
        self.sent = bytearray()
        self.shutdown_calls = []

    def recv(self, _size):
        return self.inbound.pop(0)

    def sendall(self, payload):
        self.sent.extend(payload)

    def shutdown(self, how):
        self.shutdown_calls.append(how)


class TestCubeTcpCaptureProxy(unittest.TestCase):
    def test_loopback_only_and_port_validation(self):
        self.assertEqual(_validate_target_ip("192.168.4.1"), "192.168.4.1")
        with self.assertRaises(ValueError):
            _validate_target_ip("cube.local")
        with self.assertRaises(ValueError):
            _validate_listen_port(443)
        self.assertEqual(_validate_listen_port(15560), 15560)

    def test_transparent_duplex_capture_preserves_stream_bytes(self):
        outbound = b"can send 1 01020304\n\x00\xff"
        inbound = b"OK\n\x00\x7f"
        local_proxy = FakeSocket((outbound, b""))
        cube_proxy = FakeSocket((inbound, b""))
        readable_calls = 0

        def fake_select(readers, _writers, _exceptional):
            nonlocal readable_calls
            readable_calls += 1
            ready = [source for source in readers if source.inbound]
            return ready, [], []

        with mock.patch.object(proxy.select, "select", side_effect=fake_select):
            buffer = io.StringIO()
            relay_streams(local_proxy, cube_proxy, buffer, 7)
            self.assertGreaterEqual(readable_calls, 2)
        self.assertEqual(bytes(cube_proxy.sent), outbound)
        self.assertEqual(bytes(local_proxy.sent), inbound)
        self.assertEqual(local_proxy.shutdown_calls, [proxy.socket.SHUT_WR])
        self.assertEqual(cube_proxy.shutdown_calls, [proxy.socket.SHUT_WR])
        records = [json.loads(line) for line in buffer.getvalue().splitlines()]
        captures = {record["direction"]: base64.b64decode(record["payload_b64"])
                    for record in records if record["event"] == "captured"}
        self.assertEqual(captures["PC_TO_CUBE"], outbound)
        self.assertEqual(captures["CUBE_TO_PC"], inbound)
        forwarded = [record for record in records if record["event"] == "forwarded"]
        self.assertEqual({record["direction"] for record in forwarded},
                         {"PC_TO_CUBE", "CUBE_TO_PC"})

    def test_log_file_is_owner_only_and_never_overwrites(self):
        with mock.patch("pathlib.Path.mkdir") as mkdir, \
             mock.patch("tools.cubo_tcp_capture_proxy.os.open", return_value=321) as open_file, \
             mock.patch("tools.cubo_tcp_capture_proxy.os.fdopen", return_value=mock.MagicMock()) as fdopen, \
             mock.patch("tools.cubo_tcp_capture_proxy.os.chmod") as chmod:
            _open_log(Path("/tmp/proxy-test/capture.jsonl"))
        mkdir.assert_called_once()
        open_file.assert_called_once()
        self.assertEqual(open_file.call_args.args[1] & (os.O_CREAT | os.O_EXCL),
                         os.O_CREAT | os.O_EXCL)
        self.assertEqual(open_file.call_args.args[2], 0o600)
        chmod.assert_called_once_with(Path("/tmp/proxy-test/capture.jsonl"), 0o600)
        fdopen.assert_called_once()

    def test_log_creation_never_overwrites_existing_file(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "capture.jsonl"
            path.write_text("keep\n")
            with self.assertRaises(FileExistsError):
                _open_log(path)
            self.assertEqual(path.read_text(), "keep\n")

    def test_forwarding_requires_explicit_flag(self):
        stderr = io.StringIO()
        with redirect_stderr(stderr), self.assertRaises(SystemExit) as error:
            main(["--target-ip", "192.168.4.1", "--cube-port", "5560",
                  "--log", "capture.jsonl"])
        self.assertEqual(error.exception.code, 2)
        self.assertIn("--enable-transparent-forwarding", stderr.getvalue())


if __name__ == "__main__":
    unittest.main()
