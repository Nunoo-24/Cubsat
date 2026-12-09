import base64
import socket
import unittest
import os
from unittest import mock

from Ground_Station.ground_station.transports.legacy_wifi_http import (
    CuboHttpDiagnosticsLink,
    _PS_SCRIPT,
    _fetch_powershell,
    _sanitize_snapshot,
    fetch_snapshot,
)
from Ground_Station.ground_station.transports.legacy_usb_console import parse_cubo_log_line


class TestCuboHttpDiagnostics(unittest.TestCase):
    def test_snapshot_whitelists_info_and_known_log_records(self):
        snapshot = _sanitize_snapshot({
            "info": {
                "versao": "9a1c297-dirty", "idf": "v6.1", "ip": "192.168.137.136",
                "rssi": -47, "uptime_s": 15.5, "mac": "secret-like-field",
                "montagem": {"private": "must not cross the bridge"},
            },
            "logs": [
                "I (10) cubo: diag bateria: A0 1.536 V -> 23.23 V (moteus 22.63 V)",
                "I (11) mcp2518fd: diag CAN0: modo 0 TEC=0 REC=0 | sem erros",
                "I (12) cubo: visao: 51 imagens, 0 falhas, 0 com alvo, 0 enviadas, pico 7/255",
                "I (12) cubo: private password is hidden",
            ],
        })
        self.assertEqual(set(snapshot["info"]), {"versao", "idf", "ip", "rssi", "uptime_s"})
        self.assertEqual(len(snapshot["logs"]), 3)
        updates, _ = parse_cubo_log_line(snapshot["logs"][0])
        self.assertEqual(updates["Battery voltage"], "23.23 V (pack)")
        camera, _ = parse_cubo_log_line(snapshot["logs"][2])
        self.assertEqual(camera["Camera frames processed"], "51")

    @unittest.skipUnless(os.environ.get("ADCS_LIVE_CUBE_TESTS") == "1",
                         "set ADCS_LIVE_CUBE_TESTS=1 for the read-only hardware HTTP probe")
    def test_power_shell_live_get_uses_only_whitelisted_snapshot(self):
        snapshot = fetch_snapshot("192.168.137.136", force_powershell=True)
        self.assertIn("versao", snapshot["info"])
        self.assertTrue(snapshot["logs"])
        self.assertLessEqual(len(snapshot["logs"]), 4096)
        self.assertNotIn("mac", snapshot["info"])

    def test_link_deduplicates_rolling_log_snapshots_and_rejects_writes(self):
        fixture = {
            "info": {"versao": "1.2.3", "rssi": -40, "uptime_s": 7.0},
            "logs": ["I (10) mcp2518fd: diag CAN0: modo 0 TEC=0 REC=0 | sem erros"],
        }
        link = CuboHttpDiagnosticsLink("127.0.0.1", interval=0.25, fetcher=lambda *_: fixture)
        chunk = link.recv(4096).decode()
        self.assertIn("App version: 1.2.3", chunk)
        self.assertIn("Wi-Fi RSSI: -40 dBm", chunk)
        self.assertEqual(chunk.count("diag CAN0"), 1)
        link._last_poll = 0
        link._buffer.clear()
        with self.assertRaises(socket.timeout):
            link.recv(4096)
        with self.assertRaisesRegex(OSError, "read-only"):
            link.sendall(b"command")

    def test_rejects_host_text_that_could_inject_into_power_shell(self):
        with self.assertRaises(ValueError):
            fetch_snapshot("cube'; Remove-Item *; '", force_powershell=True)

    @mock.patch("Ground_Station.ground_station.transports.legacy_wifi_http.shutil.which", return_value="powershell.exe")
    @mock.patch("Ground_Station.ground_station.transports.legacy_wifi_http.subprocess.run")
    def test_power_shell_bridge_uses_utf8_and_does_not_echo_localized_error(
            self, run, _which):
        run.return_value = mock.Mock(returncode=1, stdout="", stderr="localized failure")
        with self.assertRaisesRegex(OSError, "exit 1"):
            _fetch_powershell("cube.local", timeout=1)
        kwargs = run.call_args.kwargs
        self.assertEqual(kwargs["encoding"], "utf-8")
        self.assertEqual(kwargs["errors"], "replace")
        self.assertIn("OutputEncoding", _PS_SCRIPT)
        encoded_script = run.call_args.args[0][-1]
        decoded_script = base64.b64decode(encoded_script).decode("utf-16le")
        self.assertIn("OutputEncoding", decoded_script)


if __name__ == "__main__":
    unittest.main()
