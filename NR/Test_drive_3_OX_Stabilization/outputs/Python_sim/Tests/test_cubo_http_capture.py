import json
import os
from pathlib import Path
import tempfile
import unittest

from tools.cubo_http_capture import capture


class TestCuboHttpCapture(unittest.TestCase):
    def test_records_sanitized_snapshots_with_restrictive_new_file(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "capture.jsonl"
            calls = []

            def fetcher(host, timeout):
                calls.append((host, timeout))
                return {"info": {"versao": "test"}, "logs": []}

            successes, failures = capture(
                "192.0.2.10", 2, 0.1, 0.5, path,
                fetcher=fetcher, sleeper=lambda _delay: None,
            )

            self.assertEqual((successes, failures), (2, 0))
            self.assertEqual(calls, [("192.0.2.10", 0.5)] * 2)
            rows = [json.loads(line) for line in path.read_text().splitlines()]
            self.assertEqual([row["sample"] for row in rows], [1, 2])
            self.assertEqual(rows[0]["requests"], ["GET /info", "GET /log"])
            self.assertEqual(rows[0]["snapshot"]["info"], {"versao": "test"})
            self.assertEqual(os.stat(path).st_mode & 0o777, 0o600)

            with self.assertRaises(FileExistsError):
                capture("192.0.2.10", 1, 0.1, 0.5, path,
                        fetcher=fetcher, sleeper=lambda _delay: None)

    def test_records_failed_samples_without_response_content(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "capture.jsonl"

            def fetcher(_host, _timeout):
                raise OSError("private response text must not be copied")

            successes, failures = capture(
                "cube.local", 1, 0.1, 0.5, path,
                fetcher=fetcher, sleeper=lambda _delay: None,
            )

            self.assertEqual((successes, failures), (0, 1))
            row = json.loads(path.read_text())
            self.assertEqual(row["result"], "error")
            self.assertEqual(row["error"], "OSError")
            self.assertNotIn("private response", path.read_text())

    def test_rejects_unbounded_sampling_and_invalid_host(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "capture.jsonl"
            with self.assertRaises(ValueError):
                capture("192.0.2.10", 3601, 0.1, 0.5, path)
            with self.assertRaises(ValueError):
                capture("bad;host", 1, 0.1, 0.5, path)
            self.assertFalse(path.exists())


if __name__ == "__main__":
    unittest.main()
