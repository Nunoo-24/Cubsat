import unittest

from tools.ground_station_motor_watch import parse_options


class GroundStationMotorWatchOptionsTests(unittest.TestCase):
    def test_default_is_read_only(self):
        path, read_config, read_missing, writable = parse_options([])
        self.assertEqual(str(path), "chat_outputs/ground_station_motor_watch.jsonl")
        self.assertFalse(read_config)
        self.assertFalse(read_missing)
        self.assertFalse(writable)

    def test_writable_session_requires_explicit_flag(self):
        _path, _read_config, _read_missing, writable = parse_options([
            "--writable", "capture.jsonl"])
        self.assertTrue(writable)

    def test_writable_mode_rejects_controller_config_queries(self):
        with self.assertRaises(ValueError):
            parse_options(["--writable", "--read-config", "capture.jsonl"])

    def test_ambiguous_modes_and_extra_paths_are_rejected(self):
        with self.assertRaises(ValueError):
            parse_options(["--read-config", "--read-config-missing"])
        with self.assertRaises(ValueError):
            parse_options(["one.jsonl", "two.jsonl"])


if __name__ == "__main__":
    unittest.main()
