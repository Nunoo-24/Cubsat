"""Offline-only audit of diagnostic summaries (synthetic unit fixtures)."""
import json
import unittest

from tools.bench_evidence import analyze_attitude, analyze_gyro


def line(sent, sample, validity=1, q=None):
    data = {"schema": 1, "validity": validity, "sent_us": sent,
            "sample_us": sample, "q": q if q is not None else [1, 0, 0, 0],
            "rates": [0, 0, 0]}
    return "BENCH_ATTITUDE " + json.dumps(data)


class BenchEvidenceTests(unittest.TestCase):
    def test_availability_and_timestamp_boundaries(self):
        lines = ["unrelated stdout", line(10, 0, 0, [0, 0, 0, 0]),
                 line(20, 15), line(30, 15), line(40, 14),
                 line(600010, 10), line(100, 80), line(120, 130),
                 line(130, 120, q=[0, 0, 0, 0])]
        report = analyze_attitude(lines)
        self.assertEqual(report["records"], 8)
        self.assertEqual(report["valid"], 5)
        self.assertEqual(report["not_valid"], 1)
        self.assertEqual(report["unavailable"], 1)
        self.assertEqual(report["invalid"], 0)
        self.assertEqual(report["rejected"], 2)
        self.assertEqual(report["boot_resets_observed"], 1)
        self.assertEqual(report["duplicate_valid_samples"], 1)
        self.assertEqual(report["backward_valid_samples"], 2)
        self.assertEqual(report["valid_but_stale_at_emission"], 1)
        self.assertEqual(report["max_valid_age_us"], 600000)

    def test_initialized_but_invalid_is_reported_separately(self):
        report = analyze_attitude([line(10, 0, 0), line(20, 20),
                                   line(50, 50, 2, [0, 0, 0, 0])])
        self.assertEqual(report["unavailable"], 1)
        self.assertEqual(report["invalid"], 1)
        self.assertEqual(report["first_valid_sent_us"], 20)
        self.assertEqual(report["first_invalid_after_valid_sent_us"], 50)

    def test_gyro_summary_uses_independent_residual(self):
        record = {
            "calibration": {"samples": 20, "bias_rad_s": [0.04, -0.03, 0.02]},
            "independent_validation": {"samples": 10, "corrected_mean_rad_s": [0.001, -0.002, 0.003]},
            "verification_max_abs_mean_rad_s": 0.005,
        }
        self.assertTrue(analyze_gyro(record)["independent_mean_within_recorded_limit"])
        record["independent_validation"]["corrected_mean_rad_s"][0] = 0.006
        self.assertFalse(analyze_gyro(record)["independent_mean_within_recorded_limit"])
