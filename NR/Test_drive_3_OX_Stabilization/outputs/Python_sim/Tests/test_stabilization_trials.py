import math
import unittest

from Ground_Station.ground_station.features.stabilization.trials import (
    FiveRunCampaign,
    StabilizationSample,
    TrialCriteria,
    TrialResult,
    evaluate_stabilization_trial,
)


def sample(t, q=(1.0, 0.0, 0.0, 0.0), **kwargs):
    values = dict(timestamp_us=t, quaternion_wxyz=q, imu_age_us=1000,
                  motor_age_us=2000, wheel_speed_rad_s=(0.0, 0.0, 0.0))
    values.update(kwargs)
    return StabilizationSample(**values)


class StabilizationTrialTests(unittest.TestCase):
    def setUp(self):
        self.criteria = TrialCriteria(attitude_tolerance_deg=1.0,
                                      settle_deadline_s=5.0,
                                      hold_duration_s=3.0,
                                      max_sample_gap_us=1_000_000)

    def test_requires_settle_then_full_hold_window(self):
        five_deg = (math.cos(math.radians(2.5)), 0.0, 0.0, math.sin(math.radians(2.5)))
        samples = [sample(0, five_deg), sample(1_000_000, five_deg)]
        samples.extend(sample(t * 1_000_000, (-1.0, 0.0, 0.0, 0.0))
                       for t in range(2, 7))
        result = evaluate_stabilization_trial((1, 0, 0, 0), 0, samples, self.criteria)
        self.assertTrue(result.passed)
        self.assertEqual(result.settle_time_s, 2.0)
        self.assertLess(result.max_hold_error_deg, 1e-5)

    def test_out_of_band_during_hold_fails(self):
        q_error = (math.cos(math.radians(1.5)), 0.0, 0.0, math.sin(math.radians(1.5)))
        samples = [sample(t * 1_000_000, q_error if t in (0, 1, 2, 4) else (1, 0, 0, 0))
                   for t in range(7)]
        result = evaluate_stabilization_trial((1, 0, 0, 0), 0, samples, self.criteria)
        self.assertFalse(result.passed)
        self.assertIsNone(result.settle_time_s)

    def test_simulator_data_cannot_count_as_hardware_acceptance(self):
        result = evaluate_stabilization_trial((1, 0, 0, 0), 0,
            [sample(t * 1_000_000, source="Simulated") for t in range(4)], self.criteria)
        self.assertFalse(result.passed)
        self.assertIn("non-hardware", result.reason)

    def test_stale_feedback_and_device_fault_fail(self):
        stale = [sample(t * 1_000_000, motor_age_us=200_000) for t in range(4)]
        result = evaluate_stabilization_trial((1, 0, 0, 0), 0, stale, self.criteria)
        self.assertEqual(result.reason, "motor feedback stale or invalid")
        faulty = [sample(t * 1_000_000, fault="wheel fault") for t in range(4)]
        result = evaluate_stabilization_trial((1, 0, 0, 0), 0, faulty, self.criteria)
        self.assertEqual(result.reason, "device fault: wheel fault")

    def test_gap_resets_continuity(self):
        samples = [sample(0), sample(1_000_000), sample(3_000_001), sample(4_000_000)]
        result = evaluate_stabilization_trial((1, 0, 0, 0), 0, samples, self.criteria)
        self.assertEqual(result.reason, "telemetry gap exceeded continuity limit")

    def test_campaign_needs_five_consecutive_passes(self):
        campaign = FiveRunCampaign()
        passed = TrialResult(True, "ok", 1.0, 0.5, 10)
        failed = TrialResult(False, "fault", None, None, 2)
        for _ in range(4):
            self.assertFalse(campaign.record(passed))
        campaign.record(failed)
        self.assertEqual(campaign.consecutive_passes, 0)
        for _ in range(4):
            self.assertFalse(campaign.record(passed))
        self.assertTrue(campaign.record(passed))
        self.assertTrue(campaign.complete)


if __name__ == "__main__":
    unittest.main()
