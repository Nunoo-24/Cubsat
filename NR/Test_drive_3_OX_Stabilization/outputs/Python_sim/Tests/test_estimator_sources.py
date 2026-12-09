"""Pure policy tests for Cube estimator-source ablation safety gates."""
import unittest

from Ground_Station.ground_station.features.estimator.source_selection import (
    DEFAULT_SOURCES, SourceStatusReadback, build_source_selection, source_configurable,
    source_control_editable, stabilization_source_error,
)


class EstimatorSourceGateTests(unittest.TestCase):
    def test_source_controls_default_to_gyro_and_magnetometer_on_camera_off(self):
        self.assertEqual(DEFAULT_SOURCES, {
            "gyro_enabled": True, "magnetometer_enabled": True, "camera_enabled": False,
        })

    def test_configurability_is_read_from_applied_device_status(self):
        status = {**DEFAULT_SOURCES, "applied": True,
                  "gyro_configurable": False, "magnetometer_configurable": True,
                  "camera_configurable": False}
        self.assertFalse(source_configurable(status, "gyro_enabled"))
        self.assertTrue(source_configurable(status, "magnetometer_enabled"))
        self.assertFalse(source_configurable(status, "camera_enabled"))
        status["applied"] = False
        self.assertFalse(source_configurable(status, "magnetometer_enabled"))

    def test_only_applied_configurable_non_gyro_sources_are_editable(self):
        status = {**DEFAULT_SOURCES, "applied": True,
                  "gyro_configurable": True, "magnetometer_configurable": True,
                  "camera_configurable": False}
        self.assertFalse(source_control_editable(status, "gyro_enabled", supported=True))
        self.assertTrue(source_control_editable(status, "magnetometer_enabled", supported=True))
        self.assertFalse(source_control_editable(status, "camera_enabled", supported=True))
        self.assertFalse(source_control_editable(status, "magnetometer_enabled", supported=False))
        self.assertFalse(source_control_editable(status, "magnetometer_enabled", supported=True,
                                                 active=True))
        self.assertFalse(source_control_editable(status, "magnetometer_enabled", supported=True,
                                                 pending=True))

    def test_source_selection_preserves_gyro_and_locked_camera(self):
        status = {**DEFAULT_SOURCES, "applied": True,
                  "gyro_configurable": False, "magnetometer_configurable": True,
                  "camera_configurable": False}
        requested = {**DEFAULT_SOURCES, "gyro_enabled": False, "magnetometer_enabled": False,
                     "camera_enabled": True}
        self.assertEqual(build_source_selection(status, requested), {
            "gyro_enabled": True, "magnetometer_enabled": False, "camera_enabled": False,
        })
        self.assertIsNone(build_source_selection(status, DEFAULT_SOURCES))
        self.assertIsNone(build_source_selection({**status, "gyro_enabled": False}, requested))
        self.assertIsNone(build_source_selection(status, {**requested, "gyro_enabled": 1}))

    def test_async_status_readback_retries_boundedly(self):
        poll = SourceStatusReadback()
        poll.begin(10.0)
        self.assertEqual(poll.decision(10.0), "poll")
        poll.requested(10.0)
        self.assertEqual(poll.decision(10.1), "wait")
        self.assertEqual(poll.decision(10.25), "poll")
        poll.requested(10.25)
        self.assertEqual(poll.decision(10.5, in_flight=True), "wait")
        poll.rejected_or_missing(10.5)
        self.assertEqual(poll.decision(10.74), "wait")
        self.assertEqual(poll.decision(10.75), "poll")
        poll.attempts = poll.max_attempts
        self.assertEqual(poll.decision(11.0, in_flight=True), "wait")
        self.assertEqual(poll.decision(11.0), "timeout")
        self.assertEqual(poll.decision(14.0), "timeout")
        poll.reset()
        self.assertEqual(poll.decision(14.0), "idle")

    def test_unreported_or_unapplied_sources_inhibit_stabilization(self):
        self.assertIsNotNone(stabilization_source_error(None))
        self.assertIsNotNone(stabilization_source_error({**DEFAULT_SOURCES, "applied": False}))
        self.assertIsNotNone(stabilization_source_error({**DEFAULT_SOURCES, "applied": True}, pending=True))

    def test_gyro_propagation_is_required(self):
        sources = {**DEFAULT_SOURCES, "applied": True, "gyro_enabled": False}
        self.assertIn("Gyroscope", stabilization_source_error(sources))

    def test_at_least_one_directional_aid_is_required(self):
        sources = {**DEFAULT_SOURCES, "applied": True,
                   "magnetometer_enabled": False, "camera_enabled": False}
        self.assertIn("magnetometer or camera", stabilization_source_error(sources))

    def test_applied_gyro_with_either_aiding_source_allows_stabilization(self):
        for override in ({}, {"camera_enabled": False},
                         {"magnetometer_enabled": False, "camera_enabled": True}):
            with self.subTest(override=override):
                sources = {**DEFAULT_SOURCES, **override, "applied": True}
                self.assertIsNone(stabilization_source_error(sources))


if __name__ == "__main__":
    unittest.main()
