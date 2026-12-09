"""Pure-Python tests for three-face IMU alignment and display attitude math."""
import math
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import Ground_Station.ground_station.features.calibration.virtual_cube_calibration as calibration_module
from Ground_Station.ground_station.visualization.attitude_math import quaternion_matrix, rotate
from Ground_Station.ground_station.features.calibration.virtual_cube_calibration import (
    CalibrationError, average_stationary_window, estimate_attitude,
    AttitudeTracker, FaceCalibrationSession, face_up_quaternion,
    load_face_calibration, save_face_calibration,
    default_calibration_path,
    cube_calibration_transfer_payload,
    magnetic_reference_from_initial_pose, solve_partial_sensor_to_body, solve_sensor_to_body,
    triad_body_to_world,
)


def q_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def transpose(matrix):
    return tuple(tuple(matrix[j][i] for j in range(3)) for i in range(3))


class FaceCalibrationTests(unittest.TestCase):
    @staticmethod
    def valid_captures():
        g = 9.80665
        return [
            {"face": "+X", "timestamp_us": 1_000_000, "accel": [g, 0, 0],
             "gyro_bias": [0.001, 0.0, 0.0], "mag": [20e-6, 0.0, -40e-6]},
            {"face": "+Y", "timestamp_us": 1_500_000, "accel": [0, g, 0],
             "gyro_bias": [0.0, 0.001, 0.0], "mag": [20e-6, 0.0, -40e-6]},
            {"face": "+Z", "timestamp_us": 2_000_000, "accel": [0, 0, g],
             "gyro_bias": [0.0, 0.0, 0.001], "mag": [20e-6, 0.0, -40e-6]},
        ]

    def test_saved_calibration_round_trips_and_revalidates_all_faces(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "cube-calibration.json"
            save_face_calibration(path, self.valid_captures())
            restored = load_face_calibration(path)
        self.assertEqual(restored.phase, "done")
        self.assertEqual(set(restored.face_states.values()), {"green"})
        self.assertEqual(restored.result["timestamp_us"], 2_000_000)
        self.assertAlmostEqual(restored.result["gyro_bias_sensor"][0], 1 / 3000)

    def test_live_capture_mapping_saves_in_timestamp_order(self):
        captures = self.valid_captures()
        # The live FaceCalibrationSession stores captures by face; its map
        # insertion order must not be required by the persistence API.
        live_mapping = {capture["face"]: capture for capture in reversed(captures)}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "cube-calibration.json"
            save_face_calibration(path, live_mapping)
            restored = load_face_calibration(path)
        self.assertEqual([capture["face"] for capture in restored.result["captures"]],
                         ["+X", "+Y", "+Z"])
        self.assertEqual([capture["timestamp_us"] for capture in restored.result["captures"]],
                         [1_000_000, 1_500_000, 2_000_000])

    def test_default_path_falls_back_to_writable_project_storage_and_round_trips(self):
        with tempfile.TemporaryDirectory() as directory:
            project = Path(directory) / "project"
            module_path = project / "Ground_Station" / "ground_station" / "features" / "calibration" / "virtual_cube_calibration.py"
            module_path.parent.mkdir(parents=True)
            home = Path(directory) / "readonly-home"
            home.mkdir()
            with mock.patch.object(calibration_module, "__file__", str(module_path)), \
                    mock.patch.object(Path, "home", return_value=home), \
                    mock.patch.object(calibration_module.os, "access", return_value=False):
                path = default_calibration_path()
                self.assertEqual(path, project / ".cube_adcs_calibration.json")
                save_face_calibration(path, self.valid_captures())
                restored = load_face_calibration(path)
            self.assertTrue(path.is_file())
            self.assertEqual(restored.phase, "done")

    def test_cube_transfer_payload_matches_flat_tmtc_schema(self):
        restored = FaceCalibrationSession()
        restored.restore(self.valid_captures())
        payload = cube_calibration_transfer_payload(restored.result)
        self.assertEqual(payload["schema_version"], 1)
        self.assertEqual(payload["frame"], "CUBE_BODY_SENSOR_TO_BODY_MAGNETIC_NEU")
        self.assertAlmostEqual(payload["m00"], 1.0, places=6)
        self.assertAlmostEqual(payload["gbx"], 1 / 3000)
        self.assertAlmostEqual(payload["mrx"], 40e-6)

    def test_saved_calibration_rejects_corruption_instead_of_marking_done(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "cube-calibration.json"
            save_face_calibration(path, self.valid_captures())
            captures = self.valid_captures()
            captures[0]["face"] = []
            path.write_text(json.dumps({"schema": 1, "captures": captures}), encoding="utf-8")
            with self.assertRaisesRegex(CalibrationError, "invalid or duplicate face"):
                load_face_calibration(path)

    def test_aligned_sensor_returns_identity_mount(self):
        g = 9.80665
        rotation = solve_sensor_to_body({
            "+X": (g, 0, 0), "-Y": (0, -g, 0), "+Z": (0, 0, g),
        })
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(rotation[i][j], 1.0 if i == j else 0.0)

    def test_solves_sensor_axes_rotated_from_cube(self):
        # Sensor->body rotation of 90 degrees about body Z.
        sensor_to_body = ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
        body_to_sensor = transpose(sensor_to_body)
        g = 9.80665
        captures = {}
        for face, normal in (("+X", (1, 0, 0)), ("+Y", (0, 1, 0)), ("+Z", (0, 0, 1))):
            captures[face] = tuple(g * x for x in rotate(body_to_sensor, normal))
        solved = solve_sensor_to_body(captures)
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(solved[i][j], sensor_to_body[i][j], places=7)

    def test_partial_one_face_sets_shortest_arc_and_maps_measured_up(self):
        g = 9.80665
        rotation = solve_partial_sensor_to_body({"+X": (0, g, 0)})
        mapped = rotate(rotation, (0, 1, 0))
        for actual, target in zip(mapped, (1, 0, 0)):
            self.assertAlmostEqual(actual, target, places=7)
        self.assertAlmostEqual(rotation[0][0] * rotation[1][1] -
                               rotation[0][1] * rotation[1][0], 1.0, places=7)

    def test_partial_one_face_handles_opposite_vectors(self):
        g = 9.80665
        rotation = solve_partial_sensor_to_body({"+X": (-g, 0, 0)})
        mapped = rotate(rotation, (-1, 0, 0))
        for actual, target in zip(mapped, (1, 0, 0)):
            self.assertAlmostEqual(actual, target, places=7)

    def test_partial_two_faces_solves_full_proper_rotation(self):
        sensor_to_body = ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
        body_to_sensor = transpose(sensor_to_body)
        g = 9.80665
        captures = {
            face: tuple(g * x for x in rotate(body_to_sensor, normal))
            for face, normal in (("+X", (1, 0, 0)), ("+Y", (0, 1, 0)))
        }
        solved = solve_partial_sensor_to_body(captures)
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(solved[i][j], sensor_to_body[i][j], places=7)

    def test_partial_two_faces_rejects_repeated_axis_and_inconsistent_pair(self):
        g = 9.80665
        with self.assertRaisesRegex(CalibrationError, "different cube axes"):
            solve_partial_sensor_to_body({"+X": (g, 0, 0), "-X": (-g, 0, 0)})
        with self.assertRaisesRegex(CalibrationError, "does not agree"):
            solve_partial_sensor_to_body({"+X": (g, 0, 0), "+Y": (g * 0.7, g * 0.7, 0)})

    def test_rejects_duplicate_axes_wrong_gravity_and_inconsistent_third_face(self):
        g = 9.80665
        with self.assertRaisesRegex(CalibrationError, "X, Y and Z"):
            solve_sensor_to_body({"+X": (g, 0, 0), "-X": (-g, 0, 0), "+Z": (0, 0, g)})
        with self.assertRaisesRegex(CalibrationError, "magnitude"):
            solve_sensor_to_body({"+X": (4, 0, 0), "+Y": (0, g, 0), "+Z": (0, 0, g)})
        with self.assertRaisesRegex(CalibrationError, "do not agree"):
            solve_sensor_to_body({"+X": (g, 0, 0), "+Y": (0, g, 0), "+Z": (0, 0, -g)})

    def test_stationary_window_returns_means_and_gyro_bias(self):
        samples = [((0.01, -0.02, 9.80), (0.001, -0.002, 0.003)) for _ in range(25)]
        result = average_stationary_window(samples)
        self.assertAlmostEqual(result["accel"][2], 9.80)
        self.assertAlmostEqual(result["gyro_bias"][1], -0.002)
        self.assertAlmostEqual(result["accel_std"], 0.0)

    def test_stationary_window_rejects_motion(self):
        samples = [((0, 0, 9.8), (0.2, 0, 0)) for _ in range(25)]
        with self.assertRaisesRegex(CalibrationError, "keep it still"):
            average_stationary_window(samples)

    def test_stationary_window_discards_brief_settling_spike(self):
        g = 9.80665
        samples = [((0.01, -0.02, 9.80), (0.001, -0.002, 0.003)) for _ in range(40)]
        samples[3] = ((0, 0, 9.8), (0.4, 0.0, 0.0))
        result = average_stationary_window(samples)
        self.assertEqual(result["rejected_samples"], 1)
        self.assertEqual(result["total_samples"], 40)
        self.assertAlmostEqual(result["accel"][2], 9.80)

    def test_stationary_window_still_rejects_sustained_motion(self):
        samples = [((0, 0, 9.8), (0.2, 0, 0)) for _ in range(8)]
        samples.extend([((0, 0, 9.8), (0.001, 0, 0)) for _ in range(22)])
        with self.assertRaisesRegex(CalibrationError, "keep it still"):
            average_stationary_window(samples)

    def test_session_countdown_face_states_and_three_axis_completion(self):
        g = 9.80665
        session = FaceCalibrationSession()
        session.start()
        session.select_face("+X", 10.0)
        self.assertEqual(session.phase, "capturing")
        self.assertEqual(session.face_states["+X"], "yellow")
        self.assertAlmostEqual(session.remaining(11.0), 4.0)
        stationary = [((g, 0, 0), (0.001, 0.0, 0.0)) for _ in range(25)]
        mags = [(20e-6, 0.0, -40e-6)] * 10
        with self.assertRaisesRegex(CalibrationError, "countdown"):
            session.capture(stationary, mags, 14.9)
        session.capture(stationary, mags, 15.0, 1_000_000)
        self.assertEqual(session.face_states["+X"], "green")
        self.assertEqual(session.phase, "select")
        with self.assertRaisesRegex(CalibrationError, "axis X"):
            session.select_face("-X", 16.0)
        session.select_face("+Y", 16.0)
        session.capture([((0, g, 0), (0, 0.001, 0))] * 25, mags, 21.0, 1_500_000)
        session.select_face("+Z", 22.0)
        mags_latest = [(0.0, 20e-6, -40e-6)] * 10
        result = session.capture([((0, 0, g), (0, 0, 0.001))] * 25, mags_latest, 27.0, 2_000_000)
        self.assertEqual(session.phase, "done")
        self.assertEqual(set(session.face_states.values()), {"green"})
        self.assertIsNotNone(result["sensor_to_body"])
        self.assertEqual(result["timestamp_us"], 2_000_000)
        self.assertEqual([capture["timestamp_us"] for capture in result["captures"]],
                         [1_000_000, 1_500_000, 2_000_000])
        self.assertEqual([capture["face"] for capture in result["captures"]], ["+X", "+Y", "+Z"])
        # The magnetic heading reference is fixed using the first accepted face;
        # the tracker seed is the latest pose and timestamp.
        self.assertEqual(result["reference_mag_sensor"], mags[0])
        self.assertEqual(result["initial_mag_sensor"], mags_latest[0])
        self.assertEqual(result["initial_accel_sensor"], (0, 0, g))

    def test_failed_face_capture_returns_to_selection_without_marking_green(self):
        session = FaceCalibrationSession()
        session.start(); session.select_face("-Z", 0)
        moving = [((0, 0, 9.8), (0.2, 0, 0))] * 25
        with self.assertRaisesRegex(CalibrationError, "keep it still"):
            session.capture(moving, [(20e-6, 0, -40e-6)] * 10, 5, 1_000)
        self.assertEqual(session.phase, "select")
        self.assertEqual(session.face_states, {})

    def test_selected_face_up_quaternion_maps_face_normal_to_world_up(self):
        for face in ("+X", "-X", "+Y", "-Y", "+Z", "-Z"):
            q = face_up_quaternion(face)
            r = quaternion_matrix(q)
            normal = {"+X": (1, 0, 0), "-X": (-1, 0, 0),
                      "+Y": (0, 1, 0), "-Y": (0, -1, 0),
                      "+Z": (0, 0, 1), "-Z": (0, 0, -1)}[face]
            result = rotate(r, normal)
            for value, expected in zip(result, (0, 0, 1)):
                self.assertAlmostEqual(value, expected, places=7)


class TriadTests(unittest.TestCase):
    def test_initial_magnetic_reference_and_identity_attitude(self):
        accel = (0, 0, 9.80665)
        mag = (20.0, 0, -40.0)
        ref = magnetic_reference_from_initial_pose(accel, mag)
        q = triad_body_to_world(accel, mag, ref)
        for a, b in zip(q, (1.0, 0.0, 0.0, 0.0)):
            self.assertAlmostEqual(a, b, places=7)

    def test_recovers_known_body_to_world_rotation(self):
        q_ref = q_euler(0.3, -0.2, 1.1)
        world_to_body = transpose(quaternion_matrix(q_ref))
        world_up = (0, 0, 1)
        world_mag = (0.8, 0.0, -0.6)
        accel_body = rotate(world_to_body, world_up)
        mag_body = rotate(world_to_body, world_mag)
        q = triad_body_to_world(accel_body, mag_body, world_mag)
        actual = quaternion_matrix(q)
        expected = quaternion_matrix(q_ref)
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(actual[i][j], expected[i][j], places=7)

    def test_estimate_attitude_transforms_sensor_axes_first(self):
        mount = ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
        sensor_accel = (0.0, 0.0, 9.80665)  # mount maps this to body +Z
        sensor_mag = (0.0, -1.0, 0.0)       # mount maps this to body +X
        q = estimate_attitude(sensor_accel, sensor_mag, mount, (1, 0, 0))
        self.assertAlmostEqual(abs(q[0]), 1.0, places=7)
        self.assertAlmostEqual(math.sqrt(sum(x * x for x in q)), 1.0, places=7)

    def test_rejects_vertical_or_degenerate_heading_vectors(self):
        with self.assertRaises(CalibrationError):
            magnetic_reference_from_initial_pose((0, 0, 9.8), (0, 0, 40))
        with self.assertRaises(CalibrationError):
            triad_body_to_world((0, 0, 9.8), (0, 0, 0), (1, 0, 0))

    def test_tracker_propagates_gyro_between_absolute_corrections(self):
        g = 9.80665
        tracker = AttitudeTracker(((1, 0, 0), (0, 1, 0), (0, 0, 1)), (0, 0, 0),
                                  (1, 0, -0.5), (1, 0, 0, 0), 1_000_000)
        q = (1.0, 0.0, 0.0, 0.0)
        for i in range(1, 101):
            q = tracker.update(1_000_000 + i * 10_000, (0, 0, 1), (0, 0, g), None)
        expected = (math.cos(0.5), 0, 0, math.sin(0.5))
        for actual, target in zip(q, expected):
            self.assertAlmostEqual(actual, target, places=6)


if __name__ == "__main__":
    unittest.main()
