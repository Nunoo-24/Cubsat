import unittest

try:
    from PIL import Image, ImageDraw
except ImportError:  # Pillow is an optional Ground Station dependency.
    Image = ImageDraw = None

from Ground_Station.ground_station.features.camera.target_detection import (angular_errors, camera_frame_pitch_roll,
                                         detect_black_point, vertical_fov_from_horizontal)


@unittest.skipIf(Image is None, "Pillow is not installed")
class TargetImageTests(unittest.TestCase):
    def test_detects_single_dark_point_and_returns_centroid(self):
        image = Image.new("RGB", (120, 90), "white")
        ImageDraw.Draw(image).ellipse((54, 34, 62, 42), fill="black")
        result = detect_black_point(image)
        self.assertEqual("DETECTED", result["status"])
        self.assertAlmostEqual(58.0, result["point"]["x"], delta=0.5)
        self.assertAlmostEqual(38.0, result["point"]["y"], delta=0.5)

    def test_ambiguous_competing_points_are_rejected(self):
        image = Image.new("RGB", (160, 100), "white")
        draw = ImageDraw.Draw(image)
        draw.ellipse((30, 40, 38, 48), fill="black")
        draw.ellipse((120, 40, 128, 48), fill="black")
        self.assertEqual("AMBIGUOUS", detect_black_point(image)["status"])

    def test_low_contrast_frame_has_no_detection(self):
        image = Image.new("L", (80, 60), 185)
        ImageDraw.Draw(image).ellipse((35, 25, 43, 33), fill=165)
        self.assertEqual("LOW_CONTRAST", detect_black_point(image)["status"])

    def test_measured_fov_changes_angular_error_scale(self):
        point = {"x": 65, "y": 39.5}
        narrow = angular_errors(point, 100, 80, hfov_deg=40.0)[0]
        wide = angular_errors(point, 100, 80, hfov_deg=80.0)[0]
        self.assertGreater(wide, narrow)

    def test_vertical_fov_uses_full_frame_aspect_ratio(self):
        vfov = vertical_fov_from_horizontal(61.9275, 160, 120)
        self.assertAlmostEqual(48.4555, vfov, places=3)


class CameraAngleTests(unittest.TestCase):
    def test_image_offsets_map_to_camera_frame_pitch_and_roll_signs(self):
        center = angular_errors({"x": 49.5, "y": 39.5}, 100, 80)
        right_up = angular_errors({"x": 65, "y": 25}, 100, 80)
        self.assertEqual((0.0, 0.0), center)
        self.assertGreater(right_up[0], 0.0)  # image-right offset
        self.assertGreater(right_up[1], 0.0)  # image-up offset
        pitch, roll = camera_frame_pitch_roll(right_up)
        self.assertGreater(pitch, 0.0)  # positive camera pitch: point up
        self.assertGreater(roll, 0.0)  # positive camera roll: point right
        self.assertEqual((0.0, 0.0), camera_frame_pitch_roll(center))

    def test_camera_angle_mapping_rejects_invalid_input(self):
        self.assertIsNone(camera_frame_pitch_roll(None))
        self.assertIsNone(camera_frame_pitch_roll((float("nan"), 0.0)))


if __name__ == "__main__":
    unittest.main()
