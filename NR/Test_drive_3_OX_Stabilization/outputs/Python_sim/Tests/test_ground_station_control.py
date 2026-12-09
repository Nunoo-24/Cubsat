"""Display-free tests for the Ground Station control definitions and virtual camera view."""
import json
import math
import pathlib
import random
import tempfile
import unittest

from Ground_Station.ground_station.features.pid import gain_control as C
from Ground_Station.ground_station.visualization.attitude_math import quaternion_matrix
from Ground_Station.ground_station.visualization.camera_geometry import (
    DEFAULT_CAMERA, build_camera_scene, clip_segment, pixel_of_world, point_offsets_deg,
)
from Simulator.pointing3d import direction_from_angles, render_virtual_point
from Simulator.vision import detect_point
from Shared.python.tmtc_commands import GAIN_FIELDS, validate_command


def random_quaternion(rng):
    q = [rng.gauss(0, 1) for _ in range(4)]
    n = math.sqrt(sum(c*c for c in q))
    return tuple(c/n for c in q)


class ControlDefinitionTests(unittest.TestCase):
    def test_sliders_and_presets_stay_inside_the_icd_ranges(self):
        self.assertTrue(C.check_slider_ranges())
        self.assertEqual({s.key for s in C.SLIDERS}, set(GAIN_FIELDS))

    def test_every_preset_is_a_valid_command(self):
        for preset in C.PRESETS:
            with self.subTest(preset=preset.name):
                validate_command("SET_CONTROL_GAINS", C.gains_message(preset.gains))

    def test_preset_names_and_default(self):
        self.assertEqual(len({p.name for p in C.PRESETS}), len(C.PRESETS))
        self.assertIn("ULTRA SMOOTH", [p.name for p in C.PRESETS])
        self.assertEqual(C.preset(C.DEFAULT_PRESET).gains["ki_nm_per_rad_s"], 0.)   # simulator default is PD

    def test_responsiveness_increases_across_the_presets(self):
        kp = [p.gains["kp_nm_rad"] for p in C.PRESETS]
        self.assertEqual(kp, sorted(kp))

    def test_damping_estimate_and_labels(self):
        wn, zeta = C.estimate_response(.08, .06, .02)
        self.assertAlmostEqual(wn, 2.0)
        self.assertAlmostEqual(zeta, .75)
        self.assertEqual(C.damping_label(.3)[1], "DISCONNECTED")
        self.assertEqual(C.damping_label(.9)[1], "LIVE")
        self.assertEqual(C.damping_label(2.0)[1], "CONNECTING")
        self.assertEqual(C.estimate_response(0, .1), (0., 0.))

    def test_gains_message_is_complete_and_rounded(self):
        message = C.gains_message({s.key: s.minimum + 0.1234567891 for s in C.SLIDERS})
        self.assertEqual(set(message), set(GAIN_FIELDS))
        self.assertTrue(all(len(repr(v)) < 12 for v in message.values()))


class CameraViewTests(unittest.TestCase):
    def test_gs_projection_matches_the_simulator_virtual_camera(self):
        rng = random.Random(7)
        checked = 0
        for _ in range(400):
            q = random_quaternion(rng)
            target = direction_from_angles(rng.uniform(-180, 180), rng.uniform(-80, 80))
            detected = detect_point(render_virtual_point(target, q), 160, 120)
            pixel = pixel_of_world(quaternion_matrix(q), target, 160, 120, 100.)
            if detected is None:
                continue
            checked += 1
            self.assertIsNotNone(pixel)
            self.assertAlmostEqual(pixel[0], detected.x_px, delta=1.0)
            self.assertAlmostEqual(pixel[1], detected.y_px, delta=1.0)
        self.assertGreater(checked, 20)

    def test_points_behind_the_camera_are_not_projected(self):
        self.assertIsNone(pixel_of_world(quaternion_matrix((1, 0, 0, 0)), (-1., 0., 0.), 160, 120, 100.))
        px = pixel_of_world(quaternion_matrix((1, 0, 0, 0)), (1., 0., 0.), 160, 120, 100.)
        self.assertAlmostEqual(px[0], 79.5)
        self.assertAlmostEqual(px[1], 59.5)

    def test_world_left_appears_left_and_up_appears_up(self):
        left = pixel_of_world(quaternion_matrix((1, 0, 0, 0)), direction_from_angles(20, 0), 160, 120, 100.)
        up = pixel_of_world(quaternion_matrix((1, 0, 0, 0)), direction_from_angles(0, 20), 160, 120, 100.)
        self.assertLess(left[0], 79.5)          # +azimuth is world +Y = camera left
        self.assertLess(up[1], 59.5)            # +elevation is up = smaller image y

    def test_pixel_offsets_have_matching_signs(self):
        d_az, d_el = point_offsets_deg(30, 20, 160, 120, 100.)
        self.assertGreater(d_az, 0)             # pixel left of centre -> positive azimuth offset
        self.assertGreater(d_el, 0)             # pixel above centre -> positive elevation offset
        self.assertEqual(point_offsets_deg(79.5, 59.5, 160, 120, 100.), (0.0, 0.0))

    def test_clip_segment(self):
        self.assertEqual(clip_segment((0, 0), (10, 10), -1, -1, 20, 20), ((0, 0), (10, 10)))
        self.assertIsNone(clip_segment((30, 0), (40, 5), 0, 0, 20, 20))
        inside = clip_segment((-10, 5), (10, 5), 0, 0, 20, 20)
        self.assertEqual((inside[0][0], inside[1][0]), (0.0, 10))

    def test_scene_states_and_labels(self):
        text = lambda ps: " | ".join(p[3] for p in ps if p[0] == "text")
        point = {**DEFAULT_CAMERA, "point": {"x_px": 90.0, "y_px": 40.0}}
        live = build_camera_scene(560, 470, (1, 0, 0, 0), point, "LIVE")
        self.assertIn("TARGET DETECTED", text(live))
        self.assertIn("(90.0, 40.0) px", text(live))
        self.assertIn("NO TARGET IN VIEW", text(build_camera_scene(560, 470, (1, 0, 0, 0), DEFAULT_CAMERA, "LIVE")))
        self.assertIn("STALE - 2.3 s", text(build_camera_scene(560, 470, None, point, "STALE", 2.3)))
        self.assertIn("DISCONNECTED", text(build_camera_scene(560, 470, None, None, "DISCONNECTED")))
        self.assertIn("NO CAMERA DATA", text(build_camera_scene(560, 470, None, None, "NO DATA")))
        self.assertIn("USB log has camera counters only", text(build_camera_scene(
            560, 470, None, None, "NO DATA", no_data_message="USB log has camera counters only.")))

    def test_every_attitude_renders_finite_and_inside_the_frame(self):
        rng = random.Random(3)
        for _ in range(60):
            prims = build_camera_scene(560, 470, random_quaternion(rng), DEFAULT_CAMERA, "LIVE")
            for p in prims:
                if p[0] == "line":
                    for x, y in p[1]:
                        self.assertTrue(math.isfinite(x) and math.isfinite(y))
                        self.assertTrue(-1 <= x <= 561 and -1 <= y <= 471)


class UserPresetTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.path = pathlib.Path(self.dir.name) / "presets.json"
        self.values = C.gains_message(C.preset("BALANCED").gains)

    def test_builtin_presets_are_labelled_simulator_only(self):
        for p in C.PRESETS:
            with self.subTest(preset=p.name):
                self.assertEqual(p.source, "simulator")
                self.assertTrue(p.blurb.startswith("Measured on the simulator only."), p.blurb)

    def test_save_and_load_round_trip(self):
        self.assertEqual(C.load_user_presets(self.path), ([], []))               # no file yet: nothing, no warning
        C.save_user_preset(self.path, "MY SOFT", {**self.values, "kp_nm_rad": .05})
        presets, warnings = C.load_user_presets(self.path)
        self.assertEqual(warnings, [])
        self.assertEqual([(p.name, p.source) for p in presets], [("MY SOFT", "user")])
        self.assertEqual(presets[0].gains["kp_nm_rad"], .05)

    def test_user_preset_overwrites_the_same_name(self):
        C.save_user_preset(self.path, "MINE", self.values)
        C.save_user_preset(self.path, "MINE", {**self.values, "kp_nm_rad": .2})
        presets, _ = C.load_user_presets(self.path)
        self.assertEqual([(p.name, p.gains["kp_nm_rad"]) for p in presets], [("MINE", .2)])

    def test_load_ignores_a_corrupt_file_and_bad_entries(self):
        self.path.write_text("{not json")
        self.assertEqual(C.load_user_presets(self.path)[0], [])
        self.assertTrue(C.load_user_presets(self.path)[1])
        good = {"name": "OK", "gains": self.values}
        bad = [{"name": "HIGH", "gains": {**self.values, "kp_nm_rad": 99}}, {"name": "MISSING", "gains": {"kp_nm_rad": .1}},
               "text", {"name": 5, "gains": self.values}, {"name": "ULTRA SMOOTH", "gains": self.values}]
        self.path.write_text(json.dumps({"presets": bad + [good]}))
        presets, warnings = C.load_user_presets(self.path)
        self.assertEqual([p.name for p in presets], ["OK"])
        self.assertEqual(len(warnings), len(bad))
        self.path.write_text(json.dumps([1, 2]))
        self.assertEqual(C.load_user_presets(self.path)[0], [])

    def test_save_rejects_builtin_names_bad_names_and_bad_values(self):
        for name in ("BALANCED", "", "x"*25, "  "):
            with self.subTest(name=name), self.assertRaises(ValueError):
                C.save_user_preset(self.path, name, self.values)
        with self.assertRaises(ValueError):
            C.save_user_preset(self.path, "BAD", {**self.values, "kp_nm_rad": 99})
        self.assertFalse(self.path.exists())

    def test_saving_over_a_corrupt_file_keeps_a_backup(self):
        self.path.write_text("{not json")
        C.save_user_preset(self.path, "MINE", self.values)
        self.assertEqual(self.path.with_suffix(".bak").read_text(), "{not json")
        self.assertEqual([p.name for p in C.load_user_presets(self.path)[0]], ["MINE"])


if __name__ == "__main__":
    unittest.main()
