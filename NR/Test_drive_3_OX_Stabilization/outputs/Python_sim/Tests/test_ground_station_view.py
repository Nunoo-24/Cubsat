"""Display-free tests for the Ground Station 3D view, charts and attitude math.

No Tk, no network: the scenes are pure drawing-primitive lists.
"""
import math
import unittest

from Ground_Station.ground_station.visualization.attitude_math import euler_zyx, quaternion_matrix
from Ground_Station.ground_station.visualization.charts import build_chart_scene, nice_step, y_axis
from Ground_Station.ground_station.visualization.cube_scene import Camera, build_cube_scene
from Ground_Station.ground_station.visualization.scene_renderer import convex_hull


def q_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def faces(prims):
    return [p for p in prims if p[0] == "face_poly" and p[3] and len(p[1]) == 4]


class AttitudeMathTests(unittest.TestCase):
    def test_identity_matrix(self):
        m = quaternion_matrix((1, 0, 0, 0))
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(m[i][j], 1.0 if i == j else 0.0)

    def test_euler_round_trip(self):
        for rpy in ((0.2, -0.3, 1.1), (-1.0, 0.5, -2.5), (0, 0, 0), (0.0, 1.2, 3.0)):
            out = euler_zyx(q_from_euler(*rpy))
            for a, b in zip(rpy, out):
                self.assertAlmostEqual(a, b, places=9)

    def test_quaternion_sign_is_same_attitude(self):
        q = q_from_euler(0.4, 0.1, -0.7)
        for a, b in zip(euler_zyx(q), euler_zyx(tuple(-c for c in q))):
            self.assertAlmostEqual(a, b, places=9)

    def test_gimbal_lock_has_no_euler(self):
        self.assertIsNone(euler_zyx(q_from_euler(0.3, math.pi / 2, 0.2)))


class CubeSceneTests(unittest.TestCase):
    def test_three_faces_visible_and_painter_order(self):
        prims = build_cube_scene(800, 500, (1, 0, 0, 0), Camera(), "LIVE")
        self.assertEqual(len(faces(prims)), 3)

    def test_state_changes_label_and_dims(self):
        live = build_cube_scene(800, 500, (1, 0, 0, 0), Camera(), "LIVE")
        stale = build_cube_scene(800, 500, (1, 0, 0, 0), Camera(), "STALE", 1.7)
        nodata = build_cube_scene(800, 500, None, Camera(), "NO DATA")
        text = lambda ps: " ".join(p[3] for p in ps if p[0] == "text")
        self.assertIn("LIVE", text(live))
        self.assertNotIn("STALE", text(live).replace("ATTITUDE VIEW", ""))
        self.assertIn("STALE", text(stale))
        self.assertIn("1.7 s", text(stale))
        self.assertIn("NO DATA", text(nodata))
        self.assertIn("illustrative", text(nodata))
        usb_nodata = build_cube_scene(800, 500, None, Camera(), "NO DATA",
                                     no_data_message="USB diagnostics link sends no attitude over this cable")
        self.assertIn("sends no attitude over this cable", text(usb_nodata))
        self.assertNotEqual(faces(live)[0][2], faces(stale)[0][2])

    def test_rotation_changes_geometry(self):
        a = build_cube_scene(800, 500, (1, 0, 0, 0), Camera(), "LIVE")
        b = build_cube_scene(800, 500, q_from_euler(0.5, 0.3, 1.0), Camera(), "LIVE")
        self.assertNotEqual([f[1] for f in faces(a)], [f[1] for f in faces(b)])

    def test_visible_faces_have_ids_and_calibration_highlights(self):
        prims = build_cube_scene(800, 500, (1, 0, 0, 0), Camera(), "LIVE",
                                 face_states={"+X": "yellow", "+Z": "green"})
        visible = {face[5]: face for face in faces(prims)}
        self.assertEqual(len(visible), 3)
        self.assertIn("+X", visible)
        self.assertEqual(visible["+X"][2], "#d6a829")
        self.assertEqual(visible["+X"][3], "#ffe48b")

    def test_face_polygon_painter_tags_visible_cube_faces(self):
        from Ground_Station.ground_station.visualization.scene_renderer import paint_tk

        class Canvas:
            def __init__(self):
                self.polygons = []

            def delete(self, _tag):
                pass

            def create_polygon(self, *args, **kwargs):
                self.polygons.append((args, kwargs))

            def create_line(self, *_args, **_kwargs):
                pass

            def create_text(self, *_args, **_kwargs):
                pass

            def create_oval(self, *_args, **_kwargs):
                pass

        canvas = Canvas()
        paint_tk(canvas, build_cube_scene(800, 500, (1, 0, 0, 0), Camera()))
        tagged = [(args, kwargs["tags"]) for args, kwargs in canvas.polygons
                  if "cube_face" in kwargs.get("tags", ())]
        self.assertEqual(len(tagged), 3)
        self.assertIn("cube_face:+X", {tags[1] for _, tags in tagged})
        self.assertTrue(all(len(args[0]) == 8 for args, _ in tagged))

    def test_every_attitude_renders_finite(self):
        for r in (-3, -1.5, 0, 1.5, 3):
            for p in (-1.5, 0, 1.5):
                for y in (-3, 0, 3):
                    for p_ in build_cube_scene(640, 420, q_from_euler(r, p, y), Camera(), "LIVE"):
                        if p_[0] in ("poly", "face_poly", "line"):
                            self.assertTrue(all(math.isfinite(c) for pt in p_[1] for c in pt))

    def test_camera_limits(self):
        cam = Camera()
        cam.orbit(0, 10_000)
        self.assertEqual(cam.el, 85.0)
        cam.zoom_by(100)
        self.assertEqual(cam.zoom, 2.6)
        cam.reset()
        self.assertEqual((cam.az, cam.el, cam.zoom), (-35.0, 22.0, 1.0))


class ChartTests(unittest.TestCase):
    def test_nice_ticks(self):
        self.assertEqual(nice_step(0.18), 0.2)
        self.assertEqual(nice_step(0.23), 0.5)
        self.assertEqual(nice_step(7), 10)
        lo, hi, step = y_axis([-0.31, 0.77])
        self.assertLessEqual(lo, -0.31)
        self.assertGreaterEqual(hi, 0.77)

    def test_constant_signal_still_scales(self):
        lo, hi, _ = y_axis([2.0, 2.0])
        self.assertLess(lo, hi)

    def test_gap_splits_trace(self):
        pts = [(9.0, 0.1), (9.1, 0.2), None, (9.8, 0.3), (9.9, 0.4)]
        prims = build_chart_scene(400, 200, "T", "u", [{"name": "A", "color": "#ffffff", "points": pts}], 10.0)
        traces = [p for p in prims if p[0] == "line" and p[2] == "#ffffff" and p[3] == 1.6]
        self.assertEqual(len(traces), 2)

    def test_time_gap_longer_than_stale_limit_splits(self):
        pts = [(8.0, 0.0), (8.1, 0.1), (9.5, 0.2), (9.6, 0.3)]
        prims = build_chart_scene(400, 200, "T", "u", [{"name": "A", "color": "#ffffff", "points": pts}], 10.0)
        self.assertEqual(len([p for p in prims if p[0] == "line" and p[3] == 1.6]), 2)

    def test_empty_chart_says_no_data(self):
        prims = build_chart_scene(400, 200, "T", "u", [{"name": "A", "color": "#fff000", "points": []}], 10.0)
        self.assertTrue(any(p[0] == "text" and "no data" in p[3] for p in prims))


class HullTests(unittest.TestCase):
    def test_square_hull(self):
        hull = convex_hull([(0, 0), (1, 0), (1, 1), (0, 1), (0.5, 0.5)])
        self.assertEqual(len(hull), 4)


if __name__ == "__main__":
    unittest.main()
