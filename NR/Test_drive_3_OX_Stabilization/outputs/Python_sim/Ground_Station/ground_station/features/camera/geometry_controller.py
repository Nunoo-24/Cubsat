"""Camera-face and field-of-view control callbacks."""
from __future__ import annotations
from ...features.camera.target_detection import vertical_fov_from_horizontal


class CameraGeometryControllerMixin:

    def _camera_face_changed(self, _event=None):
        self.image_view.set_camera_face(self.camera_face_var.get())

    def _camera_fov_changed(self, _event=None):
        try:
            value = float(self.camera_fov_var.get())
            self.image_view.set_horizontal_fov(value)
            if self.image_view._meta:
                width, height = self.image_view._meta[:2]
            else:
                width, height = 160, 120
            self.camera_vfov_var.set(f"{vertical_fov_from_horizontal(value, width, height):.1f}°")
        except (TypeError, ValueError):
            self.camera_fov_var.set(f"{self.image_view._horizontal_fov_deg:.1f}")
