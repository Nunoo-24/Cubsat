"""Live camera frame, target metrics, and virtual camera feature views."""
import tkinter as tk
from .. import theme as T
from ...features.camera.target_detection import angular_errors, camera_frame_pitch_roll, detect_black_point
from ...visualization.camera_geometry import build_camera_scene
from ...visualization.scene_renderer import paint_tk

class CameraView(tk.Canvas):
    """Virtual camera panel (repaints only when its inputs change)."""

    def __init__(self, parent):
        super().__init__(parent, bg=T.VIEW_BG, highlightthickness=1, highlightbackground=T.BORDER, width=420, height=360)
        self._last = None

    def render(self, quaternion, camera, state, age_s=None, no_data_message=None):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 200 or h < 150:
            return
        key = (w, h, quaternion, None if camera is None else repr(camera), state,
               None if age_s is None else round(age_s, 1), no_data_message)
        if key == self._last:
            return
        self._last = key
        from ...visualization.camera_geometry import build_camera_scene
        paint_tk(self, build_camera_scene(w, h, quaternion, camera, state, age_s, no_data_message))


class LiveImageView(tk.Canvas):
    """Show actual JPEG frames received from the cube over the USB console."""

    def __init__(self, parent):
        super().__init__(parent, bg=T.VIEW_BG, highlightthickness=1,
                         highlightbackground=T.BORDER, width=420, height=360)
        self._source = None
        self._photo = None
        self._meta = None
        self._source_name = "USB"
        self.last_frame_error = None
        self.frame_metrics = "No decoded image frame"
        self._availability = "NO DATA"
        self._face = "+X"
        self._horizontal_fov_deg = 61.9
        self._detection = {"status": "NO FRAME", "point": None}
        self._errors = None
        self.bind("<Configure>", lambda _event: self._paint())
        self._paint()

    def set_jpeg(self, jpeg, width, height, frame_id, received_at, *, source="USB"):
        try:
            from io import BytesIO
            from PIL import Image
            image = Image.open(BytesIO(jpeg))
            if image.size != (width, height):
                self.last_frame_error = (f"JPEG dimensions {image.width}x{image.height} "
                                         f"do not match frame metadata {width}x{height}")
                return False
            self._source = image.convert("RGB")
            from PIL import ImageStat
            luminance = ImageStat.Stat(self._source.convert("L"))
            low, high = luminance.extrema[0]
            self.frame_metrics = (f"luma mean {luminance.mean[0]:.1f}/255; "
                                  f"std {luminance.stddev[0]:.1f}; range {low}..{high}")
            self._meta = (width, height, frame_id, received_at)
            self._source_name = str(source)
            self._availability = "LIVE"
            self._detection = detect_black_point(self._source)
            point = self._detection.get("point")
            self._errors = angular_errors(point, width, height, self._horizontal_fov_deg) if point else None
            self._paint()
            self.last_frame_error = None
            return True
        except Exception as exc:
            self.last_frame_error = f"{type(exc).__name__}: {exc}"
            return False

    @property
    def target_metrics(self):
        """Return the detector result for the frame currently shown."""
        status = self._detection.get("status", "UNKNOWN")
        point = self._detection.get("point")
        if point is None:
            return status
        result = f"DETECTED at x={point['x']:.1f}px, y={point['y']:.1f}px"
        if self._errors is not None:
            pitch, roll = camera_frame_pitch_roll(self._errors)
            result += f"; camera-frame pitch={pitch:+.2f}°, roll={roll:+.2f}°"
        return result

    def set_source(self, source):
        self._source_name = str(source)
        self._paint()

    def clear(self):
        self._source = self._photo = self._meta = None
        self._detection = {"status": "NO FRAME", "point": None}
        self.frame_metrics = "No decoded image frame"
        self._errors = None
        self._availability = "NO DATA"
        self._paint()

    def set_availability(self, state):
        if state not in {"LIVE", "STALE", "NO DATA", "DISCONNECTED"}:
            state = "NO DATA"
        if state != self._availability:
            self._availability = state
            self._paint()

    def set_camera_face(self, face):
        if face not in ("+X", "-X", "+Y", "-Y", "+Z", "-Z"):
            return
        self._face = face
        self._paint()

    def set_horizontal_fov(self, value):
        value = float(value)
        if not 10.0 <= value <= 170.0:
            raise ValueError("horizontal FOV must be in [10, 170] degrees")
        self._horizontal_fov_deg = value
        point = self._detection.get("point")
        if point and self._meta:
            width, height = self._meta[:2]
            self._errors = angular_errors(point, width, height, value)
        self._paint()

    def _paint(self):
        self.delete("all")
        width, height = self.winfo_width(), self.winfo_height()
        if width < 120 or height < 100:
            return
        state_color = T.STATE_COLORS.get(self._availability, T.STATE_COLORS["NO DATA"])[1]
        self.create_text(14, 14, text=f"{self._availability} CUBE CAMERA  |  {self._source_name}",
                         fill=state_color,
                         font=T.ui(9, "bold"), anchor="nw")
        if self._source is None:
            self.create_text(width / 2, height / 2,
                             text=f"Waiting for camera frames over {self._source_name}",
                             fill=T.FAINT, font=T.ui(9), justify="center")
            return
        from PIL import ImageTk
        frame_w, frame_h, frame_id, _received_at = self._meta
        max_w, max_h = width - 24, height - 92
        scale = min(max_w / frame_w, max_h / frame_h)
        size = (max(1, round(frame_w * scale)), max(1, round(frame_h * scale)))
        image = self._source.resize(size)
        point = self._detection.get("point")
        if point:
            from PIL import ImageDraw
            draw = ImageDraw.Draw(image)
            px = point["x"] * size[0] / frame_w
            py = point["y"] * size[1] / frame_h
            radius = max(5, round(min(size) * 0.035))
            draw.ellipse((px-radius, py-radius, px+radius, py+radius),
                         outline="#ff334f", width=max(2, round(radius * 0.22)))
        self._photo = ImageTk.PhotoImage(image=image, master=self)
        image_cx, image_cy = width / 2, (height + 2) / 2
        image_left = image_cx - size[0] / 2
        image_top = image_cy - size[1] / 2
        self.create_image(image_cx, image_cy, image=self._photo, anchor="center")
        # Mark the image boresight as well as the detected target.
        center_x = image_left + (frame_w-1)*size[0]/(2*frame_w)
        center_y = image_top + (frame_h-1)*size[1]/(2*frame_h)
        self.create_line(center_x-7, center_y, center_x+7, center_y, fill="#f4f7fa", width=1)
        self.create_line(center_x, center_y-7, center_x, center_y+7, fill="#f4f7fa", width=1)
        status = self._detection.get("status", "UNKNOWN")
        if point and self._errors is not None:
            pitch_error, roll_error = camera_frame_pitch_roll(self._errors)
            info = (f"{status}  |  face {self._face}  |  pitch {pitch_error:+.2f}°  "
                    f"roll {roll_error:+.2f}° (camera frame)")
            color = T.GOOD
        else:
            info = f"{status}  |  face {self._face}  |  point offsets unavailable"
            color = T.WARN if status in ("AMBIGUOUS", "LOW_CONTRAST") else T.MUTED
        self.create_text(width/2, height-27, text=info, fill=color, font=T.mono(8), anchor="center")
        self.create_text(14, height - 10,
                         text=f"FRAME {frame_id}  |  {frame_w} × {frame_h}  |  HFOV {self._horizontal_fov_deg:.1f}°",
                         fill=T.MUTED, font=T.mono(8), anchor="sw")
