"""Cube attitude view used by the Overview and other tabs."""
import tkinter as tk
from .. import theme as T
from ...visualization.cube_scene import Camera, build_cube_scene
from ...visualization.scene_renderer import paint_tk

class CubeView(tk.Canvas):
    """Interactive 3D cube. Drag = orbit, wheel = zoom, double-click = reset."""

    def __init__(self, parent):
        super().__init__(parent, bg=T.VIEW_BG, highlightthickness=1,
                         highlightbackground=T.BORDER, cursor="fleur")
        self.camera = Camera()
        self.quaternion = None
        self.state = "NO DATA"
        self.age_s = None
        self.no_data_message = None
        self.face_states = {}
        self.face_selection_enabled = False
        self.face_selected_callback = None
        self._dirty = True
        self._drag = None
        self.bind("<Configure>", lambda _e: self.invalidate())
        self.bind("<ButtonPress-1>", self._press)
        self.bind("<B1-Motion>", self._motion)
        self.bind("<ButtonRelease-1>", self._release)
        self.bind("<MouseWheel>", lambda e: self._zoom(1.1 if e.delta > 0 else 1 / 1.1))
        self.bind("<Button-4>", lambda _e: self._zoom(1.1))     # X11 wheel up
        self.bind("<Button-5>", lambda _e: self._zoom(1 / 1.1))  # X11 wheel down
        self.bind("<Double-Button-1>", lambda _e: self.reset_view())

    def invalidate(self):
        self._dirty = True

    def reset_view(self):
        self.camera.reset()
        self.invalidate()

    def _press(self, event):
        self._drag = (event.x, event.y)

    def _motion(self, event):
        if self._drag is None:
            return
        self.camera.orbit(event.x - self._drag[0], event.y - self._drag[1])
        self._drag = (event.x, event.y)
        self.invalidate()

    def _release(self, event):
        start = self._drag
        self._drag = None
        if (start is None or not self.face_selection_enabled or self.face_selected_callback is None
                or abs(event.x - start[0]) > 4 or abs(event.y - start[1]) > 4):
            return
        # Items are returned bottom-to-top; a label/axis may sit above a face,
        # so walk down the stack until its tagged visible face polygon is found.
        for item in reversed(self.find_overlapping(event.x, event.y, event.x, event.y)):
            face_tags = [tag for tag in self.gettags(item) if tag.startswith("cube_face:")]
            if face_tags:
                self.face_selected_callback(face_tags[0].split(":", 1)[1])
                return

    def _zoom(self, factor):
        self.camera.zoom_by(factor)
        self.invalidate()

    def set_pose(self, quaternion, state, age_s=None, no_data_message=None):
        age = None if age_s is None else round(age_s, 1)
        if (quaternion, state, age, no_data_message) != (
                self.quaternion, self.state, self.age_s, self.no_data_message):
            self.quaternion, self.state, self.age_s = quaternion, state, age
            self.no_data_message = no_data_message
            self._dirty = True

    def set_calibration_faces(self, states, selection_enabled=False):
        """Set visible per-face calibration colors and click-to-select mode.

        ``states`` maps cube face IDs (for example ``+X``) to ``yellow`` while
        collecting or ``green`` after acceptance. The selection callback gets
        the same face ID and fires only for a stationary click on a visible face.
        """
        clean = {face: color for face, color in states.items()
                 if face in {"+X", "-X", "+Y", "-Y", "+Z", "-Z"}
                 and color in {"yellow", "green"}}
        enabled = bool(selection_enabled)
        if (clean, enabled) != (self.face_states, self.face_selection_enabled):
            self.face_states = clean
            self.face_selection_enabled = enabled
            self._dirty = True

    def render(self):
        if not self._dirty:
            return
        w, h = self.winfo_width(), self.winfo_height()
        if w < 50 or h < 50:
            return
        self._dirty = False
        paint_tk(self, build_cube_scene(w, h, self.quaternion, self.camera,
                                        self.state, self.age_s, self.no_data_message,
                                        self.face_states))
