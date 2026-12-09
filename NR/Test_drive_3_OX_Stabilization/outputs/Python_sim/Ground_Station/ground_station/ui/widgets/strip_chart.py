"""Reusable time-series chart canvas."""
import tkinter as tk
from .. import theme as T
from ...visualization.charts import build_chart_scene
from ...visualization.scene_renderer import paint_tk

class StripChart(tk.Canvas):
    """Scrolling time-series chart; ``series`` is supplied on every render."""

    def __init__(self, parent, title, unit, window_s=20.0):
        super().__init__(parent, bg=T.VIEW_BG, highlightthickness=1,
                         highlightbackground=T.BORDER, height=200)
        self.title, self.unit, self.window_s = title, unit, window_s

    def render(self, series, now):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 120 or h < 100:
            return
        paint_tk(self, build_chart_scene(w, h, self.title, self.unit, series, now, self.window_s))
