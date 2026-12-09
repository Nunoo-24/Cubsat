"""Shared presentation constants and label factory for feature panels."""
import tkinter as tk
from .. import theme as T

MODE_STATE = {"EXTERNAL": "NO DATA", "HOLD": "NO DATA", "POINT": "CONNECTING", "SEARCH": "STALE", "LOCKED": "LIVE",
              "TURN": "CONNECTING", "SPIN": "STALE", "RETURN": "CONNECTING", "STOPPED": "DISCONNECTED"}
AXES = (("YAW", "YAW  (body Z)"), ("PITCH", "PITCH  (body Y)"), ("ROLL", "ROLL  (body X)"))
PATTERN_LABELS = (("YAW_CIRCLE", "YAW CIRCLE", "around the vertical axis"),
                  ("PITCH_CIRCLE", "PITCH CIRCLE", "around a horizontal axis"),
                  ("COMBINED", "COMBINED", "both, alternating"))

def label(parent, text, fg=T.MUTED, size=8, bold=True, **kw):
    return tk.Label(parent, text=text, bg=T.PANEL, fg=fg, font=T.ui(size, "bold") if bold else T.ui(size), **kw)
