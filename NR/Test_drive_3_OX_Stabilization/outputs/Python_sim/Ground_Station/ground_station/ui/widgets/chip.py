"""Small reusable status indicator widget."""
import tkinter as tk
from .. import theme as T

class Chip(tk.Label):
    """Small coloured status pill."""

    def __init__(self, parent, text="", state="NO DATA", **kw):
        super().__init__(parent, font=T.ui(9, "bold"), padx=12, pady=5, bd=0, **kw)
        self.set(text, state)

    def set(self, text, state):
        bg, fg = T.STATE_COLORS.get(state, T.STATE_COLORS["NO DATA"])
        self.configure(text=text, bg=bg, fg=fg)
