"""Tab display composition. Feature behavior is provided by reusable components."""
import tkinter as tk
from tkinter import ttk
from .. import theme as T


def build(station, notebook):
    """Compose the EVENT LOG tab using the shared window/session interface."""
    self = station
    self.events_tab = ttk.Frame(notebook, padding=14)
    notebook.add(self.events_tab, text='EVENT LOG')
    self.log, _ = self._text_area(self.events_tab)
    for tag, color in (("INFO", "#b9c9d9"), ("WARN", T.WARN), ("ERROR", T.BAD),
                       ("TX", T.INFO), ("DATA", T.ACCENT)):
        self.log.tag_configure(tag, foreground=color)
    self._log("INFO", "Ground Station initialized. No hardware connection assumed.")
    self._log("INFO", "Protocol: TCP / JSON NDJSON / version 1 / max frame 1024 bytes.")
    self._log("INFO", "Command support is reported by the connected device CAPABILITIES message.")
