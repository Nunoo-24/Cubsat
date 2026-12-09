"""Tab display composition. Feature behavior is provided by reusable components."""
import tkinter as tk
from tkinter import ttk
from .. import theme as T
from ...telemetry.constants import MAX_TELEMETRY_ROWS


def build(station, notebook):
    """Compose the TELEMETRY tab using the shared window/session interface."""
    self = station
    self.telemetry_tab = ttk.Frame(notebook, padding=14)
    notebook.add(self.telemetry_tab, text='TELEMETRY')
    d = self.telemetry_tab
    head = ttk.Frame(d)
    head.pack(fill="x")
    ttk.Label(head, text="LIVE TELEMETRY", font=T.ui(11, "bold")).pack(side="left")
    ttk.Label(head, text=f"Raw validated frames  |  newest first  |  last {MAX_TELEMETRY_ROWS} kept",
              style="Small.TLabel").pack(side="right")
    wrap = ttk.Frame(d)
    wrap.pack(fill="both", expand=True, pady=12)
    cols = ("time", "seq", "msg", "payload")
    self.telemetry_tree = ttk.Treeview(wrap, columns=cols, show="headings")
    for c, t, w in (("time", "RECEIVED", 130), ("seq", "SEQ", 80), ("msg", "MESSAGE ID", 180),
                    ("payload", "DATA", 860)):
        self.telemetry_tree.heading(c, text=t)
        self.telemetry_tree.column(c, width=w, anchor="w")
    scroll = ttk.Scrollbar(wrap, command=self.telemetry_tree.yview)
    self.telemetry_tree.configure(yscrollcommand=scroll.set)
    scroll.pack(side="right", fill="y")
    self.telemetry_tree.pack(side="left", fill="both", expand=True)
    for tag, color in (("ATTITUDE_3D_DATA", T.ACCENT), ("ATTITUDE_DATA", "#8fc4ff"),
                       ("SYSTEM_STATUS", T.GOOD), ("ACK", T.WARN),
                       ("CONTROL_STATUS", "#c4a6ff"), ("CAMERA_DATA", "#ff9ecb")):
        self.telemetry_tree.tag_configure(tag, foreground=color)
    ttk.Button(d, text="Clear telemetry view",
               command=lambda: self.telemetry_tree.delete(*self.telemetry_tree.get_children())).pack(anchor="e")
