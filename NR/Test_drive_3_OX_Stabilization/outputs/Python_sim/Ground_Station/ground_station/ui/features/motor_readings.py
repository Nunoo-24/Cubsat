"""One reusable read-only display for measured motor feedback."""

import tkinter as tk
from tkinter import ttk

from .. import theme as T


class MotorReadingsView(tk.Frame):
    def __init__(self, parent, *, detailed=False):
        super().__init__(parent, bg=T.PANEL)
        self.detailed = detailed
        self.labels = []
        if detailed:
            ttk.Label(self, text="CAN reply timing since boot", anchor="w").pack(fill="x")
            self.poll_timing_vars = []
            for axis in ("X", "Y", "Z"):
                value = tk.StringVar(value=f"{axis}: waiting for firmware diagnostics")
                ttk.Label(self, textvariable=value, anchor="w").pack(fill="x")
                self.poll_timing_vars.append(value)
            columns = ("wheel", "axis", "node", "bus", "rpm", "rad_s", "iq", "torque",
                       "voltage", "board", "motor", "firmware", "mode", "fault", "age", "iq_age",
                       "can_health", "state")
            self.tree = ttk.Treeview(self, columns=columns, show="headings", height=3)
            headings = ("WHEEL", "AXIS", "NODE", "BUS", "RPM", "rad/s", "Iq A",
                        "TORQUE Nm", "BUS V", "BOARD °C", "MOTOR °C", "FW VER", "MODE", "FAULT",
                        "RPM AGE s", "IQ AGE s", "CAN", "STATE")
            for name, heading in zip(columns, headings):
                self.tree.heading(name, text=heading)
                self.tree.column(name, width=92 if name not in ("wheel", "axis", "node", "bus") else 65,
                                 minwidth=55, stretch=False, anchor="w")
            self.tree.pack(fill="x", expand=True)
            scroll = ttk.Scrollbar(self, orient="horizontal", command=self.tree.xview)
            self.tree.configure(xscrollcommand=scroll.set)
            scroll.pack(fill="x")
            for number in range(1, 4):
                self.tree.insert("", "end", iid=f"wheel-{number}", values=(f"W{number}",))
            return
        for index in range(3):
            label = tk.Label(self, text=f"W{index + 1}  —  NO DATA", bg=T.PANEL,
                             fg=T.MUTED, font=T.mono(9), anchor="w")
            label.pack(fill="x", pady=2)
            self.labels.append(label)

    def render(self, rows):
        if self.detailed:
            def value(number, digits=2):
                return "—" if number is None else f"{number:.{digits}f}"
            def version(raw):
                if raw is None:
                    return "—"
                return f"{(raw >> 16) & 0xff}.{(raw >> 8) & 0xff}.{raw & 0xff}"
            for row in rows:
                self.tree.item(f"wheel-{row.wheel}", values=(
                    f"W{row.wheel}", row.axis or "—",
                    "—" if row.node is None else row.node,
                    "—" if row.bus is None else row.bus,
                    value(row.rpm, 1), value(row.rad_s, 3),
                    value(row.current_a), value(row.torque_nm, 3), value(row.voltage_v),
                    value(row.board_temperature_c), value(row.motor_temperature_c), version(row.firmware_version),
                    "—" if row.mode is None else row.mode,
                    "—" if row.fault is None else row.fault, value(row.age_s, 2),
                    value(row.diagnostics_age_s, 2), row.can_health or "—",
                    row.availability))
            return
        for label, row in zip(self.labels, rows):
            rpm = "—" if row.rpm is None else f"{row.rpm:+.1f} RPM"
            current = "—" if row.current_a is None else f"{row.current_a:+.2f} A"
            state = row.availability
            if row.age_s is not None:
                state += f" {row.age_s:.1f}s"
            if row.mode is not None:
                state += f" · mode {row.mode} fault {row.fault}"
            label.configure(text=f"Wheel {row.axis or f'W{row.wheel}'}  {rpm:>13}  Iq {current:>9}  {state}",
                            fg=T.BAD if row.fault else T.TEXT if row.availability in
                            ("LIVE", "SIMULATED") else T.MUTED)

    def update_poll_timing(self, timing):
        """Show firmware-observed CAN reply timing separately from RPM age."""
        if not self.detailed:
            return
        if timing is None:
            for axis, value in zip(("X", "Y", "Z"), self.poll_timing_vars):
                value.set(f"{axis}: timing unavailable")
            return
        stats = timing["poll_stats"]
        for index, (axis, value) in enumerate(zip(("X", "Y", "Z"), self.poll_timing_vars)):
            count = stats["wheel_reply_latency_count"][index]
            mean_us = (stats["wheel_reply_latency_sum_us"][index] / count
                       if count else None)
            mean_text = "—" if mean_us is None else f"{mean_us / 1000.0:.1f} ms"
            max_text = f"{stats['wheel_reply_latency_max_us'][index] / 1000.0:.1f} ms"
            queries = stats["wheel_queries_sent"][index]
            replies = stats["wheel_replies_accepted"][index]
            timeouts = stats["wheel_reply_timeouts"][index]
            errors = stats["wheel_reply_errors"][index]
            value.set(f"{axis}: mean {mean_text}, max {max_text}; "
                      f"{replies}/{queries} replies, {timeouts} timeouts, {errors} errors")
