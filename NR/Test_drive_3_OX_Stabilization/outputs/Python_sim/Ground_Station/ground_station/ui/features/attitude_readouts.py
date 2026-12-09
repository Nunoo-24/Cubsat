"""Quaternion, Euler angle, body-rate, and wheel-speed readout cards."""
import tkinter as tk


def build(parent, station):
    station.attitude_subtitle_var = tk.StringVar(
        value="quaternion (wxyz)  |  Euler derived for display")
    card, body = station.card(parent, "ATTITUDE", station.attitude_subtitle_var)
    card.grid(row=0, column=0, columnspan=2, sticky="ew")
    body.columnconfigure(2, minsize=16)
    station.q_vals = [station._kv(body, i, 0, name)
                      for i, name in enumerate(("W", "X", "Y", "Z"))]
    station.e_vals = [station._kv(body, i, 3, name)
                      for i, name in enumerate(("ROLL", "PITCH", "YAW"))]
    station.norm_val = station._kv(body, 3, 3, "|q|")

    station.rate_card_title = tk.StringVar(value="BODY RATE")
    station.rate_card_subtitle = tk.StringVar(value="rad/s")
    card, body = station.card(parent, station.rate_card_title, station.rate_card_subtitle)
    card.grid(row=2, column=0, sticky="nsew", padx=(0, 5), pady=(10, 0))
    station.rate_vals = [station._kv(body, i, 0, name)
                         for i, name in enumerate(("X", "Y", "Z"))]

    station.wheel_card_title = tk.StringVar(value="WHEEL X/Y/Z SPEED (relative)")
    station.wheel_card_subtitle = tk.StringVar(value="rad/s")
    station.wheel_axis_names = [tk.StringVar(value=name) for name in ("X", "Y", "Z")]
    card, body = station.card(parent, station.wheel_card_title, station.wheel_card_subtitle)
    card.grid(row=2, column=1, sticky="nsew", padx=(5, 0), pady=(10, 0))
    station.wheel_vals = [station._kv(body, i, 0, name)
                          for i, name in enumerate(station.wheel_axis_names)]
