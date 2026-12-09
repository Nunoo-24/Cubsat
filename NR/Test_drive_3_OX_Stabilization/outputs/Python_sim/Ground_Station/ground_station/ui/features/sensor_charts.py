"""Live body-rate, wheel-speed, and derived-angle history plots."""
import tkinter as tk

from .. import theme as T
from ..widgets import StripChart


def build(parent, station):
    charts = tk.Frame(parent, bg=T.BG)
    charts.grid(row=2, column=0, sticky="ew", pady=(10, 0), padx=(0, 10))
    for index in range(3):
        charts.columnconfigure(index, weight=1, uniform="charts")
    station.chart_rate = StripChart(charts, "IMU GYROSCOPE", "rad/s")
    station.chart_wheel = StripChart(charts, "IMU ACCELEROMETER", "m/s²")
    station.chart_euler = StripChart(charts, "MAGNETOMETER FIELD", "µT")
    for index, chart in enumerate((station.chart_rate, station.chart_wheel, station.chart_euler)):
        chart.grid(row=0, column=index, sticky="ew", padx=(0, 8) if index < 2 else 0)
