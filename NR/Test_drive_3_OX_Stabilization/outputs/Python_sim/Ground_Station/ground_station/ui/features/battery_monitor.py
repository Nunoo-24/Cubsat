"""Battery telemetry display component for the Cube Diagnostics tab."""
from tkinter import ttk

from .. import theme as T
from ...features.sensors.battery_monitor import battery_voltage_label


class BatteryMonitorView(ttk.LabelFrame):
    """Display last reported battery pack and ADC readings."""

    def __init__(self, parent):
        super().__init__(parent, text="BATTERY", padding=(10, 7))
        self._value = ttk.Label(self, text="Waiting for battery telemetry", font=T.ui(10, "bold"))
        self._value.pack(anchor="w")
        self._details = ttk.Label(self, text="No sample received", style="Small.TLabel")
        self._details.pack(anchor="w", pady=(3, 0))

    def update_sample(self, sample):
        voltage = battery_voltage_label(sample)
        state = ("LOW BATTERY WARNING" if sample["low_warning"] else
                 "LIVE" if sample["available"] else f"UNAVAILABLE: {sample['event']}")
        self._value.configure(text=f"{state}  |  {voltage}")
        raw = sample["raw_voltage_V"]
        pin = sample["adc_pin_mV"]
        details = []
        if raw is not None:
            details.append(f"raw pack {raw:.3f} V")
        if sample["average_cell_voltage_V"] is not None:
            details.append(f"{sample['average_cell_voltage_V']:.3f} V/cell average estimate")
        details.append(f"warning at {sample['warning_threshold_V']:.1f} V pack")
        if pin is not None:
            details.append(f"ADC pin {pin:.1f} mV")
        self._details.configure(text="  |  ".join(details) if details else "No ADC sample")
