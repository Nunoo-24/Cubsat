"""Control definitions for the Ground Station (pure, no Tk): sliders, presets, estimates.

Slider ranges stay inside the ICD 0.5 ranges of ``tmtc_commands``. Presets were
measured on the Level 0 three-wheel simulator (hypothetical inertias 0.020-0.030
kg*m^2): a 62 degree POINT_AT move, time until the pointing error stays < 2 degrees.
They are starting points for the simulator only, not tuned values for hardware.
"""
import json
import math
import os
import pathlib
from dataclasses import dataclass

from Shared.python.tmtc_commands import COMMANDS, GAIN_FIELDS, validate_command

NOMINAL_INERTIA_KG_M2 = 0.025   # mid-point of the hypothetical effective inertias


@dataclass(frozen=True)
class SliderSpec:
    key: str          # wire field name (ICD 0.5 SET_CONTROL_GAINS)
    label: str
    unit: str
    minimum: float
    maximum: float
    resolution: float
    decimals: int
    hint: str


SLIDERS = (
    SliderSpec("kp_nm_rad", "Kp", "N\u00B7m/rad", .005, .6, .005, 3, "proportional: stiffness toward the reference"),
    SliderSpec("ki_nm_per_rad_s", "Ki", "N\u00B7m/(rad\u00B7s)", 0., .1, .001, 3, "integral: removes steady offset (0 = PD)"),
    SliderSpec("kd_nm_s_rad", "Kd", "N\u00B7m\u00B7s/rad", .005, .4, .005, 3, "derivative: damping of the body rate"),
    SliderSpec("max_torque_nm", "TORQUE", "N\u00B7m", .002, .05, .001, 3, "motor torque limit per wheel"),
    SliderSpec("max_reference_rate_deg_s", "SLEW", "\u00B0/s", 5., 180., 1., 0, "how fast the reference may move"),
    SliderSpec("max_wheel_rad_s", "WHEEL", "rad/s", 10., 200., 1., 0, "relative wheel speed limit"),
)


@dataclass(frozen=True)
class Preset:
    name: str
    gains: dict
    blurb: str
    source: str = "simulator"     # "simulator" (built-in, measured on the simulator only) or "user"


PRESETS = (
    Preset("ULTRA SMOOTH", dict(kp_nm_rad=.03, ki_nm_per_rad_s=0., kd_nm_s_rad=.05, max_torque_nm=.004,
                                max_reference_rate_deg_s=12., max_wheel_rad_s=40.),
           "Measured on the simulator only. Gentle, critically damped, very low torque. 62\u00B0 move settles in about 7.5 s."),
    Preset("BALANCED", dict(kp_nm_rad=.08, ki_nm_per_rad_s=0., kd_nm_s_rad=.06, max_torque_nm=.01,
                            max_reference_rate_deg_s=30., max_wheel_rad_s=40.),
           "Measured on the simulator only. Simulator default (PD). 62\u00B0 move settles in about 5.1 s."),
    Preset("PRECISION", dict(kp_nm_rad=.12, ki_nm_per_rad_s=.02, kd_nm_s_rad=.09, max_torque_nm=.01,
                             max_reference_rate_deg_s=30., max_wheel_rad_s=60.),
           "Measured on the simulator only. Adds an integral term to remove steady offset. 62\u00B0 move about 5.0 s."),
    Preset("RESPONSIVE", dict(kp_nm_rad=.25, ki_nm_per_rad_s=.02, kd_nm_s_rad=.12, max_torque_nm=.02,
                              max_reference_rate_deg_s=70., max_wheel_rad_s=100.),
           "Measured on the simulator only. Quick and still well damped. 62\u00B0 move about 3.7 s."),
    Preset("AGGRESSIVE", dict(kp_nm_rad=.5, ki_nm_per_rad_s=.05, kd_nm_s_rad=.2, max_torque_nm=.04,
                              max_reference_rate_deg_s=140., max_wheel_rad_s=200.),
           "Measured on the simulator only. Snap response, high torque and wheel speed. 62\u00B0 move about 2.4 s."),
)
DEFAULT_PRESET = "BALANCED"


def preset(name):
    return next(p for p in PRESETS if p.name == name)


def estimate_response(kp, kd, inertia=NOMINAL_INERTIA_KG_M2):
    """Natural frequency (rad/s) and damping ratio of the linear PD loop I*s^2 + kd*s + kp."""
    if kp <= 0 or kd < 0 or inertia <= 0:
        return 0., 0.
    return math.sqrt(kp/inertia), kd/(2*math.sqrt(kp*inertia))


def damping_label(zeta):
    """(text, state-colour key) for a damping ratio."""
    if zeta < .5:
        return "UNDERDAMPED - expect overshoot", "DISCONNECTED"
    if zeta < .7:
        return "LIGHTLY DAMPED", "STALE"
    if zeta <= 1.3:
        return "WELL DAMPED", "LIVE"
    return "OVERDAMPED - slow", "CONNECTING"


def gains_message(values):
    """Full SET_CONTROL_GAINS payload from slider values (rounded to the slider resolution)."""
    spec = {s.key: s for s in SLIDERS}
    return {key: round(float(values[key]), spec[key].decimals + 1) for key in GAIN_FIELDS}


def check_slider_ranges():
    """Sanity check used by tests: sliders sit inside the ICD 0.5 ranges."""
    fields = {f.name: f for f in COMMANDS["SET_CONTROL_GAINS"].fields}
    for s in SLIDERS:
        f = fields[s.key]
        assert f.minimum <= s.minimum and s.maximum <= f.maximum, s.key
    for p in PRESETS:
        for s in SLIDERS:
            assert s.minimum <= p.gains[s.key] <= s.maximum, (p.name, s.key)
    return True


# ---------------------------------------------------------------- user presets (JSON file in the home directory)
MAX_NAME_LENGTH = 24


def default_presets_path():
    return pathlib.Path.home() / ".cube_adcs_presets.json"


def _gains_problem(gains):
    """None if ``gains`` is a complete, in-range set of the six gain fields, else a short reason."""
    try:
        if not isinstance(gains, dict) or set(gains) != set(GAIN_FIELDS):
            return "gains must contain exactly the six gain fields"
        validate_command("SET_CONTROL_GAINS", gains_message(gains))
        for spec in SLIDERS:
            if not spec.minimum <= float(gains[spec.key]) <= spec.maximum:
                return f"{spec.key} outside the slider range [{spec.minimum}, {spec.maximum}]"
    except (KeyError, TypeError, ValueError) as error:
        return str(error)
    return None


def load_user_presets(path):
    """(presets, warnings) from the JSON file; never raises. A missing file is not a warning."""
    path = pathlib.Path(path)
    if not path.exists():
        return [], []
    try:
        entries = json.loads(path.read_text(encoding="utf-8"))["presets"]
        if not isinstance(entries, list):
            raise ValueError("'presets' must be a list")
    except (OSError, ValueError, KeyError, TypeError) as error:
        return [], [f"Ignored unreadable presets file {path.name}: {error}"]
    presets, warnings, seen = [], [], {p.name for p in PRESETS}
    for entry in entries:
        name = entry.get("name") if isinstance(entry, dict) else None
        problem = ("not a preset object" if not isinstance(entry, dict) else
                   "bad name" if not isinstance(name, str) or not name.strip() or len(name) > MAX_NAME_LENGTH else
                   "name already used" if name in seen else _gains_problem(entry.get("gains")))
        if problem:
            warnings.append(f"Skipped preset {name!r}: {problem}")
            continue
        seen.add(name)
        presets.append(Preset(name, gains_message(entry["gains"]), "User preset.", "user"))
    return presets, warnings


def save_user_preset(path, name, values):
    """Store ``values`` under ``name`` (overwrites the same user name). Raises ValueError on a bad name or values."""
    path = pathlib.Path(path)
    if not isinstance(name, str) or not name.strip() or len(name) > MAX_NAME_LENGTH:
        raise ValueError(f"name must be 1 to {MAX_NAME_LENGTH} characters")
    if name in {p.name for p in PRESETS}:
        raise ValueError(f"{name} is a built-in preset name")
    problem = _gains_problem(values)
    if problem:
        raise ValueError(problem)
    existing, warnings = load_user_presets(path)
    if path.exists() and warnings and not existing:          # unreadable file: keep it as a backup
        os.replace(path, path.with_suffix(".bak"))
    kept = [p for p in existing if p.name != name]
    kept.append(Preset(name, gains_message(values), "User preset.", "user"))
    payload = {"presets": [{"name": p.name, "gains": p.gains} for p in kept]}
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(payload, indent=1), encoding="utf-8")
    os.replace(temp, path)
