"""Shared visual theme for the Ground Station (colours, fonts, colour helpers)."""

BG = "#090e15"          # window background
PANEL = "#111a26"       # card background
PANEL_2 = "#0d1520"     # inset areas (tables, terminals)
VIEW_TOP = "#0e1a27"    # 3D / chart viewport gradient (top)
VIEW_BOTTOM = "#070c12"  # 3D / chart viewport gradient (bottom)
VIEW_BG = "#0a121b"
BORDER = "#1f2f43"
TEXT = "#dce6f2"
MUTED = "#7f93aa"
FAINT = "#4d6178"
ACCENT = "#22b8cf"
ACCENT_DK = "#127a8a"
GOOD = "#3ddc97"
WARN = "#f5b942"
BAD = "#ff6b81"
INFO = "#6aa7ff"

AXIS = ("#ff5d6c", "#5fd38d", "#5aa2ff")   # body X, Y, Z
SERIES = ("#ff7a88", "#6be3a2", "#6eb0ff")  # chart traces 1..3

# state -> (chip background, chip foreground)
STATE_COLORS = {
    "LIVE": ("#10362b", GOOD),
    "STALE": ("#3b2f12", WARN),
    "NO DATA": ("#1b2635", MUTED),
    "DISCONNECTED": ("#3a1f2a", BAD),
    "CONNECTING": ("#14304a", INFO),
}

UI_FONT = "Helvetica"
MONO_FONT = "Courier"


def init_fonts(root):
    """Pick the best installed fonts; call once after the Tk root exists."""
    global UI_FONT, MONO_FONT
    from tkinter import font as tkfont
    families = set(tkfont.families(root))
    UI_FONT = next((f for f in ("Segoe UI", "SF Pro Text", "Helvetica Neue", "Inter",
                                "Ubuntu", "DejaVu Sans", "Arial") if f in families), "Helvetica")
    MONO_FONT = next((f for f in ("Consolas", "Cascadia Mono", "SF Mono", "Menlo",
                                  "DejaVu Sans Mono", "Liberation Mono") if f in families), "Courier")


def ui(size, *style):
    return (UI_FONT, size, *style)


def mono(size, *style):
    return (MONO_FONT, size, *style)


def _rgb(color):
    color = color.lstrip("#")
    return int(color[0:2], 16), int(color[2:4], 16), int(color[4:6], 16)


def mix(a, b, t):
    """Linear blend: t=0 -> a, t=1 -> b (hex strings)."""
    t = max(0.0, min(1.0, t))
    ra, ga, ba = _rgb(a)
    rb, gb, bb = _rgb(b)
    return "#%02x%02x%02x" % (round(ra + (rb - ra) * t), round(ga + (gb - ga) * t),
                              round(ba + (bb - ba) * t))
