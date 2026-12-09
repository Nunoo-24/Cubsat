"""Strip-chart scene (pure Python, no Tk): time series -> drawing primitives."""
import math

from ..ui import theme as T
from .scene_renderer import line, oval, poly, text

GAP_S = 0.5          # a break longer than this splits a trace (same as the stale limit)
MARGIN_L, MARGIN_R, MARGIN_T, MARGIN_B = 58, 14, 50, 26


def nice_step(raw):
    if raw <= 0 or not math.isfinite(raw):
        return 1.0
    exp = math.floor(math.log10(raw))
    f = raw / 10 ** exp
    nf = 1 if f <= 1 else 2 if f <= 2 else 5 if f <= 5 else 10
    return nf * 10 ** exp


def y_axis(values, include_zero=True, target_ticks=4):
    """Return (lo, hi, step) covering ``values`` with round tick positions."""
    finite = [v for v in values if math.isfinite(v)]
    if include_zero:
        finite += [0.0]
    lo, hi = (min(finite), max(finite)) if finite else (-1.0, 1.0)
    if hi - lo < 1e-9:
        lo, hi = lo - 0.5, hi + 0.5
    pad = (hi - lo) * 0.08
    lo, hi = lo - pad, hi + pad
    step = nice_step((hi - lo) / target_ticks)
    return math.floor(lo / step) * step, math.ceil(hi / step) * step, step


def _tick_label(value, step):
    decimals = max(0, -math.floor(math.log10(step)))
    text_ = f"{value:.{decimals}f}"
    return "0" if float(text_) == 0 else text_


def build_chart_scene(width, height, title, unit, series, now, window_s=20.0):
    """``series``: list of dicts ``{"name", "color", "points"}``.

    ``points`` is a time-ordered list of ``(t_seconds, value)`` tuples or ``None``
    gap markers (new connection). Time is the GS-local monotonic receive time.
    """
    prims = [poly([(0, 0), (width, 0), (width, height), (0, height)], fill=T.VIEW_BG)]
    plot_l, plot_r = MARGIN_L, width - MARGIN_R
    plot_t, plot_b = MARGIN_T, height - MARGIN_B
    pw, ph = max(1, plot_r - plot_l), max(1, plot_b - plot_t)
    t0 = now - window_s

    windowed = []
    for s in series:
        pts = [p for p in s["points"] if p is None or (p[0] >= t0 and math.isfinite(p[1]))]
        windowed.append(pts)
    values = [p[1] for pts in windowed for p in pts if p is not None]
    lo, hi, step = y_axis(values)

    def px(t):
        return plot_l + (t - t0) / window_s * pw

    def py(v):
        return plot_b - (v - lo) / (hi - lo) * ph

    # grid
    n = int(round((hi - lo) / step))
    for i in range(n + 1):
        v = lo + i * step
        y = py(v)
        prims.append(line([(plot_l, y), (plot_r, y)], "#2f4560" if abs(v) < step * 1e-6 else "#17232f", 1))
        prims.append(text(plot_l - 8, y, _tick_label(v, step), T.MUTED, 8, role="mono", anchor="e"))
    for k in range(0, int(window_s) + 1, 5):
        x = plot_l + k / window_s * pw
        prims.append(line([(x, plot_t), (x, plot_b)], "#131e29", 1))
        label = "now" if k == int(window_s) else f"-{int(window_s) - k}s"
        prims.append(text(x, plot_b + 13, label, T.FAINT, 8, anchor="center"))
    prims.append(line([(plot_l, plot_t), (plot_l, plot_b), (plot_r, plot_b)], T.BORDER, 1))

    # title + legend
    prims.append(text(14, 14, title, T.TEXT, 9, bold=True, anchor="w"))
    prims.append(text(width - 14, 14, unit, T.MUTED, 8, anchor="e"))
    slot = (width - 28) / max(1, len(series))
    for idx, (s, pts) in enumerate(zip(series, windowed)):
        x = 14 + idx * slot
        last = next((p for p in reversed(pts) if p is not None), None)
        prims.append(poly([(x, 31), (x + 8, 31), (x + 8, 39), (x, 39)], fill=s["color"]))
        label = f"{s['name']}  " + ("-" if last is None else f"{last[1]:+.3g}")
        prims.append(text(x + 14, 35, label, T.TEXT, 8, role="mono", anchor="w"))

    # traces
    any_points = False
    for s, pts in zip(series, windowed):
        segment, prev_t = [], None

        def flush():
            if len(segment) >= 2:
                prims.append(line(list(segment), s["color"], 1.6))
            elif len(segment) == 1:
                x, y = segment[0]
                prims.append(oval(x - 1.8, y - 1.8, x + 1.8, y + 1.8, fill=s["color"]))
            segment.clear()

        for p in pts:
            if p is None or (prev_t is not None and p[0] - prev_t > GAP_S):
                flush()
            if p is None:
                prev_t = None
                continue
            segment.append((px(p[0]), py(p[1])))
            prev_t = p[0]
            any_points = True
        flush()
    if not any_points:
        prims.append(text((plot_l + plot_r) / 2, (plot_t + plot_b) / 2,
                          "no data in the last %d s" % window_s, T.FAINT, 9))
    return prims
