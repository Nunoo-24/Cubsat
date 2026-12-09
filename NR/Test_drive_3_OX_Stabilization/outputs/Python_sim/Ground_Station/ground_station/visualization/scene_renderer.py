"""Tiny drawing-primitive layer.

Scene builders (cube, charts) return plain tuples; ``paint_tk`` draws them on a
``tkinter.Canvas``. Keeping the scene Tk-free makes it unit-testable without a
display. Primitive formats::

    ("poly", [(x, y), ...], fill, outline, width)
    ("line", [(x, y), ...], color, width, arrow, dash)
    ("text", x, y, string, color, size, role, bold, anchor)
    ("oval", x0, y0, x1, y1, fill, outline, width)
"""
from ..ui import theme as T


def poly(points, fill=None, outline=None, width=1):
    return ("poly", [tuple(p[:2]) for p in points], fill, outline, width)


def line(points, color, width=1, arrow=False, dash=None):
    return ("line", [tuple(p[:2]) for p in points], color, width, arrow, dash)


def text(x, y, string, color, size=10, role="ui", bold=False, anchor="center"):
    return ("text", x, y, string, color, size, role, bold, anchor)


def oval(x0, y0, x1, y1, fill=None, outline=None, width=1):
    return ("oval", x0, y0, x1, y1, fill, outline, width)


def convex_hull(points):
    """Andrew's monotone chain; returns hull vertices in order."""
    pts = sorted(set((round(p[0], 9), round(p[1], 9)) for p in points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _flat(points):
    return [c for p in points for c in p]


def paint_tk(canvas, prims):
    canvas.delete("all")
    for p in prims:
        kind = p[0]
        if kind == "poly":
            _, pts, fill, outline, width = p
            canvas.create_polygon(_flat(pts), fill=fill or "", outline=outline or "",
                                  width=width if outline else 0)
        elif kind == "face_poly":
            _, pts, fill, outline, width, face_id = p
            canvas.create_polygon(_flat([point[:2] for point in pts]), fill=fill or "", outline=outline or "",
                                  width=width if outline else 0,
                                  tags=("cube_face", f"cube_face:{face_id}"))
        elif kind == "line":
            _, pts, color, width, arrow, dash = p
            opts = {"fill": color, "width": width, "capstyle": "round", "joinstyle": "round"}
            if arrow:
                opts.update(arrow="last", arrowshape=(10, 12, 4))
            if dash:
                opts["dash"] = dash
            canvas.create_line(_flat(pts), **opts)
        elif kind == "text":
            _, x, y, string, color, size, role, bold, anchor = p
            family = T.MONO_FONT if role == "mono" else T.UI_FONT
            font = (family, size, "bold") if bold else (family, size)
            canvas.create_text(x, y, text=string, fill=color, font=font, anchor=anchor)
        elif kind == "oval":
            _, x0, y0, x1, y1, fill, outline, width = p
            canvas.create_oval(x0, y0, x1, y1, fill=fill or "", outline=outline or "",
                               width=width if outline else 0)
