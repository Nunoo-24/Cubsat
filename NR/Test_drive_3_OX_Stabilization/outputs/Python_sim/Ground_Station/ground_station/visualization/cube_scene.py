"""3D orientation cube scene (pure Python, no Tk): quaternion -> drawing primitives.

World frame is +Z up. The cube is drawn rotated by the body-to-world quaternion
(Hamilton, scalar first) of ICD 0.3. A perspective camera orbits the scene.
The +X face carries a lens marker: +X is the project's body/camera-forward axis.
The geometry is illustrative, not measured hardware.
"""
import math

from ..ui import theme as T
from .attitude_math import quaternion_matrix, rotate
from .scene_renderer import convex_hull, line, oval, poly, text

CAM_DIST = 9.0
FLOOR_Z = -2.1
HALF = 1.0
AXIS_LEN = 2.15
BODY_BASE = "#5d7c9c"
FRONT_BASE = "#1c9bb0"
DARK = "#04070b"
_LIGHT = (-0.45, 0.60, -0.65)   # view space: left, up, toward the camera
_n = math.sqrt(sum(c * c for c in _LIGHT))
LIGHT = tuple(c / _n for c in _LIGHT)
DIM = {"LIVE": 0.0, "STALE": 0.32, "NO DATA": 0.42, "DISCONNECTED": 0.38}


class Camera:
    DEFAULT_AZ, DEFAULT_EL = -35.0, 22.0

    def __init__(self):
        self.reset()

    def reset(self):
        self.az, self.el, self.zoom = self.DEFAULT_AZ, self.DEFAULT_EL, 1.0

    def orbit(self, dx, dy):
        self.az = (self.az + dx * 0.4 + 180.0) % 360.0 - 180.0
        self.el = max(-85.0, min(85.0, self.el + dy * 0.4))

    def zoom_by(self, factor):
        self.zoom = max(0.45, min(2.6, self.zoom * factor))


def _face_corners(axis, sign):
    a, b = [i for i in range(3) if i != axis]
    out = []
    for ca, cb in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        v = [0.0, 0.0, 0.0]
        v[axis], v[a], v[b] = float(sign), float(ca), float(cb)
        out.append(tuple(v))
    return out


def build_cube_scene(width, height, quaternion, camera, state="LIVE", age_s=None, no_data_message=None,
                     face_states=None):
    """Return drawing primitives. ``quaternion`` may be None (illustrative pose)."""
    dim = DIM.get(state, 0.5)

    def tint(color):
        return T.mix(color, T.VIEW_BG, dim) if dim else color

    illustrative = quaternion is None
    rot = quaternion_matrix(quaternion if quaternion is not None else (1.0, 0.0, 0.0, 0.0))
    az, el = math.radians(camera.az), math.radians(camera.el)

    def view(v):
        x, y, z = v
        xp = math.cos(az) * x - math.sin(az) * y
        yp = math.sin(az) * x + math.cos(az) * y
        return xp, z * math.cos(el) + yp * math.sin(el), yp * math.cos(el) - z * math.sin(el)

    cx, cy = width / 2.0, height * 0.52
    unit = min(width, height * 1.15) * 0.18 * camera.zoom

    def proj(v):
        sx, sy, d = view(v)
        k = CAM_DIST / (CAM_DIST + d)
        return cx + sx * unit * k, cy - sy * unit * k, d

    prims = []
    # -- background gradient --------------------------------------------------
    bands = 18
    for i in range(bands):
        y0, y1 = height * i / bands, height * (i + 1) / bands + 1
        prims.append(poly([(0, y0), (width, y0), (width, y1), (0, y1)],
                          fill=T.mix(T.VIEW_TOP, T.VIEW_BOTTOM, i / (bands - 1))))

    # -- floor grid + shadow --------------------------------------------------
    for i in range(-4, 5):
        c = T.mix("#31506c" if i == 0 else "#243a52", T.VIEW_BG, abs(i) / 6.0 + dim * 0.5)
        prims.append(line([proj((-4, i, FLOOR_Z)), proj((4, i, FLOOR_Z))], c, 1))
        prims.append(line([proj((i, -4, FLOOR_Z)), proj((i, 4, FLOOR_Z))], c, 1))
    corners = [rotate(rot, (sx * HALF, sy * HALF, sz * HALF))
               for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    shadow = convex_hull([(c[0] * 0.92, c[1] * 0.92) for c in corners])
    if len(shadow) >= 3:
        prims.append(poly([proj((x, y, FLOOR_Z)) for x, y in shadow],
                          fill=T.mix("#04080d", T.VIEW_BG, 0.68 + dim * 0.2)))

    # -- body axes (those pointing away are drawn first so the cube hides them)
    axes = []
    for i, name in enumerate("XYZ"):
        e = [0.0, 0.0, 0.0]
        e[i] = AXIS_LEN
        tip = rotate(rot, e)
        label = rotate(rot, [c * 1.13 for c in e])
        unit_vec = [1.0 if k == i else 0.0 for k in range(3)]
        start = rotate(rot, [c * HALF for c in unit_vec])
        axes.append((view(tip)[2], i, name, proj(start), proj(tip), proj(label)))

    def draw_axis(item):
        _, i, name, p0, p1, pl = item
        color = tint(T.AXIS[i])
        prims.append(line([p0, p1], color, 2.5, arrow=True))
        prims.append(text(pl[0], pl[1], name, color, 10, bold=True))

    for item in axes:
        if item[0] > 0.15:
            draw_axis(item)

    # -- cube faces -------------------------------------------------------------
    faces = []
    for axis in range(3):
        for sign in (-1, 1):
            n = [0.0, 0.0, 0.0]
            n[axis] = float(sign)
            nv = view(rotate(rot, n))
            center_world = rotate(rot, [c * HALF for c in n])
            cv = view(center_world)
            if nv[0] * cv[0] + nv[1] * cv[1] + nv[2] * (cv[2] + CAM_DIST) >= 0:
                continue                              # back face
            pts = [proj(rotate(rot, [c * HALF for c in corner]))
                   for corner in _face_corners(axis, sign)]
            faces.append((sum(p[2] for p in pts) / 4.0, axis, sign, nv, pts))
    faces.sort(key=lambda f: -f[0])

    for _, axis, sign, nv, pts in faces:
        diffuse = max(0.0, nv[0] * LIGHT[0] + nv[1] * LIGHT[1] + nv[2] * LIGHT[2])
        base = FRONT_BASE if (axis == 0 and sign == 1) else BODY_BASE
        fill = tint(T.mix(DARK, base, 0.42 + 0.58 * diffuse))
        face_id = f"{'+' if sign > 0 else '-'}{'XYZ'[axis]}"
        face_state = (face_states or {}).get(face_id)
        if face_state == "yellow":
            fill, outline = "#d6a829", "#ffe48b"
        elif face_state == "green":
            fill, outline = "#238b58", "#8ef0b0"
        else:
            outline = tint(T.mix(fill, "#cfe6f5", 0.38))
        prims.append(("face_poly", pts, fill, outline, 1.8 if face_state else 1.4, face_id))
        facing = -nv[2]
        if axis == 0 and sign == 1:
            for radius, f, o, w in ((0.46, "#0a1a24", T.ACCENT, 2.2), (0.27, "#103a4b", "#2b8ea3", 1.2)):
                ring = [proj(rotate(rot, (HALF * 1.003, radius * math.cos(t), radius * math.sin(t))))
                        for t in [k * math.pi / 14 for k in range(28)]]
                prims.append(poly(ring, fill=tint(f), outline=tint(o), width=w))
            gx, gy, _ = proj(rotate(rot, (HALF * 1.004, -0.10, 0.11)))
            prims.append(oval(gx - 3, gy - 3, gx + 3, gy + 3, fill=tint("#9be7f4")))
            pos = proj(rotate(rot, (HALF * 1.003, 0.0, -0.72)))
        else:
            pos = proj(rotate(rot, [c * HALF * 1.003 for c in
                                    ((sign if a == axis else 0.0) for a in range(3))]))
        if facing > 0.35:
            label = f"{'+' if sign > 0 else '-'}{'XYZ'[axis]}"
            prims.append(text(pos[0], pos[1], label, tint(T.mix(fill, "#ffffff", 0.70)), 9, bold=True))

    for item in axes:
        if item[0] <= 0.15:
            draw_axis(item)

    # -- world-axes gizmo ---------------------------------------------------------
    gx, gy = 56.0, height - 64.0
    prims.append(oval(gx - 38, gy - 38, gx + 38, gy + 38, fill="#0a121b", outline=T.BORDER, width=1))
    g_axes = []
    for i, name in enumerate("XYZ"):
        e = [0.0, 0.0, 0.0]
        e[i] = 1.0
        sx, sy, d = view(e)
        g_axes.append((d, i, name, sx, sy))
    for d, i, name, sx, sy in sorted(g_axes, reverse=True):
        end = (gx + sx * 26, gy - sy * 26)
        prims.append(line([(gx, gy), end], T.mix(T.AXIS[i], T.VIEW_BG, 0.35), 2))
        prims.append(text(gx + sx * 33, gy - sy * 33, name, T.mix(T.AXIS[i], T.VIEW_BG, 0.2), 8, bold=True))
    prims.append(text(gx, gy + 50, "WORLD", T.FAINT, 7, bold=True))

    # -- heads-up display -----------------------------------------------------------
    prims.append(text(18, 16, "ATTITUDE VIEW", T.TEXT, 10, bold=True, anchor="w"))
    prims.append(text(18, 33, "Body-to-world quaternion  -  Hamilton, scalar first", T.MUTED, 8, anchor="w"))
    chip_bg, chip_fg = T.STATE_COLORS.get(state, T.STATE_COLORS["NO DATA"])
    prims.append(poly([(width - 138, 12), (width - 16, 12), (width - 16, 36), (width - 138, 36)],
                      fill=chip_bg, outline=chip_fg, width=1))
    prims.append(text(width - 77, 24, f"\u25CF {state}", chip_fg, 9, bold=True))
    prims.append(text(width - 16, 50, "drag: orbit   |   wheel: zoom   |   double-click: reset",
                      T.FAINT, 8, anchor="e"))

    if state != "LIVE":
        if state == "STALE":
            head = "STALE" if age_s is None else f"STALE  -  {age_s:.1f} s since last packet"
            sub = "Last received pose is shown dimmed"
        elif state == "DISCONNECTED":
            head = "DISCONNECTED"
            sub = ("Reference pose is illustrative" if illustrative
                   else "Last received pose retained as history")
        else:
            head = "NO DATA"
            sub = no_data_message or "Waiting for the first valid ATTITUDE_3D_DATA; pose shown is illustrative"
        bx0, bx1 = width / 2 - 250, width / 2 + 250
        by0, by1 = height - 74, height - 22
        prims.append(poly([(bx0, by0), (bx1, by0), (bx1, by1), (bx0, by1)],
                          fill="#0a121b", outline=chip_fg, width=1))
        prims.append(text(width / 2, by0 + 17, head, chip_fg, 11, bold=True))
        prims.append(text(width / 2, by0 + 36, sub, T.MUTED, 9))
    return prims
