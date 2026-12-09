"""Virtual camera view scene (pure, no Tk).

The device does not stream pixels (1024-byte frame limit). CAMERA_DATA carries the
detector result; the sensor frame itself is blank except for one dark dot, so the GS
redraws exactly that frame and adds a clearly separate orientation overlay (horizon,
elevation circles, azimuth meridians) computed from the attitude quaternion.
"""
import math

from ..ui import theme as T
from .attitude_math import quaternion_matrix
from .scene_renderer import line, oval, poly, text

SENSOR = "#dfe7ee"
DOT = "#05080c"
DEFAULT_CAMERA = {"width": 160, "height": 120, "hfov_deg": 100.0, "point": None}


def clip_segment(p0, p1, xmin, ymin, xmax, ymax):
    """Liang-Barsky: clipped (p0, p1) inside the rectangle, or None."""
    x0, y0 = p0
    dx, dy = p1[0]-x0, p1[1]-y0
    t0, t1 = 0., 1.
    for p, q in ((-dx, x0-xmin), (dx, xmax-x0), (-dy, y0-ymin), (dy, ymax-y0)):
        if p == 0:
            if q < 0:
                return None
            continue
        r = q/p
        if p < 0:
            if r > t1:
                return None
            t0 = max(t0, r)
        else:
            if r < t0:
                return None
            t1 = min(t1, r)
    return (x0+t0*dx, y0+t0*dy), (x0+t1*dx, y0+t1*dy)


def pixel_of_world(rot, direction, width, height, hfov_deg):
    """Pinhole projection used by the device camera model (body +X is the optical axis); None if behind."""
    # body = R^T * direction
    bx = sum(rot[r][0]*direction[r] for r in range(3))
    by = sum(rot[r][1]*direction[r] for r in range(3))
    bz = sum(rot[r][2]*direction[r] for r in range(3))
    if bx <= 0.02:
        return None
    focal = width/(2*math.tan(math.radians(hfov_deg)/2))
    return (width-1)/2 - focal*by/bx, (height-1)/2 - focal*bz/bx


def _dir(azimuth_deg, elevation_deg):
    a, e = math.radians(azimuth_deg), math.radians(elevation_deg)
    return math.cos(e)*math.cos(a), math.cos(e)*math.sin(a), math.sin(e)


def point_offsets_deg(x_px, y_px, width, height, hfov_deg):
    """Angular offset of a pixel from the optical axis: (right/left azimuth offset, up/down)."""
    focal = width/(2*math.tan(math.radians(hfov_deg)/2))
    d_az = -math.degrees(math.atan((x_px-(width-1)/2)/focal))      # pixel-right is body -Y
    d_el = math.degrees(math.atan(((height-1)/2-y_px)/focal))
    return d_az, d_el


def build_camera_scene(width, height, quaternion, camera, state="LIVE", age_s=None, no_data_message=None):
    cam = camera or DEFAULT_CAMERA
    fw, fh, hfov = cam["width"], cam["height"], cam["hfov_deg"]
    dim = {"LIVE": 0.0, "STALE": .35, "NO DATA": .5, "DISCONNECTED": .45}.get(state, .5)

    def tint(c):
        return T.mix(c, T.VIEW_BG, dim) if dim else c

    top, bottom, margin = 58, 44, 16
    scale = max(.5, min((width-2*margin)/fw, (height-top-bottom)/fh))
    ox = (width-fw*scale)/2
    oy = top+((height-top-bottom)-fh*scale)/2

    def sx(x):
        return ox+(x+.5)*scale

    def sy(y):
        return oy+(y+.5)*scale

    prims = [poly([(0, 0), (width, 0), (width, height), (0, height)], fill=T.VIEW_BG)]
    prims.append(poly([(ox, oy), (ox+fw*scale, oy), (ox+fw*scale, oy+fh*scale), (ox, oy+fh*scale)],
                      fill=tint(SENSOR), outline=tint(T.FAINT), width=1))

    rot = quaternion_matrix(quaternion) if quaternion is not None else None
    if rot is not None:
        def curve(points, color, wd):
            prev = None
            for d in points:
                px = pixel_of_world(rot, d, fw, fh, hfov)
                if px is not None and prev is not None:
                    seg = clip_segment(prev, px, -.5, -.5, fw-.5, fh-.5)
                    if seg:
                        prims.append(line([(sx(seg[0][0]), sy(seg[0][1])), (sx(seg[1][0]), sy(seg[1][1]))], color, wd))
                prev = px
        grid = tint("#9fb3c4")
        for elev in (-60, -30, 30, 60):
            curve([_dir(a, elev) for a in range(0, 363, 3)], grid, 1)
        for az in range(0, 360, 30):
            curve([_dir(az, e) for e in range(-87, 90, 3)], grid, 1)
        curve([_dir(a, 0) for a in range(0, 363, 2)], tint(T.ACCENT_DK), 2)
        for az in range(0, 360, 30):                  # azimuth labels on the horizon
            px = pixel_of_world(rot, _dir(az, 0), fw, fh, hfov)
            if px and 8 < px[0] < fw-8 and 4 < px[1] < fh-10:
                prims.append(text(sx(px[0]), sy(px[1])+9, f"{az:03d}\u00B0", tint(T.ACCENT_DK), 7, bold=True))
        zen = pixel_of_world(rot, (0., 0., 1.), fw, fh, hfov)
        if zen and 6 < zen[0] < fw-6 and 6 < zen[1] < fh-6:
            prims.append(text(sx(zen[0]), sy(zen[1]), "Z\u2191", tint(T.AXIS[2]), 8, bold=True))

    cx, cy = sx((fw-1)/2), sy((fh-1)/2)           # optical axis (boresight)
    prims.append(line([(cx-10, cy), (cx+10, cy)], tint("#4d6178"), 1))
    prims.append(line([(cx, cy-10), (cx, cy+10)], tint("#4d6178"), 1))

    point = cam["point"]
    if point is not None:
        px, py, r = sx(point["x_px"]), sy(point["y_px"]), 3.5*scale
        prims.append(oval(px-r, py-r, px+r, py+r, fill=tint(DOT)))
        b = r+7
        for sxn, syn in ((-1, -1), (1, -1), (1, 1), (-1, 1)):    # detection brackets
            prims.append(line([(px+sxn*b, py+syn*(b-8)), (px+sxn*b, py+syn*b), (px+sxn*(b-8), py+syn*b)],
                              tint(T.ACCENT), 2))
        d_az, d_el = point_offsets_deg(point["x_px"], point["y_px"], fw, fh, hfov)
        prims.append(text(px, py-b-9, f"({point['x_px']:.1f}, {point['y_px']:.1f}) px  \u0394az {d_az:+.1f}\u00B0  \u0394el {d_el:+.1f}\u00B0",
                          tint(T.ACCENT_DK), 8, role="mono", bold=True))

    prims.append(text(18, 16, "VIRTUAL CAMERA", T.TEXT, 10, bold=True, anchor="w"))
    prims.append(text(18, 33, f"{fw}\u00D7{fh} px  -  {hfov:.0f}\u00B0 FOV  -  detector output",
                      T.MUTED, 8, anchor="w"))
    chip_bg, chip_fg = T.STATE_COLORS.get(state, T.STATE_COLORS["NO DATA"])
    prims.append(poly([(width-138, 12), (width-16, 12), (width-16, 36), (width-138, 36)],
                      fill=chip_bg, outline=chip_fg, width=1))
    prims.append(text(width-77, 24, f"\u25CF {state}", chip_fg, 9, bold=True))

    if state == "LIVE":
        if point is not None:
            msg, color = "TARGET DETECTED", T.GOOD
        else:
            msg, color = "NO TARGET IN VIEW", T.MUTED
    elif state == "STALE":
        msg, color = ("STALE" if age_s is None else f"STALE - {age_s:.1f} s since last camera packet"), T.WARN
    elif state == "DISCONNECTED":
        msg, color = "DISCONNECTED - last frame shown as history", T.BAD
    else:
        msg = no_data_message or "NO CAMERA DATA - control telemetry is off or the device sends none"
        color = T.MUTED
    prims.append(text(width/2, height-30, msg, color, 10, bold=True))
    prims.append(text(width/2, height-14, "Grid: drawn by the GS from the attitude quaternion. Sensor frame: dark point only.", T.FAINT, 7))
    return prims
