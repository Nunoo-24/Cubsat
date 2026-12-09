"""Small deterministic simulator detector/projection; no S1/firmware claim."""
from dataclasses import dataclass
import math


def wrap(angle):
    return (angle + math.pi) % math.tau - math.pi


@dataclass(frozen=True)
class Detection:
    x_px: float
    y_px: float
    area: int
    confidence: float


def detect_point(pixels, width, height, *, threshold=70, min_area=5):
    """Largest isolated dark compact component on a light background, grayscale.

    The confidence is a geometric heuristic, not a calibrated probability.
    Reject similarly sized competitors, borders and large/diffuse dark regions.
    """
    if len(pixels) != width * height or not 2 <= width <= 640 or not 2 <= height <= 480:
        raise ValueError("invalid grayscale frame dimensions")
    seen = bytearray(len(pixels))
    candidates = []
    for start, value in enumerate(pixels):
        if seen[start] or value >= threshold:
            continue
        seen[start] = 1
        stack = [start]
        count = sx = sy = 0
        left, top, right, bottom = width, height, 0, 0
        while stack:
            index = stack.pop()
            y, x = divmod(index, width)
            count += 1
            sx += x
            sy += y
            left, right = min(left, x), max(right, x)
            top, bottom = min(top, y), max(bottom, y)
            neighbors = []
            if x: neighbors.append(index - 1)
            if x + 1 < width: neighbors.append(index + 1)
            if y: neighbors.append(index - width)
            if y + 1 < height: neighbors.append(index + width)
            for neighbor in neighbors:
                if not seen[neighbor] and pixels[neighbor] < threshold:
                    seen[neighbor] = 1
                    stack.append(neighbor)
        bw, bh = right-left+1, bottom-top+1
        fill = count / (bw*bh)
        if (min_area <= count <= width*height*.04 and left > 0 and top > 0 and
                right < width-1 and bottom < height-1 and
                .4 <= bw/bh <= 2.5 and fill >= .35):
            candidates.append(Detection(sx/count, sy/count, count, min(1., fill)))
    candidates.sort(key=lambda point: point.area, reverse=True)
    if not candidates or (len(candidates) > 1 and candidates[1].area >= .7*candidates[0].area):
        return None
    return candidates[0]


def bearing_from_pixel(x_px, width, hfov_deg=60., center_fraction=.5, sign=-1):
    if (type(width) is not int or not 2 <= width <= 640 or
            type(sign) is not int or sign not in (-1, 1) or
            any(type(v) not in (int, float) or not math.isfinite(v)
                for v in (x_px, hfov_deg, center_fraction)) or
            not 0 <= x_px < width or not 10 <= hfov_deg <= 120 or
            not .25 <= center_fraction <= .75):
        raise ValueError("invalid pinhole mapping")
    focal = width / (2 * math.tan(math.radians(hfov_deg)/2))
    return sign * math.atan((x_px - center_fraction*(width-1)) / focal)


def virtual_frame(target_world_rad, body_yaw_rad, *, width=160, height=90, hfov_deg=100.):
    """Render a noiseless point seen by a camera attached to body +X.

    Pixel-right is body -Y, hence negative bearing. This is the separate
    synthetic visual path, not the external webcam frame or an onboard camera.
    """
    bearing = wrap(target_world_rad-body_yaw_rad)
    pixels = bytearray([255]) * (width*height)
    if abs(bearing) < math.radians(hfov_deg)/2:
        focal = width / (2*math.tan(math.radians(hfov_deg)/2))
        x, y = (width-1)/2 - focal*math.tan(bearing), (height-1)/2
        for row in range(max(0, int(y)-4), min(height, int(y)+5)):
            for col in range(max(0, int(x)-4), min(width, int(x)+5)):
                if (col-x)**2 + (row-y)**2 <= 3.5**2:
                    pixels[row*width+col] = 0
    return pixels
