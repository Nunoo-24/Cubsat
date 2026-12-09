"""Small bounded black-target detector for live Ground Station camera frames.

The detector is a display aid; the firmware S7 detector remains the control
path. Coordinates are mapped back to the original image after optional
downsampling.
"""
from __future__ import annotations

import math


def detect_black_point(image, *, min_contrast=40, min_area=5,
                       max_area_fraction=0.04, ambiguity_ratio=0.7):
    """Detect one compact dark blob in a Pillow image; return status and centroid."""
    gray = image.convert("L")
    original_size = gray.size
    if not original_size[0] or not original_size[1]:
        return {"status": "INVALID", "point": None}
    scale = min(1.0, 320.0 / max(original_size))
    if scale < 1.0:
        gray = gray.resize((max(1, round(original_size[0] * scale)),
                            max(1, round(original_size[1] * scale))))
    width, height = gray.size
    pixels = gray.tobytes()
    hist = [0] * 256
    for value in pixels:
        hist[value] += 1
    total = len(pixels)
    median_count = (total + 1) // 2
    cumulative = 0
    background = dark = 0
    dark_target = max(1, min_area // 2)
    dark_found = median_found = False
    for level, count in enumerate(hist):
        cumulative += count
        if not dark_found and cumulative >= dark_target:
            dark, dark_found = level, True
        if not median_found and 2 * cumulative >= total:
            background, median_found = level, True
            break
    if background - dark < min_contrast:
        return {"status": "LOW_CONTRAST", "point": None}
    threshold = dark + 0.5 * (background - dark)
    mask = bytearray(1 if value < threshold else 0 for value in pixels)
    seen = bytearray(total)
    min_candidate_area = max(3, min_area)
    max_candidate_area = max(min_candidate_area, int(total * max_area_fraction))
    candidates = []

    for index, active in enumerate(mask):
        if not active or seen[index]:
            continue
        stack = [index]
        seen[index] = 1
        area = 0
        weight_sum = weighted_x = weighted_y = intensity_sum = 0.0
        min_x = max_x = index % width
        min_y = max_y = index // width
        touches_border = False
        while stack:
            current = stack.pop()
            x, y = current % width, current // width
            value = pixels[current]
            weight = max(1.0, threshold - value)
            area += 1
            weight_sum += weight
            weighted_x += x * weight
            weighted_y += y * weight
            intensity_sum += value
            min_x, max_x = min(min_x, x), max(max_x, x)
            min_y, max_y = min(min_y, y), max(max_y, y)
            touches_border |= x == 0 or y == 0 or x == width - 1 or y == height - 1
            for ny in range(max(0, y - 1), min(height, y + 2)):
                row = ny * width
                for nx in range(max(0, x - 1), min(width, x + 2)):
                    neighbor = row + nx
                    if mask[neighbor] and not seen[neighbor]:
                        seen[neighbor] = 1
                        stack.append(neighbor)
        box_w, box_h = max_x - min_x + 1, max_y - min_y + 1
        aspect = box_w / box_h
        fill = area / (box_w * box_h)
        if (touches_border or area < min_candidate_area or area > max_candidate_area
                or not 0.4 <= aspect <= 2.5 or fill < 0.35):
            continue
        # Check a thin surrounding ring to reject dark texture/shadows.
        ring = []
        for y in range(max(0, min_y - 2), min(height, max_y + 3)):
            for x in range(max(0, min_x - 2), min(width, max_x + 3)):
                if min_x <= x <= max_x and min_y <= y <= max_y:
                    continue
                ring.append(pixels[y * width + x])
        local_contrast = (sum(ring) / len(ring) - intensity_sum / area) if ring else 0.0
        if local_contrast < min_contrast:
            continue
        candidates.append({
            "x": weighted_x / weight_sum / scale,
            "y": weighted_y / weight_sum / scale,
            "area": area,
            "fill": fill,
            "contrast": local_contrast,
        })

    candidates.sort(key=lambda value: value["area"], reverse=True)
    if not candidates:
        return {"status": "NOT_FOUND", "point": None}
    if len(candidates) > 1 and candidates[1]["area"] >= ambiguity_ratio * candidates[0]["area"]:
        return {"status": "AMBIGUOUS", "point": None}
    return {"status": "DETECTED", "point": candidates[0]}


def angular_errors(point, width, height, hfov_deg=60.0):
    """Return image-right and image-up point offsets from camera boresight."""
    if not point or width <= 0 or height <= 0 or not math.isfinite(hfov_deg) or not 1 < hfov_deg < 179:
        return None
    focal = width / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))
    dx = point["x"] - (width - 1) / 2.0
    dy = (height - 1) / 2.0 - point["y"]
    return math.degrees(math.atan2(dx, focal)), math.degrees(math.atan2(dy, focal))


def camera_frame_pitch_roll(image_right_up):
    """Map camera image offsets to camera-frame pitch (up) and roll (right).

    The camera-to-body mounting rotation is not calibrated in the Ground
    Station, so these remain camera-frame angles rather than body-axis errors.
    """
    if image_right_up is None or len(image_right_up) != 2:
        return None
    image_right, image_up = image_right_up
    if not math.isfinite(image_right) or not math.isfinite(image_up):
        return None
    return image_up, image_right


def vertical_fov_from_horizontal(hfov_deg, width, height):
    """Derive vertical FOV from horizontal FOV and image aspect, assuming square pixels."""
    if (width <= 0 or height <= 0 or not math.isfinite(hfov_deg)
            or not 1 < hfov_deg < 179):
        raise ValueError("valid image dimensions and horizontal FOV are required")
    return math.degrees(2.0 * math.atan((height / width) * math.tan(math.radians(hfov_deg) / 2.0)))
