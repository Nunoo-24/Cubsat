"""Bounded local scenario input. HTTP never calls or mutates the plant."""
from collections import deque
from dataclasses import dataclass
import math
import secrets
import threading
import time


MAX_EVENTS = 64
MAX_FRAME_AGE_US = 250_000


class InputError(ValueError):
    def __init__(self, message, status=400):
        super().__init__(message)
        self.status = status


@dataclass(frozen=True)
class Observation:
    session: int
    kind: str
    received_ns: int
    capture_host_ns: int
    data: dict


def number(value, name, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise InputError(f"invalid {name}")
    return value


def integer(value, name, low=0, high=(1 << 53)-1):
    if type(value) is not int or not low <= value <= high:
        raise InputError(f"invalid {name}")
    return value


class ScenarioInbox:
    def __init__(self, *, clock_ns=time.monotonic_ns, session_seed=None, scene_enabled=False):
        self.clock_ns = clock_ns
        self.scene_enabled = scene_enabled
        self._lock = threading.Lock()
        self._events = deque()
        # Do not let an old page's session 1 become valid again after restart.
        # Tests can inject a seed; model evolution never depends on this ID.
        self._session = secrets.randbelow(1 << 52) if session_seed is None else integer(session_seed, "session seed", 0, (1 << 52)-1)
        self._active = False
        self._last_capture_ms = -1.
        self._last_seq = -1

    def submit(self, action, data):
        if not isinstance(data, dict):
            raise InputError("expected a JSON object")
        with self._lock:
            if len(self._events) >= MAX_EVENTS:
                raise InputError("scenario input queue is full", 429)
            now = self.clock_ns()
            if action == "session":
                required = {"source", "hfov_deg", "center_fraction", "sign", "feedback"}
                if not required <= data.keys() or data.keys()-required-{"vertical_sign", "center_y_fraction"}:
                    raise InputError("invalid session fields")
                if data["source"] not in ("webcam", "replay") or data["feedback"] not in ("reference", "virtual"):
                    raise InputError("invalid source or feedback")
                number(data["hfov_deg"], "horizontal FOV", 10, 120)
                number(data["center_fraction"], "optical center", .25, .75)
                integer(data["sign"], "sign", -1, 1)
                if data["sign"] == 0: raise InputError("sign must be -1 or +1")
                integer(data.get("vertical_sign", -1), "vertical sign", -1, 1)
                if data.get("vertical_sign", -1) == 0: raise InputError("vertical sign must be -1 or +1")
                number(data.get("center_y_fraction", .5), "vertical center", .25, .75)
                self._session += 1
                self._active = True
                self._last_capture_ms = self._last_seq = -1
                capture = now
            elif action in ("frame", "stop"):
                if not self._active or data.get("session") != self._session or type(data.get("session")) is not int:
                    raise InputError("session is inactive or superseded", 409)
                if action == "stop":
                    if set(data) != {"session"}: raise InputError("invalid stop fields")
                    capture = now
                    self._active = False
                else:
                    expected = {"session", "seq", "capture_ms", "age_ms", "width", "height", "point"}
                    if set(data) != expected: raise InputError("invalid frame fields")
                    seq = integer(data["seq"], "sequence")
                    capture_ms = number(data["capture_ms"], "browser capture time", 0, (1 << 53)-1)
                    age_ms = number(data["age_ms"], "acquisition-to-send age", 0, 250)
                    width = integer(data["width"], "width", 2, 640)
                    height = integer(data["height"], "height", 2, 480)
                    point = data["point"]
                    if point is not None:
                        if not isinstance(point, dict) or set(point) != {"x_px", "y_px", "confidence"}:
                            raise InputError("invalid detection")
                        number(point["x_px"], "x", 0, width-1)
                        number(point["y_px"], "y", 0, height-1)
                        number(point["confidence"], "confidence", 0, 1)
                    if seq <= self._last_seq or capture_ms <= self._last_capture_ms:
                        raise InputError("out-of-order frame", 409)
                    capture = now - int(age_ms*1_000_000)
                    self._last_seq, self._last_capture_ms = seq, capture_ms
            elif action in ("scene_point", "scene_clear", "scene_reset"):
                if not self.scene_enabled:
                    raise InputError("scene control is not available for this profile", 404)
                if action == "scene_point":
                    if set(data) != {"azimuth_deg", "elevation_deg"}: raise InputError("invalid point fields")
                    number(data["azimuth_deg"], "azimuth", -180, 180)
                    number(data["elevation_deg"], "elevation", -90, 90)
                elif data:
                    raise InputError("this scene action takes no fields")
                capture = now
            else:
                raise InputError("unknown scenario action", 404)
            # Copy input; the scheduler receives detached events, not request objects.
            detached = {**data, "point": dict(data["point"]) if data.get("point") else None} if action == "frame" else dict(data)
            self._events.append(Observation(self._session, action, now, capture, detached))
            return {"accepted": True, "session": self._session}

    def drain(self):
        with self._lock:
            events = tuple(self._events)
            self._events.clear()
            return events
