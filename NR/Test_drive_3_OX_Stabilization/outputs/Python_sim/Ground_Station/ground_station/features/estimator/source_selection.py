"""Ground Station helpers for explicit Cube estimator source ablations."""

SOURCE_KEYS = ("gyro_enabled", "magnetometer_enabled", "camera_enabled")
SOURCE_CONFIGURABLE_KEYS = {
    "gyro_enabled": "gyro_configurable",
    "magnetometer_enabled": "magnetometer_configurable",
    "camera_enabled": "camera_configurable",
}
DEFAULT_SOURCES = {
    "gyro_enabled": True,
    "magnetometer_enabled": True,
    "camera_enabled": False,
}


class SourceStatusReadback:
    """Bounded retry clock for an asynchronously applied source selection."""

    interval_s = 0.25
    timeout_s = 4.0
    max_attempts = 12

    def __init__(self):
        self.started_at = None
        self.next_at = None
        self.attempts = 0

    @property
    def active(self):
        return self.started_at is not None

    def begin(self, now):
        self.started_at = float(now)
        self.next_at = float(now)
        self.attempts = 0

    def decision(self, now, *, in_flight=False):
        if not self.active:
            return "idle"
        if now - self.started_at >= self.timeout_s:
            return "timeout"
        if self.attempts >= self.max_attempts:
            return "wait" if in_flight else "timeout"
        if not in_flight and now >= self.next_at:
            return "poll"
        return "wait"

    def requested(self, now):
        if self.active:
            self.attempts += 1
            self.next_at = float(now) + self.interval_s

    def rejected_or_missing(self, now):
        if self.active:
            self.next_at = float(now) + self.interval_s

    def reset(self):
        self.started_at = None
        self.next_at = None
        self.attempts = 0


def source_configurable(status, source_key):
    """Whether the Cube reports that this source may be changed by the GS."""
    configurable_key = SOURCE_CONFIGURABLE_KEYS.get(source_key)
    return (isinstance(status, dict) and bool(status.get("applied", False)) and
            configurable_key is not None and status.get(configurable_key) is True)


def source_control_editable(status, source_key, *, supported, active=False, pending=False):
    """Whether a user may change this source in the current device state."""
    return (source_key != "gyro_enabled" and supported and not active and not pending and
            isinstance(status, dict) and status.get("gyro_enabled") is True and
            source_configurable(status, source_key))


def build_source_selection(status, requested):
    """Build a full TMTC selection while preserving fixed device sources.

    Returns None when status is not applied, gyro is not running, the request
    contains malformed values, or the user changed only a locked source.
    """
    if not isinstance(status, dict) or status.get("applied") is not True or status.get("gyro_enabled") is not True:
        return None
    if not isinstance(requested, dict) or any(type(requested.get(key)) is not bool for key in SOURCE_KEYS):
        return None
    payload = {key: bool(status[key]) for key in SOURCE_KEYS}
    payload["gyro_enabled"] = True
    changed = False
    for key in SOURCE_KEYS:
        if key == "gyro_enabled":
            continue
        if source_configurable(status, key):
            payload[key] = requested[key]
            changed = changed or payload[key] != status[key]
    return payload if changed else None


def stabilization_source_error(status, pending=False):
    """Return why stabilization must be inhibited, or None if aiding is usable.

    A Cube must confirm an applied source state. Gyro propagation is mandatory;
    at least one absolute/directional aid (magnetometer or camera) must remain
    enabled to bound heading drift during a hold.
    """
    if pending:
        return "Waiting for Cube to apply the estimator source selection"
    if not isinstance(status, dict) or not status.get("applied", False):
        return "Cube has not confirmed the applied estimator source selection"
    if not status.get("gyro_enabled", False):
        return "Gyroscope propagation is disabled; stabilization is unavailable"
    if not (status.get("magnetometer_enabled", False) or status.get("camera_enabled", False)):
        return "Enable magnetometer or camera aiding before stabilization"
    return None
