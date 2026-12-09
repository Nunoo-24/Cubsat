"""Host state for a Cube-owned three-wheel check; never times physical pulses."""

ACTIVE = frozenset({"STARTING", "RUNNING", "STOPPING", "ABORTING"})
STARTABLE = frozenset({"IDLE", "COMPLETE", "ABORTED"})


class MotorCheckController:
    def __init__(self, send_command):
        self.send_command = send_command
        self.state = "IDLE"
        self.last_completed_power_percent = None
        self.requested_power_percent = None

    def start(self, power_percent):
        if self.state not in STARTABLE:
            return False
        seq = self.send_command("MOTOR_CHECK_START", {"power_percent": power_percent})
        if seq is None:
            return False
        self.requested_power_percent = power_percent
        self.state = "STARTING"
        return True

    def abort(self):
        if self.state not in ACTIVE:
            return False
        seq = self.send_command("MOTOR_CHECK_ABORT", {})
        if seq is None:
            return False
        self.state = "ABORTING"
        return True

    def device_status(self, state, power_percent, detail):
        if state == "RUNNING":
            if self.state != "ABORTING":
                self.state = "STOPPING" if "stop feedback" in detail.lower() else "RUNNING"
        elif state in ("IDLE", "COMPLETE", "ABORTED", "FAULT"):
            self.state = state
            if state == "COMPLETE" and power_percent > 0:
                self.last_completed_power_percent = power_percent

    def set_connection(self, connected):
        self.state = "IDLE" if connected else "DISCONNECTED"
        if not connected:
            self.requested_power_percent = None
            self.last_completed_power_percent = None

    def command_rejected(self, kind):
        if kind == "MOTOR_CHECK_START":
            self.state = "IDLE"
            self.requested_power_percent = None
        elif kind == "MOTOR_CHECK_ABORT" and self.state == "ABORTING":
            # The Cube did not accept the stop request; keep retry available.
            self.state = "RUNNING"

    @property
    def can_start(self):
        return self.state in STARTABLE

    @property
    def can_abort(self):
        return self.state in ACTIVE
