"""Pure Level 0 command dispatch and publication; no sockets or hidden clock."""
from dataclasses import dataclass
import logging

from Shared.python.tmtc_commands import (
    COMMANDS, CommandError, validate_camera_data, validate_capabilities, validate_command,
    validate_command_rejected, validate_control_status,
)
from Shared.python.tmtc_protocol import (
    MAX_WIRE_INTEGER, NDJSONStreamDecoder, create_message, encode_message,
    validate_wire_integer, validate_attitude_3d,
)
from .samples import MAX_INTERNAL_TIME_US, check_sample

RESERVED_RESPONSES = frozenset({"ACK", "SYSTEM_STATUS", "ATTITUDE_DATA", "ATTITUDE_3D_DATA",
                                "CONTROL_STATUS", "CAMERA_DATA", "CAPABILITIES", "COMMAND_REJECTED"})
LOG = logging.getLogger("cube_simulator")


class SequenceExhausted(ValueError):
    pass


@dataclass(frozen=True)
class ReceiveOutcome:
    frames: tuple
    close: bool = False
    reason: str | None = None


class SimulatorEndpoint:
    """Process-wide sender state. Reconnect does not reset sequence or uptime."""
    def __init__(self, scenario, *, telemetry_period_us=100_000, max_age_us=250_000):
        if (type(telemetry_period_us) is not int or
                not 0 < telemetry_period_us <= MAX_INTERNAL_TIME_US):
            raise ValueError("telemetry period must be positive integer microseconds")
        if (type(max_age_us) is not int or
                not 0 <= max_age_us <= MAX_INTERNAL_TIME_US):
            raise ValueError("maximum sample age must be nonnegative integer microseconds")
        self.scenario = scenario
        self.telemetry_period_us = telemetry_period_us
        self.max_age_us = max_age_us
        self.next_seq = 0

    @property
    def exhausted(self):
        return self.next_seq > MAX_WIRE_INTEGER

    def emit(self, messages, t_ms):
        """Reserve/encode a whole response transaction before changing state."""
        validate_wire_integer(t_ms, "t_ms")
        if messages and self.next_seq + len(messages) - 1 > MAX_WIRE_INTEGER:
            self.next_seq = MAX_WIRE_INTEGER + 1
            raise SequenceExhausted("sender sequence exhausted; restart the process")
        frames = tuple(
            encode_message(create_message(self.next_seq + index, msg_id, data, t_ms=t_ms))
            for index, (msg_id, data) in enumerate(messages)
        )
        self.next_seq += len(frames)
        return frames

    def attitude(self, t_ms, *, control=False):
        sample = self.scenario.snapshot()
        messages = []
        if check_sample(sample, self.scenario.time_us, self.scenario.epoch, self.max_age_us) == "Usable":
            messages.append(("ATTITUDE_DATA", {"yaw_rad": sample.yaw_rad,
                                               "yaw_rate_rad_s": sample.body_yaw_rate_rad_s}))
        if hasattr(self.scenario, "attitude_3d"):
            data = self.scenario.attitude_3d()
            if data is not None:
                validate_attitude_3d(data)
                messages.append(("ATTITUDE_3D_DATA", data))
        if control and hasattr(self.scenario, "control_status"):   # opt-in per session (ICD 0.5)
            status, camera = self.scenario.control_status(), self.scenario.camera_data()
            validate_control_status(status)
            validate_camera_data(camera)
            messages += [("CONTROL_STATUS", status), ("CAMERA_DATA", camera)]
        return self.emit(messages, t_ms)

    def new_session(self, uptime_us):
        return CommandSession(self, uptime_us)


class CommandSession:
    def __init__(self, endpoint, uptime_us):
        if type(uptime_us) is not int or uptime_us < 0:
            raise ValueError("uptime must be nonnegative integer microseconds")
        self.endpoint = endpoint
        self.decoder = NDJSONStreamDecoder()
        self.closed = endpoint.exhausted
        self.next_publication_us = uptime_us + endpoint.telemetry_period_us
        self.control_telemetry = False   # ICD 0.5 opt-in, reset by every new session
        self.capabilities = None         # payload of the CAPABILITIES reply being sent

    def _execute(self, msg_id, data):
        """ICD 0.5 command -> ``(accepted, reason, detail)``; accepted only if validated AND applied."""
        try:
            clean = validate_command(msg_id, data)
            scenario = self.endpoint.scenario
            if msg_id == "SET_CONTROL_TELEMETRY":
                if not hasattr(scenario, "control_status"):
                    return False, "UNSUPPORTED", "this profile has no control interface"
                self.control_telemetry = clean["enabled"]
                return True, None, None
            if msg_id == "GET_CAPABILITIES":
                if not hasattr(scenario, "capabilities"):
                    return False, "UNSUPPORTED", "this profile does not report capabilities"
                self.capabilities = scenario.capabilities()
                validate_capabilities(self.capabilities)
                return True, None, None
            apply = getattr(scenario, "apply_command", None)
            if apply is None:
                return False, "UNSUPPORTED", "this profile has no control interface"
            return (True, None, None) if apply(msg_id, clean) else (False, "UNSUPPORTED", f"{msg_id} not executed")
        except ValueError as error:
            LOG.warning("Rejected %s: %s", msg_id, error)
            return False, getattr(error, "reason", "BAD_PAYLOAD"), (str(error) or "rejected")[:80]

    def receive(self, chunk, *, t_ms, uptime_us):
        if self.closed:
            return ReceiveOutcome((), True, "session is already closed")
        decoded = self.decoder.feed_result(chunk)
        frames = []
        for message in decoded.messages:
            msg_id = message["msg_id"]
            if msg_id in RESERVED_RESPONSES:
                self.closed = True
                return ReceiveOutcome(tuple(frames), True, "reserved message in command direction")
            reject = None
            if msg_id == "GET_STATUS":
                accepted = message["data"] == {}
            elif msg_id in COMMANDS:
                accepted, reason, detail = self._execute(msg_id, message["data"])
                if not accepted:
                    reject = {"ref_seq": message["seq"], "reason": reason, "detail": detail or "rejected"}
            else:
                accepted = False
            messages = [("ACK", {"ref_seq": message["seq"], "accepted": accepted})]
            if reject is not None:
                validate_command_rejected(reject)
                messages.append(("COMMAND_REJECTED", reject))
            if accepted and msg_id == "GET_CAPABILITIES":
                messages.append(("CAPABILITIES", self.capabilities))
            if accepted and msg_id == "GET_STATUS":      # only GET_STATUS answers with SYSTEM_STATUS
                validate_wire_integer(uptime_us // 1000, "uptime_ms")
                messages.append(("SYSTEM_STATUS", {
                    "mode": "STANDBY", "uptime_ms": uptime_us // 1000,
                }))
            try:
                frames.extend(self.endpoint.emit(messages, t_ms))
            except SequenceExhausted as error:
                self.closed = True
                return ReceiveOutcome(tuple(frames), True, str(error))
        if decoded.error:
            self.closed = True
            return ReceiveOutcome(tuple(frames), True, decoded.error)
        if self.endpoint.exhausted:
            self.closed = True
            return ReceiveOutcome(tuple(frames), True, "sender sequence exhausted")
        return ReceiveOutcome(tuple(frames))

    def publish_due(self, *, t_ms, uptime_us):
        if self.closed or uptime_us < self.next_publication_us:
            return ()
        period = self.endpoint.telemetry_period_us
        self.next_publication_us += ((uptime_us - self.next_publication_us) // period + 1) * period
        # Missed wall-clock opportunities do not cause an unbounded catch-up burst.
        return self.endpoint.attitude(t_ms, control=self.control_telemetry)
