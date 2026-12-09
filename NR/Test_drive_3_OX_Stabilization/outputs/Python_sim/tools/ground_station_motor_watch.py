"""Launch the read-only USB Ground Station and log its received motor telemetry."""

import json
from datetime import datetime, timezone
from pathlib import Path
import sys
import time

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from Ground_Station.ground_station.ui.main_window import GroundStation, main

CAPTURE_RX = {
    "ACK",
    "BATTERY_DATA",
    "CAPABILITIES",
    "COMMAND_REJECTED",
    "MOTOR_CHECK_STATUS",
    "MOTOR_DIAGNOSTICS",
    "MOTOR_PULSE_STATUS",
    "MOTOR_SPEEDS",
    "MOTEUS_CONFIG_DATA",
}
CAPTURE_TX = {
    "GET_MOTEUS_CONFIG",
    "MOTOR_CHECK_ABORT",
    "MOTOR_CHECK_START",
    "MOTOR_PULSE_ABORT",
    "MOTOR_PULSE_START",
    "SET_WHEEL_RPM",
    "STOP_WHEELS",
}


def parse_options(args):
    args = list(args)
    read_config = "--read-config" in args
    read_config_missing = "--read-config-missing" in args
    writable = "--writable" in args
    for option in ("--read-config", "--read-config-missing", "--writable"):
        while option in args:
            args.remove(option)
    if read_config and read_config_missing:
        raise ValueError("choose only one read-only config query mode")
    if writable and (read_config or read_config_missing):
        raise ValueError("controller config queries are disabled in writable test sessions")
    log_path = Path(args[0]) if args else Path("chat_outputs/ground_station_motor_watch.jsonl")
    if len(args) > 1:
        raise ValueError("provide at most one JSONL output path")
    return log_path, read_config, read_config_missing, writable


def run():
    try:
        log_path, read_config, read_config_missing, writable = parse_options(sys.argv[1:])
    except ValueError as error:
        raise SystemExit(str(error)) from error
    log_path = log_path if log_path.is_absolute() else PROJECT_ROOT / log_path
    log_path.parent.mkdir(parents=True, exist_ok=True)
    output = log_path.open("a", encoding="utf-8", buffering=1)
    output.write(json.dumps({
        "record_type": "SESSION",
        "wall_time_utc": datetime.now(timezone.utc).isoformat(),
        "read_only": not writable,
        "transport": "serial",
        "serial_port": "/dev/ttyACM0",
    }, separators=(",", ":")) + "\n")
    original_rx = GroundStation._handle_rx
    original_command = GroundStation.command
    config_query_started = False

    def command(self, msg_id, data, quiet=False, timed_motor_run=False):
        before_s = time.monotonic()
        seq = original_command(self, msg_id, data, quiet=quiet,
                               timed_motor_run=timed_motor_run)
        if msg_id in CAPTURE_TX:
            record = {
                "record_type": "TX",
                "wall_time_utc": datetime.now(timezone.utc).isoformat(),
                "host_monotonic_before_s": before_s,
                "host_monotonic_after_s": time.monotonic(),
                "msg_id": msg_id,
                "seq": seq,
                "sent": seq is not None,
                "data": data,
            }
            output.write(json.dumps(record, separators=(",", ":")) + "\n")
        return seq

    def handle_rx(self, message, received_monotonic_s):
        if message.get("msg_id") in CAPTURE_RX:
            record = {
                "record_type": "RX",
                "wall_time_utc": datetime.now(timezone.utc).isoformat(),
                "host_monotonic_s": time.monotonic(),
                "rx_monotonic_s": received_monotonic_s,
                "seq": message.get("seq"),
                "msg_id": message.get("msg_id"),
                "data": message.get("data", {}),
            }
            output.write(json.dumps(record, separators=(",", ":")) + "\n")
        result = original_rx(self, message, received_monotonic_s)
        nonlocal config_query_started
        if ((read_config or read_config_missing) and not config_query_started and
                message.get("msg_id") == "CAPABILITIES"):
            config_query_started = True
            if read_config_missing:
                requests = [
                    (3, "servo.max_velocity"),
                    (3, "servo.timeout_max_torque_Nm"),
                ]
            else:
                parameters = (
                    "servo.max_velocity",
                    "servo.max_velocity_derate",
                    "servo.default_velocity_limit",
                    "servo.default_accel_limit",
                    "servo.max_current_A",
                    "servo.default_timeout_s",
                    "servo.timeout_mode",
                    "servo.timeout_max_torque_Nm",
                )
                requests = [(wheel, parameter)
                            for wheel in (1, 2, 3) for parameter in parameters]

            def send_config_query(index=0):
                if index >= len(requests):
                    return
                wheel, parameter = requests[index]
                seq = self.command("GET_MOTEUS_CONFIG", {
                    "wheel_index": wheel,
                    "parameter": parameter,
                }, quiet=True)
                if seq is None:
                    output.write(json.dumps({
                        "record_type": "LOCAL",
                        "msg_id": "GET_MOTEUS_CONFIG",
                        "wheel_index": wheel,
                        "parameter": parameter,
                        "sent": False,
                    }, separators=(",", ":")) + "\n")
                self.after(800, send_config_query, index + 1)

            self.after(500, send_config_query)
        return result

    GroundStation.command = command
    GroundStation._handle_rx = handle_rx
    try:
        arguments = ["--transport", "serial", "--serial-port", "/dev/ttyACM0",
                     "--auto-connect"]
        if not writable:
            arguments.append("--read-only")
        main(arguments)
    finally:
        output.close()


if __name__ == "__main__":
    run()
