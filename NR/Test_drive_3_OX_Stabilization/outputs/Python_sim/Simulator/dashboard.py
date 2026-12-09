"""Read-only loopback diagnostics, separate from the TMTC/SIL interfaces.

Only the simulator scheduler captures state. The HTTP worker serves immutable
bytes; browser reads cannot step/reset a scenario or use the GS connection.
"""
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
import threading
from dataclasses import asdict

from .samples import check_sample
from .scenario_input import InputError

WEB_ROOT = Path(__file__).with_name("web")
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/dashboard.css": ("dashboard.css", "text/css; charset=utf-8"),
    "/dashboard.js": ("dashboard.js", "text/javascript; charset=utf-8"),
    "/point-detector.js": ("point-detector.js", "text/javascript; charset=utf-8"),
    "/webcam.js": ("webcam.js", "text/javascript; charset=utf-8"),
    "/scene.js": ("scene.js", "text/javascript; charset=utf-8"),
}


def capture_state(endpoint, *, uptime_us, address, connected=False, pending_bytes=0):
    scenario = endpoint.scenario
    sample = scenario.snapshot()
    check = check_sample(sample, scenario.time_us, scenario.epoch, endpoint.max_age_us)
    usable = check == "Usable"
    sample_age_ms = None
    if (sample is not None and sample.clock_domain == "Simulation" and
            sample.epoch == scenario.epoch and type(sample.timestamp_us) is int and
            0 <= sample.timestamp_us <= scenario.time_us):
        sample_age_ms = (scenario.time_us - sample.timestamp_us) / 1000
    physical = scenario.profile in ("dynamics", "webcam", "webcam3d")
    three_axis = scenario.profile == "webcam3d"
    dynamics = None
    if physical and not three_axis:
        dynamics = {
            **asdict(scenario.ground_truth()),
            **asdict(scenario.parameters),
            **asdict(scenario.applied_torques()),
            "max_substep_us": scenario.max_substep_us,
            "motor_torque_duration_s": (None if scenario.motor_torque_duration_us is None
                                        else scenario.motor_torque_duration_us / 1_000_000),
            "parameter_provenance": "Hypothetical fixture-v1; not measured hardware",
        }
    if three_axis:
        dynamics = {**asdict(scenario.ground_truth()), **asdict(scenario.parameters),
                    **asdict(scenario.applied_torques()), "max_substep_us": scenario.max_substep_us,
                    "dimensions": 3, "motor_torque_duration_s": None,
                    "parameter_provenance": "Hypothetical full-rank orthogonal three-wheel fixture; not measured kit"}
    return {
        "schema": 1, "running": True, "mode": "STANDBY", "source": "SimulatedGroundTruth" if physical else "Fixture",
        "dynamics": dynamics,
        "tracking": scenario.diagnostics() if scenario.profile in ("webcam", "webcam3d") else None,
        "simulation_s": scenario.time_us / 1_000_000,
        "uptime_s": uptime_us / 1_000_000,
        "scenario": {
            "profile": scenario.profile, "epoch": scenario.epoch, "amplitude_rad": getattr(scenario, "amplitude_rad", None),
            "period_s": getattr(scenario, "period_s", None),
            "dropout_start_s": (None if scenario.dropout_start_us is None else
                                scenario.dropout_start_us / 1_000_000),
            "dropout_duration_s": scenario.dropout_duration_us / 1_000_000,
        },
        "attitude": {
            "check": check, "usable": usable,
            "yaw_rad": sample.yaw_rad if usable else None,
            "body_yaw_rate_rad_s": sample.body_yaw_rate_rad_s if usable else None,
            "sample_age_ms": sample_age_ms,
        },
        "link": {
            "host": address[0], "port": address[1], "connected": bool(connected),
            "next_seq": endpoint.next_seq, "sequence_exhausted": endpoint.exhausted,
            "pending_bytes": pending_bytes,
            "telemetry_period_ms": endpoint.telemetry_period_us / 1000,
        },
    }


class DashboardState:
    def __init__(self):
        self._lock = threading.Lock()
        self._data = b'{"schema":1,"running":false}'

    def publish(self, snapshot):
        data = json.dumps(snapshot, separators=(",", ":"), allow_nan=False).encode("utf-8")
        with self._lock:
            self._data = data

    def read(self):
        with self._lock:
            return self._data


class _LocalHTTPServer(HTTPServer):
    def get_request(self):
        sock, address = super().get_request()
        sock.settimeout(0.5)
        return sock, address


class Dashboard:
    def __init__(self, state, port=8000, *, scenario_input=None):
        self.state = state
        self.port = port
        self.server = None
        self.thread = None
        self.scenario_input = scenario_input

    @property
    def url(self):
        if self.server is None:
            raise RuntimeError("dashboard has not started")
        return f"http://127.0.0.1:{self.server.server_address[1]}/"

    def start(self):
        state = self.state
        inbox = self.scenario_input
        # Load fixed assets once. Requests never resolve arbitrary filesystem paths.
        assets = {
            route: ((WEB_ROOT / filename).read_bytes(), content_type)
            for route, (filename, content_type) in ASSETS.items()
        }

        class Handler(BaseHTTPRequestHandler):
            def reply(self, status, body, content_type):
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("Permissions-Policy", "camera=(self), microphone=()")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header("Content-Security-Policy",
                                 "default-src 'self'; script-src 'self'; style-src 'self'; "
                                 "img-src 'self' data:; connect-src 'self'; "
                                 "base-uri 'none'; form-action 'none'; frame-ancestors 'none'")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path == "/api/state":
                    self.reply(200, state.read(), "application/json")
                elif self.path in assets:
                    body, content_type = assets[self.path]
                    self.reply(200, body, content_type)
                else:
                    self.reply(404, b"Not found", "text/plain")

            def do_POST(self):
                routes = {"/api/scenario/session": "session", "/api/scenario/frame": "frame",
                          "/api/scenario/stop": "stop", "/api/scene/point": "scene_point",
                          "/api/scene/clear": "scene_clear", "/api/scene/reset": "scene_reset"}
                # Drain small rejected bodies before closing: unread bytes can
                # turn a valid error response into TCP RST on Windows. Keep
                # both discarded storage and socket wait bounded.
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    raw = self.rfile.read(min(max(length, 0), 65_536))
                except (ValueError, TimeoutError):
                    self.reply(400, b"Invalid or incomplete request body", "text/plain")
                    return
                if self.path not in routes or inbox is None:
                    self.reply(405, b"Read-only diagnostics", "text/plain")
                    return
                # Exact same-origin JSON only: local scenario ingress, never a GS command.
                origin = f"http://127.0.0.1:{self.server.server_address[1]}"
                if self.headers.get("Origin") != origin or self.headers.get("Host") != origin[7:]:
                    self.reply(403, b"Same-origin local input required", "text/plain")
                    return
                try:
                    if not 0 < length <= 4096:
                        raise InputError("input body must be 1..4096 bytes", 413)
                    if self.headers.get("Content-Type") != "application/json":
                        raise InputError("application/json required", 415)
                    if self.headers.get("Transfer-Encoding") is not None:
                        raise InputError("chunked input is not supported")
                    def bad_constant(value):
                        raise InputError("non-finite JSON input")
                    if len(raw) != length: raise InputError("incomplete input body")
                    data = json.loads(raw, parse_constant=bad_constant)
                    result = inbox.submit(routes[self.path], data)
                except (ValueError, TypeError, OverflowError, RecursionError, TimeoutError) as error:
                    status = error.status if isinstance(error, InputError) else 400
                    self.reply(status, json.dumps({"error": str(error)}).encode(), "application/json")
                    return
                self.reply(202, json.dumps(result).encode(), "application/json")

            def do_PUT(self):
                self.reply(405, b"Read-only diagnostics", "text/plain")

            do_DELETE = do_PUT

            def log_message(self, _format, *_args):
                pass

        self.server = _LocalHTTPServer(("127.0.0.1", self.port), Handler)
        self.thread = threading.Thread(
            target=self.server.serve_forever, kwargs={"poll_interval": 0.05},
            name="simulator-diagnostics", daemon=True,
        )
        self.thread.start()
        return self.url

    def close(self):
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()
            self.thread.join(timeout=2)
            self.server = None
            self.thread = None
