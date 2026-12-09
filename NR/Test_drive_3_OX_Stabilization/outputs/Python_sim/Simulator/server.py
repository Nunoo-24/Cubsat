"""Single-threaded, bounded TCP server for the Cube Simulator Level 0."""
import argparse
from dataclasses import dataclass, field
import logging
import math
import selectors
import socket
import time
import webbrowser

from .endpoint import SimulatorEndpoint, SequenceExhausted
from .fixtures import FixtureScenario
from .physical import DynamicsScenario
from .tracking import DemoController, TrackingScenario
from .pointing3d import ThreeAxisTrackingScenario
from .dynamics.three_axis import InitialState3D, quaternion_from_euler
from .scenario_input import ScenarioInbox
from .dynamics import AppliedTorques, InitialState, Parameters
from .dashboard import Dashboard, DashboardState, capture_state

LOG = logging.getLogger("cube_simulator")
READ_CHUNK_BYTES = 4096
MAX_PENDING_OUTPUT_BYTES = 65_536
READ_PAUSE_BYTES = 32_768
FIXTURE_PERIOD_US = 10_000
PHYSICS_PERIOD_US = 1000
MAX_PHYSICS_ADVANCE_US = 50_000


@dataclass
class _Connection:
    sock: socket.socket
    session: object
    pending: bytearray = field(default_factory=bytearray)
    close_after_write: bool = False
    close_deadline_ns: int = 0


def _enable_keepalive(sock):
    """Probe an idle GS link (after 5 s, then every 2 s, 3 misses) so a vanished Wi-Fi peer ends the session in about 11 s."""
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        for name, value in (("TCP_KEEPIDLE", 5), ("TCP_KEEPALIVE", 5), ("TCP_KEEPINTVL", 2), ("TCP_KEEPCNT", 3)):
            option = getattr(socket, name, None)
            if option is not None:
                sock.setsockopt(socket.IPPROTO_TCP, option, value)
        if hasattr(socket, "SIO_KEEPALIVE_VALS"):        # Windows: (on, idle ms, interval ms)
            sock.ioctl(socket.SIO_KEEPALIVE_VALS, (1, 5000, 2000))
    except OSError as error:
        LOG.warning("TCP keepalive not fully available: %s", error)


class SimulatorServer:
    def __init__(self, endpoint, host="127.0.0.1", port=5000, *,
                 clock_ns=time.monotonic_ns, diagnostics=None, scenario_input=None):
        self.endpoint = endpoint
        self.host, self.port = host, port
        self.clock_ns = clock_ns
        self.selector = selectors.DefaultSelector()
        self.listener = None
        self.connection = None
        self.started_ns = None
        self.diagnostics = diagnostics
        self.scenario_input = scenario_input
        self._next_diagnostics_us = 0
        self._scenario_key = (id(endpoint.scenario), endpoint.scenario.epoch)
        self._scenario_origin_us = 0
        self.simulation_lag_us = 0

    @property
    def address(self):
        if self.listener is None:
            raise RuntimeError("server has not started")
        return self.listener.getsockname()

    def start(self):
        if self.listener is not None:
            return self.address
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            listener.bind((self.host, self.port))
            listener.listen(4)
            listener.setblocking(False)
            self.selector.register(listener, selectors.EVENT_READ, None)
        except BaseException:
            listener.close()
            raise
        self.listener = listener
        self.started_ns = self.clock_ns()
        return self.address

    def _times(self):
        now_ns = self.clock_ns()
        return now_ns, now_ns // 1_000_000, (now_ns - self.started_ns) // 1000

    def advance_scenario(self, uptime_us):
        """Bound per-loop work, retain every physical interval after host delays.

        Reset/replacement starts a new wall-time association; process uptime and
        wire sequence remain independent. No clock read belongs to the plant.
        """
        scenario = self.endpoint.scenario
        key = (id(scenario), scenario.epoch)
        if key != self._scenario_key:
            self._scenario_key = key
            self._scenario_origin_us = uptime_us - scenario.time_us
        elapsed = max(0, uptime_us-self._scenario_origin_us)
        physical = scenario.profile in ("dynamics", "webcam", "webcam3d")
        if self.scenario_input is not None and scenario.profile in ("webcam", "webcam3d"):
            scenario.enqueue(self.scenario_input.drain(), process_origin_ns=self.started_ns,
                             scenario_origin_us=self._scenario_origin_us)
        period = PHYSICS_PERIOD_US if physical else FIXTURE_PERIOD_US
        target = elapsed // period * period
        delta = max(0, target-scenario.time_us)
        if delta:
            scenario.step(min(delta, MAX_PHYSICS_ADVANCE_US) if physical else delta)
        self.simulation_lag_us = max(0, elapsed-scenario.time_us)

    def _publish_diagnostics(self, uptime_us):
        if self.diagnostics is None or uptime_us < self._next_diagnostics_us:
            return
        self._next_diagnostics_us = uptime_us + 100_000
        conn = self.connection
        snapshot = capture_state(
            self.endpoint, uptime_us=uptime_us, address=self.address,
            connected=conn is not None and not conn.close_after_write,
            pending_bytes=len(conn.pending) if conn is not None else 0,
        )
        snapshot["simulation_lag_s"] = self.simulation_lag_us / 1_000_000
        self.diagnostics.publish(snapshot)

    def _disconnect(self):
        conn = self.connection
        if conn is not None:
            try:
                self.selector.unregister(conn.sock)
            except KeyError:
                pass
            conn.sock.close()
            self.connection = None
            link_lost = getattr(self.endpoint.scenario, "link_lost", None)
            if link_lost is not None:       # a dropped Wi-Fi link must not leave the cube spinning
                link_lost()

    def _begin_close(self, reason):
        conn = self.connection
        if conn is not None and not conn.close_after_write:
            LOG.warning("Closing GS session: %s", reason)
            conn.session.closed = True
            conn.close_after_write = True
            conn.close_deadline_ns = self.clock_ns() + 2_000_000_000

    def _events(self):
        conn = self.connection
        if conn is None:
            return
        events = 0
        if not conn.close_after_write and len(conn.pending) < READ_PAUSE_BYTES:
            events |= selectors.EVENT_READ
        if conn.pending:
            events |= selectors.EVENT_WRITE
        if events:
            self.selector.modify(conn.sock, events, conn)
        else:
            self._disconnect()

    def _queue(self, frames):
        conn = self.connection
        if conn is None:
            return
        if len(conn.pending) + sum(map(len, frames)) > MAX_PENDING_OUTPUT_BYTES:
            self._begin_close("bounded output capacity exceeded")
            return
        for frame in frames:
            conn.pending.extend(frame)

    def _accept(self, uptime_us):
        try:
            sock, address = self.listener.accept()
        except BlockingIOError:
            # A readiness event can become stale before accept runs; keep the
            # nonblocking server loop alive and try again on the next event.
            return
        if self.connection is not None or self.endpoint.exhausted:
            LOG.info("Refusing additional GS connection from %s", address)
            sock.close()
            return
        sock.setblocking(False)
        _enable_keepalive(sock)
        conn = _Connection(sock, self.endpoint.new_session(uptime_us))
        self.connection = conn
        self.selector.register(sock, selectors.EVENT_READ, conn)
        LOG.info("GS connected: %s; source=%s profile=%s", address,
                 self.endpoint.scenario.snapshot().source, self.endpoint.scenario.profile)

    def _read(self, t_ms, uptime_us):
        conn = self.connection
        try:
            chunk = conn.sock.recv(READ_CHUNK_BYTES)
        except BlockingIOError:
            return
        if not chunk:
            reason = ("EOF in an incomplete NDJSON frame"
                      if conn.session.decoder.pending_bytes else "GS disconnected")
            self._begin_close(reason)
            return
        outcome = conn.session.receive(chunk, t_ms=t_ms, uptime_us=uptime_us)
        self._queue(outcome.frames)
        if outcome.close:
            self._begin_close(outcome.reason)

    def _write(self):
        conn = self.connection
        try:
            sent = conn.sock.send(conn.pending)
        except BlockingIOError:
            return
        if sent == 0:
            self._disconnect()
        else:
            del conn.pending[:sent]

    def serve(self, stop_event=None):
        """Run one scheduler; a test harness may supply a shutdown event."""
        try:
            self.start()
            LOG.info("Cube Simulator TCP/NDJSON listening at %s:%s; mode=STANDBY",
                     *self.address)
            if self.endpoint.scenario.profile in ("webcam", "webcam3d"):
                LOG.info("Webcam scenario; Python demo controller, ideal plant feedback, "
                         "hypothetical limits; no Cube_Firmware/S1/SIL or hardware claim")
            elif self.endpoint.scenario.profile == "dynamics":
                LOG.info("Ideal physical ground-truth demo; hypothetical inertias; "
                         "no estimator, controller, calibration or hardware")
            else:
                LOG.info("Fictitious data only; no physical plant, control, or hardware")
            while stop_event is None or not stop_event.is_set():
                now_ns, t_ms, uptime_us = self._times()
                self.advance_scenario(uptime_us)
                conn = self.connection
                if conn is not None:
                    if conn.close_after_write and now_ns >= conn.close_deadline_ns:
                        self._disconnect()
                    elif not conn.close_after_write and len(conn.pending) < READ_PAUSE_BYTES:
                        try:
                            self._queue(conn.session.publish_due(t_ms=t_ms, uptime_us=uptime_us))
                        except SequenceExhausted as error:
                            self._begin_close(str(error))
                        if self.endpoint.exhausted:
                            self._begin_close("sender sequence exhausted; restart the process")
                    self._events()
                if self.endpoint.exhausted and self.connection is None:
                    LOG.error("Sender sequence exhausted; explicit process restart required")
                    break
                self._publish_diagnostics(uptime_us)
                for key, mask in self.selector.select(timeout=0.01):
                    now_ns, t_ms, uptime_us = self._times()
                    try:
                        if key.data is None:
                            self._accept(uptime_us)
                            continue
                        # A previous event may have closed this descriptor.
                        if self.connection is not key.data:
                            continue
                        if mask & selectors.EVENT_READ:
                            self._read(t_ms, uptime_us)
                        if (mask & selectors.EVENT_WRITE and
                                self.connection is key.data and key.data.pending):
                            self._write()
                        self._events()
                    except (ConnectionError, OSError) as error:
                        LOG.warning("GS socket failure: %s", error)
                        self._disconnect()
        finally:
            self.close()

    def close(self):
        self._disconnect()
        if self.listener is not None:
            self.selector.unregister(self.listener)
            self.listener.close()
            self.listener = None
        self.selector.close()


def parse_scene_point(text):
    """``AZ,EL`` in degrees (azimuth -180..180, elevation -90..90) -> (az, el). Raises ValueError."""
    parts = text.split(",")
    if len(parts) != 2:
        raise ValueError("expected AZ,EL")
    az, el = float(parts[0]), float(parts[1])
    if not (math.isfinite(az) and math.isfinite(el) and abs(az) <= 180 and abs(el) <= 90):
        raise ValueError("azimuth must be in [-180, 180] and elevation in [-90, 90]")
    return az, el


def main(argv=None):
    parser = argparse.ArgumentParser(description="Cube ADCS Level 0 TCP simulator (ICD 0.2)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--profile", choices=("sine", "static", "unavailable", "dynamics", "webcam", "webcam3d"), default="sine")
    parser.add_argument("--yaw-deg", type=float, default=0.0)
    parser.add_argument("--pitch-deg", type=float, default=0.0, help="initial pitch for webcam3d only")
    parser.add_argument("--roll-deg", type=float, default=0.0, help="initial roll for webcam3d only")
    parser.add_argument("--amplitude-deg", type=float, default=20.0)
    parser.add_argument("--period-s", type=float, default=8.0)
    parser.add_argument("--dropout-start-s", type=float)
    parser.add_argument("--dropout-duration-s", type=float, default=0.0)
    parser.add_argument("--telemetry-period-ms", type=int, default=100)
    parser.add_argument("--sample-max-age-ms", type=int, default=250)
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING"), default="INFO")
    parser.add_argument("--gui", action="store_true", help="show local simulator diagnostics")
    parser.add_argument("--gui-port", type=int, default=8000)
    parser.add_argument("--no-browser", action="store_true", help="print the GUI URL without opening a browser")
    parser.add_argument("--scene-point", type=parse_scene_point, metavar="AZ,EL",
                        help="webcam3d only: place the simulated dark point at start (simulator scene, not TMTC)")
    physics = parser.add_argument_group("ideal dynamics demo (hypothetical parameters)")
    physics.add_argument("--body-inertia-kg-m2", type=float, default=0.02)
    physics.add_argument("--wheel-inertia-kg-m2", type=float, default=0.001)
    physics.add_argument("--body-rate-rad-s", type=float, default=0.0)
    physics.add_argument("--wheel-speed-relative-rad-s", type=float, default=0.0)
    physics.add_argument("--motor-torque-nm", type=float, default=0.002,
                         help="applied torque ON THE WHEEL; positive reacts negative on body")
    physics.add_argument("--external-body-torque-nm", type=float, default=0.0)
    physics.add_argument("--motor-torque-duration-s", type=float,
                         help="optional motor pulse duration; external torque continues")
    physics.add_argument("--plant-substep-us", type=int, default=1000)
    physics.add_argument("--run-id", default="hypothetical-dynamics-demo")
    tracking = parser.add_argument_group("simulator-only tracking controller (hypothetical)")
    tracking.add_argument("--tracking-kp", type=float, default=.08)
    tracking.add_argument("--tracking-kd", type=float, default=.06)
    tracking.add_argument("--tracking-ki", type=float, default=0., help="integral gain (0 = PD); webcam3d only is tuned live by the GS")
    tracking.add_argument("--tracking-max-torque-nm", type=float, default=.01)
    tracking.add_argument("--tracking-reference-rate-deg-s", type=float, default=30.)
    tracking.add_argument("--tracking-wheel-limit-rad-s", type=float, default=40.)
    args = parser.parse_args(argv)
    if not 0 <= args.port <= 65535:
        parser.error("port must be in [0, 65535]")
    if not 0 <= args.gui_port <= 65535:
        parser.error("GUI port must be in [0, 65535]")
    try:
        if args.profile != "webcam3d" and args.scene_point is not None:
            raise ValueError("--scene-point requires the webcam3d profile")
        if args.profile != "webcam3d" and (args.roll_deg != 0 or args.pitch_deg != 0):
            raise ValueError("initial roll/pitch requires the full physical webcam3d profile")
        for value in (args.dropout_start_s, args.dropout_duration_s,
                      args.motor_torque_duration_s):
            if value is not None and (not math.isfinite(value) or value < 0):
                raise ValueError("dropout/pulse times must be finite and nonnegative")
        dropout = dict(
            dropout_start_us=(None if args.dropout_start_s is None else
                              int(args.dropout_start_s * 1_000_000)),
            dropout_duration_us=int(args.dropout_duration_s * 1_000_000))
        if args.profile in ("webcam", "webcam3d"):
            if args.external_body_torque_nm != 0 or args.motor_torque_duration_s is not None:
                raise ValueError("webcam demo owns motor torque and assumes zero external torque")
            if not 0 < args.plant_substep_us <= 1000:
                raise ValueError("tracking plant substep must be in [1, 1000] us")
            if args.dropout_start_s is not None or args.dropout_duration_s != 0:
                raise ValueError("tracking loss is scenario input, not the legacy attitude dropout flag")
            if args.profile == "webcam3d" and (args.body_inertia_kg_m2 != .02 or args.wheel_inertia_kg_m2 != .001):
                raise ValueError("scalar inertia flags are for Yaw profiles; webcam3d uses Parameters3D")
            if args.motor_torque_nm != .002:
                raise ValueError("tracking controller owns torque; use --tracking-max-torque-nm")
            control = DemoController(args.tracking_kp, args.tracking_kd,
                    args.tracking_max_torque_nm, math.radians(args.tracking_reference_rate_deg_s),
                    args.tracking_wheel_limit_rad_s, args.tracking_ki)
            if args.profile == "webcam3d":
                scenario = ThreeAxisTrackingScenario(initial_state=InitialState3D(
                    quaternion_from_euler(math.radians(args.roll_deg), math.radians(args.pitch_deg), math.radians(args.yaw_deg)),
                    (0., 0., args.body_rate_rad_s), (0., 0., args.wheel_speed_relative_rad_s)),
                    controller=control, run_id=args.run_id, max_substep_us=args.plant_substep_us)
            else:
                scenario = TrackingScenario(
                    Parameters(args.body_inertia_kg_m2, args.wheel_inertia_kg_m2),
                    InitialState(math.radians(args.yaw_deg), args.body_rate_rad_s,
                                 args.wheel_speed_relative_rad_s),
                    controller=control, run_id=args.run_id, max_substep_us=args.plant_substep_us)
        elif args.profile == "dynamics":
            scenario = DynamicsScenario(
                Parameters(args.body_inertia_kg_m2, args.wheel_inertia_kg_m2),
                InitialState(math.radians(args.yaw_deg), args.body_rate_rad_s,
                             args.wheel_speed_relative_rad_s),
                AppliedTorques(args.motor_torque_nm, args.external_body_torque_nm),
                run_id=args.run_id, max_substep_us=args.plant_substep_us,
                motor_torque_duration_us=(None if args.motor_torque_duration_s is None
                    else int(args.motor_torque_duration_s * 1_000_000)), **dropout)
        else:
            scenario = FixtureScenario(
                args.profile, yaw_rad=math.radians(args.yaw_deg),
                amplitude_rad=math.radians(args.amplitude_deg), period_s=args.period_s,
                **dropout)
        if args.scene_point is not None:
            scenario.scene_place_point(*args.scene_point)
        endpoint = SimulatorEndpoint(
            scenario, telemetry_period_us=args.telemetry_period_ms * 1000,
            max_age_us=args.sample_max_age_ms * 1000,
        )
    except (ValueError, OverflowError) as error:
        parser.error(str(error))
    logging.basicConfig(level=getattr(logging, args.log_level),
                        format="%(levelname)s %(message)s")
    diagnostics = DashboardState() if args.gui else None
    inbox = ScenarioInbox(scene_enabled=args.profile == "webcam3d") if args.profile in ("webcam", "webcam3d") else None
    server = SimulatorServer(endpoint, args.host, args.port, diagnostics=diagnostics, scenario_input=inbox)
    dashboard = None
    try:
        if args.gui:
            server.start()
            dashboard = Dashboard(diagnostics, args.gui_port, scenario_input=inbox)
            url = dashboard.start()
            LOG.info("Simulator graphical view: %s (local diagnostics; scenario input only for webcam)", url)
            if not args.no_browser:
                try:
                    webbrowser.open(url)
                except webbrowser.Error as error:
                    LOG.warning("Open the graphical view manually: %s (%s)", url, error)
        server.serve()
    except KeyboardInterrupt:
        LOG.info("Simulator stopped")
    except (ValueError, OverflowError) as error:
        parser.exit(1, f"Simulation stopped after invalid/non-finite dynamics: {error}\n")
    except OSError as error:
        parser.exit(1, f"Cannot run simulator on {args.host}:{args.port}: {error}\n")
    finally:
        if dashboard is not None:
            dashboard.close()
        server.close()


if __name__ == "__main__":
    main()
