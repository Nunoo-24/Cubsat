"""Three-wheel demo integration: full physical pose, local two-angle target.

The single point never observes roll. A world-up zero-roll reference and ideal
state feedback provide that degree of freedom explicitly. No S1/native claim.
"""
from dataclasses import asdict, dataclass, replace
import math

from .dynamics.three_axis import (
    AppliedTorques3D, InitialState3D, Parameters3D, ThreeWheelPlant,
    euler_from_quaternion, inverse_rotate_vector, motor_torques_for_body,
    quaternion_from_euler, rotate_vector,
)
from .samples import SimulationSample
from .tracking import DemoController, TrackingScenario
from .vision import detect_point, wrap
from Shared.python.tmtc_commands import COMMANDS, MOTOR_CHECK_COMMANDS, MOTION_COMMANDS, CommandError, validate_command

INTEGRAL_ENABLE_RAD = .5          # integrate only close to the reference (anti-windup)
INTEGRAL_AUTHORITY = .5           # integral term alone may use at most half the torque limit
LOST_RESUME_SEARCH_US = 1_500_000  # point unseen this long while locked -> resume searching
APPROACH_TOLERANCE_RAD = math.radians(4.)
ZERO3 = (0., 0., 0.)
SCENE_EVENTS = ("scene_point", "scene_clear", "scene_reset")
COMPLETE_TOLERANCE_RAD = math.radians(2.)   # TURN_BY / RETURN_TO_ZERO complete inside this attitude error ...
COMPLETE_RATE_RAD_S = .02                   # ... and below this body rate
AXIS_VECTORS = {"YAW": (0., 0., 1.), "PITCH": (0., 1., 0.), "ROLL": (1., 0., 0.)}   # body axes
IDENTITY = (1., 0., 0., 0.)
SPIN_MAX_LEAD_RAD = 2.      # the spin reference never runs further ahead of the body (wheels may be too slow)


def normalize(vector):
    length = math.sqrt(sum(v*v for v in vector))
    if not math.isfinite(length) or length < 1e-12:
        raise ValueError("direction cannot be zero or non-finite")
    return tuple(v/length for v in vector)


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def angular_distance(a, b):
    return math.acos(max(-1., min(1., dot(normalize(a), normalize(b)))))


def ray_from_pixel(x, y, width, height, config):
    focal = width/(2*math.tan(math.radians(config["hfov_deg"])/2))
    return normalize((1., config["sign"]*(x-config["center_fraction"]*(width-1))/focal,
                      config.get("vertical_sign", -1)*(y-config.get("center_y_fraction", .5)*(height-1))/focal))


def point_attitude(direction):
    x, y, z = normalize(direction)
    # Rz(yaw)*Ry(pitch)*Rx(0). At the poles yaw is underdetermined; atan2
    # chooses a deterministic world-axis convention, not camera-observed roll.
    return quaternion_from_euler(0., -math.atan2(z, math.hypot(x, y)), math.atan2(y, x))


def quaternion_multiply(a, b):
    """Hamilton product a*b, scalar first."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw*bw-ax*bx-ay*by-az*bz, aw*bx+ax*bw+ay*bz-az*by,
            aw*by-ax*bz+ay*bw+az*bx, aw*bz+ax*by-ay*bx+az*bw)


def rotate_about_body_axis(q, axis, angle_rad):
    """Attitude after turning ``angle_rad`` (right-hand rule) about a body axis of ``q`` (YAW=Z, PITCH=Y, ROLL=X)."""
    x, y, z = AXIS_VECTORS[axis]
    s = math.sin(angle_rad/2)
    return normalize(quaternion_multiply(q, (math.cos(angle_rad/2), x*s, y*s, z*s)))


def attitude_angle(a, b):
    return 2*math.acos(min(1., abs(dot(a, b))))


def attitude_error_body(current, desired):
    # Hamilton conjugate(current) * desired, shortest hemisphere.
    w, x, y, z = current
    a, b, c, d = desired
    error = (w*a+x*b+y*c+z*d, w*b-x*a-y*d+z*c,
             w*c+x*d-y*a-z*b, w*d-x*c+y*b-z*a)
    if error[0] < 0: error = tuple(-v for v in error)
    length = math.sqrt(sum(v*v for v in error[1:]))
    if length < 1e-12: return (0., 0., 0.)
    angle = 2*math.atan2(length, error[0])
    return tuple(angle*v/length for v in error[1:])


def limit_attitude(current, desired, max_angle):
    cosine = dot(current, desired)
    if cosine < 0: desired, cosine = tuple(-v for v in desired), -cosine
    half_angle = math.acos(max(-1., min(1., cosine)))
    if 2*half_angle <= max_angle or half_angle < 1e-10: return desired
    fraction = max_angle/(2*half_angle)
    a, b = math.sin((1-fraction)*half_angle)/math.sin(half_angle), math.sin(fraction*half_angle)/math.sin(half_angle)
    return normalize(tuple(a*x+b*y for x, y in zip(current, desired)))


def render_virtual_point(target_world, q_body_to_world, width=160, height=120, hfov_deg=100.):
    body = inverse_rotate_vector(q_body_to_world, target_world)
    pixels = bytearray([255])*(width*height)
    if body[0] > 1e-9:
        focal = width/(2*math.tan(math.radians(hfov_deg)/2))
        x, y = (width-1)/2-focal*body[1]/body[0], (height-1)/2-focal*body[2]/body[0]
        if 4 <= x < width-4 and 4 <= y < height-4:
            for row in range(int(y)-4, int(y)+5):
                for col in range(int(x)-4, int(x)+5):
                    if (col-x)**2+(row-y)**2 <= 3.5**2: pixels[row*width+col] = 0
    return pixels


def direction_from_angles(azimuth_deg, elevation_deg):
    """World unit vector: azimuth 0 = +X, +90 = +Y; elevation positive up (+Z)."""
    a, e = math.radians(azimuth_deg), math.radians(elevation_deg)
    return (math.cos(e)*math.cos(a), math.cos(e)*math.sin(a), math.sin(e))


@dataclass(frozen=True)
class SearchState:
    """Immutable (the scenario step commits atomically via shallow copies)."""
    pattern: str
    rate_rad_s: float
    elevation_rad: float
    leg: str                 # "YAW": camera circles the vertical axis; "PITCH": circles a horizontal axis
    azimuth0_rad: float
    phase_rad: float = 0.
    approaching: bool = True


def _leg_pose(state, phase):
    if state.leg == "YAW":
        return quaternion_from_euler(0., -state.elevation_rad, wrap(state.azimuth0_rad+phase))
    return quaternion_from_euler(0., -phase, state.azimuth0_rad)


def advance_search(state, reference, dt_s, max_reference_rate_rad_s):
    """One control tick of the search trajectory -> (desired quaternion, new state).

    Each leg first slews to its start pose (``approaching``), then sweeps a full
    circle at a constant rate no faster than 80 % of the reference slew limit, so
    the rate-limited reference can follow it. COMBINED alternates both circles.
    """
    if state.approaching:
        start = _leg_pose(state, 0.)
        if 2*math.acos(min(1., abs(dot(reference, start)))) >= APPROACH_TOLERANCE_RAD:
            return start, state
        state = replace(state, approaching=False)
    phase = state.phase_rad + min(state.rate_rad_s, .8*max_reference_rate_rad_s)*dt_s
    if phase >= math.tau:
        if state.pattern == "COMBINED":
            state = replace(state, leg="PITCH" if state.leg == "YAW" else "YAW", phase_rad=0., approaching=True)
            return _leg_pose(state, 0.), state
        phase -= math.tau
    state = replace(state, phase_rad=phase)
    return _leg_pose(state, phase), state


class ThreeAxisTrackingScenario(TrackingScenario):
    profile = "webcam3d"

    def __init__(self, parameters=None, initial_state=None, *, controller=None,
                 run_id="hypothetical-three-wheel-webcam", max_substep_us=1000):
        self.controller = controller or DemoController()
        self._initialize_tracking()
        self.initial_state = initial_state or InitialState3D()
        self.run_id = run_id
        self.motor_torque_duration_us = None
        self.dropout_start_us = None
        self.dropout_duration_us = 0
        self._plant = ThreeWheelPlant(parameters or Parameters3D.hypothetical_orthogonal(),
            self.initial_state, run_id=run_id, max_substep_us=max_substep_us)
        self._requested = (0., 0., 0.)
        self._body_request = (0., 0., 0.)
        self._applied = AppliedTorques3D()
        self._initialize_commands()
        self._sample = self._capture()

    def _initialize_commands(self):
        self._cmd_mode = None        # None = webcam/external behaviour; else HOLD|POINT|SEARCH|LOCKED
        self._goal = None            # POINT: world unit vector
        self._search = None          # SearchState while searching
        self._search_cfg = None      # (pattern, rate_rad_s, elevation_rad) kept for resume after loss
        self._integral = ZERO3
        self._last_seen_us = -10**12
        self._scene_reset_pending = False
        self._turn_goal = None       # TURN / RETURN: goal quaternion
        self._turn_rate = None       # TURN: slew rate in rad/s
        self._spin = None            # SPIN: (axis, requested signed rate in rad/s)

    def _accept_events(self):
        while self._events and self._events[0][0] <= self.time_us:
            due, event = self._events.pop(0)
            data = event.data
            if event.kind in SCENE_EVENTS:     # simulator-local scene edits work in every control mode
                if event.kind == "scene_point":
                    self.scene_place_point(data["azimuth_deg"], data["elevation_deg"])
                elif event.kind == "scene_clear":
                    self.scene_clear_point()
                else:
                    self._scene_reset_pending = True     # applied after the step, never mid-advance
                continue
            if self._cmd_mode == "STOPPED":     # only HOLD clears the latch, a new browser session must not
                continue
            if self._cmd_mode is not None and event.kind != "session":
                continue              # commanded control owns the cube; stale browser input is ignored
            if event.kind == "session":
                if self._cmd_mode is not None:   # a new browser session hands control back
                    self._initialize_commands()
                    self._target = self._visual_world = self._virtual = self._reference = None
                self._session, self._config = event.session, data
                self._anchor = self.ground_truth().quaternion_wxyz
                self._status = "Waiting for target"
                self._capture_sim_us = None
                self._visual_world = None
            elif event.session == self._session:
                if event.kind == "stop":
                    self._status = "Stopped · holding" if self._target is not None else "Stopped"
                    self._capture_sim_us = None
                else:
                    age = max(0, (event.received_ns-event.capture_host_ns)//1000)
                    self._capture_sim_us = due-age
                    self._last_frame = {"capture_browser_ms": data["capture_ms"], "acquisition_to_send_ms": data["age_ms"],
                        "ingest_host_ns": event.received_ns, "ingest_simulation_us": due, "seq": data["seq"]}
                    point = data["point"]
                    if point is None or point["confidence"] < .35:
                        self._status = "Lost · holding" if self._target is not None else "No target"
                    else:
                        self._target = normalize(rotate_vector(self._anchor, ray_from_pixel(
                            point["x_px"], point["y_px"], data["width"], data["height"], self._config)))
                        if self._reference is None: self._reference = self.ground_truth().quaternion_wxyz
                        self._status = "Tracking"

    def _camera(self):
        if self._target is None:
            self._virtual = None
            return
        truth = self.ground_truth()
        detected = detect_point(render_virtual_point(self._target, truth.quaternion_wxyz), 160, 120)
        ray = None if detected is None else ray_from_pixel(detected.x_px, detected.y_px, 160, 120,
            dict(hfov_deg=100., center_fraction=.5, sign=-1, center_y_fraction=.5, vertical_sign=-1))
        self._virtual = {"width": 160, "height": 120, "hfov_deg": 100., "capture_simulation_us": self.time_us,
            "quaternion_at_capture_wxyz": truth.quaternion_wxyz, "x_px": None if detected is None else detected.x_px,
            "y_px": None if detected is None else detected.y_px, "direction_body": ray, "usable": detected is not None,
            "bearing_rad": None if ray is None else math.atan2(ray[1], ray[0])}
        if ray is not None:
            self._visual_world = normalize(rotate_vector(truth.quaternion_wxyz, ray))
            self._last_seen_us = self.time_us

    def _slew_reference(self, desired, limit_rad_s=None):
        """Rate-limit the reference toward ``desired``; True while the limit is active."""
        limit = (self.controller.max_reference_rate_rad_s if limit_rad_s is None else limit_rad_s)*.01
        slewing = 2*math.acos(min(1., abs(dot(self._reference, desired)))) > limit*1.001
        self._reference = limit_attitude(self._reference, desired, limit)
        return slewing

    def _pid_body_request(self, error, rates, integrate=True):
        """Body-frame PID torque request (ki = 0 is bit-identical to the original PD).

        Anti-windup: the integral only accumulates near the reference, while the
        reference is not being slewed, and while no wheel is at its speed limit.
        """
        c = self.controller
        if c.ki_nm_per_rad_s > 0:
            if (integrate and math.sqrt(sum(e*e for e in error)) < INTEGRAL_ENABLE_RAD
                    and not self._wheel_limited):
                limit = INTEGRAL_AUTHORITY*c.max_torque_nm/c.ki_nm_per_rad_s
                self._integral = tuple(max(-limit, min(limit, i+e*.01)) for i, e in zip(self._integral, error))
        else:
            self._integral = ZERO3
        return tuple(-c.request(e, r, i) for e, r, i in zip(error, rates, self._integral))

    def _start_search(self):
        pattern, rate, elevation = self._search_cfg
        q = self.ground_truth().quaternion_wxyz
        forward = rotate_vector(q, (1., 0., 0.))
        azimuth0 = math.atan2(forward[1], forward[0]) if math.hypot(forward[0], forward[1]) > 1e-6 else 0.
        self._search = SearchState(pattern, rate, elevation, "PITCH" if pattern == "PITCH_CIRCLE" else "YAW", azimuth0)
        self._cmd_mode = "SEARCH"
        self._integral = ZERO3
        self._status = f"Searching - {pattern}"

    def _spin_rate(self):
        """Applied signed spin rate (rad/s): the request clamped to 80 % of the reference slew limit."""
        axis, rate = self._spin
        return math.copysign(min(abs(rate), .8*self.controller.max_reference_rate_rad_s), rate)

    def _control_commanded(self):
        truth = self.ground_truth()
        q = truth.quaternion_wxyz
        c = self.controller
        if self._reference is None:
            self._reference = q
        if self._cmd_mode == "STOPPED":              # emergency stop: no torque at all, the body coasts
            self._requested = self._body_request = ZERO3
            self._integral = ZERO3
            return
        if self._cmd_mode == "SEARCH" and self._virtual is not None and self._virtual["usable"]:
            self._cmd_mode, self._search, self._integral = "LOCKED", None, ZERO3
            self._status = "Locked on point"
        elif self._cmd_mode == "LOCKED" and self.time_us-self._last_seen_us > LOST_RESUME_SEARCH_US:
            self._start_search()
            self._status = "Point lost - searching"
        mode = self._cmd_mode
        if mode == "SEARCH":
            desired, self._search = advance_search(self._search, self._reference, .01, c.max_reference_rate_rad_s)
        elif mode in ("TURN", "RETURN"):
            desired = self._turn_goal
        elif mode == "SPIN":
            keeping_up = attitude_angle(self._reference, q) < SPIN_MAX_LEAD_RAD
            desired = (rotate_about_body_axis(self._reference, self._spin[0], self._spin_rate()*.01)
                       if keeping_up else self._reference)       # wait for the body instead of running away
        elif mode == "POINT":
            desired = point_attitude(self._goal)
        elif mode == "LOCKED" and self._visual_world is not None:
            desired = point_attitude(self._visual_world)
        else:
            desired = self._reference
        slewing = self._slew_reference(desired, None if mode != "TURN" else min(self._turn_rate, c.max_reference_rate_rad_s))
        error = attitude_error_body(q, self._reference)
        self._body_request = self._pid_body_request(error, truth.body_rate_rad_s, not slewing)
        self._requested = motor_torques_for_body(self.parameters, self._body_request)
        if mode in ("TURN", "RETURN") and attitude_angle(self._reference, desired) < 1e-6 \
                and attitude_angle(q, desired) < COMPLETE_TOLERANCE_RAD \
                and math.sqrt(sum(r*r for r in truth.body_rate_rad_s)) < COMPLETE_RATE_RAD_S:
            self._status = "Turn complete" if mode == "TURN" else "Zero reached"
            self._cmd_mode, self._turn_goal = "HOLD", None

    def _control(self):
        if self._cmd_mode is not None:
            return self._control_commanded()
        truth = self.ground_truth()
        if self._target is None:
            self._requested = self._body_request = (0., 0., 0.)
            return
        feedback = (self._config or {}).get("feedback", "reference")
        target = self._visual_world if feedback == "virtual" else self._target
        desired = self._reference if target is None else point_attitude(target)
        slewing = self._slew_reference(desired)
        error = attitude_error_body(truth.quaternion_wxyz, self._reference)
        self._body_request = self._pid_body_request(error, truth.body_rate_rad_s, not slewing)
        self._requested = motor_torques_for_body(self.parameters, self._body_request)

    def _limit_actuator(self, dt_us):
        c = self.controller
        requested = tuple(max(-c.max_torque_nm, min(c.max_torque_nm, t)) for t in self._requested)
        wheel = self.ground_truth().wheel_speed_relative_rad_s
        applied = tuple(0. if abs(w) >= c.max_wheel_relative_rad_s and w*t > 0 else t
                        for w, t in zip(wheel, requested))
        self._wheel_limited = applied != requested
        self._applied = AppliedTorques3D(applied)

    def _capture(self):
        truth = self.ground_truth()
        roll, pitch = truth.roll_rad, truth.pitch_rad
        # Legacy Euler-yaw projection is singular at pitch +/- pi/2. Suppress
        # that packet there; full quaternion telemetry remains usable.
        available = abs(math.cos(pitch)) > 1e-4
        p, q, r = truth.body_rate_rad_s
        yaw_rate = (math.sin(roll)*q+math.cos(roll)*r)/math.cos(pitch) if available else 0.
        return SimulationSample(wrap(truth.yaw_rad), yaw_rate, self.time_us, self.epoch,
                                validity="Valid" if available else "Unavailable", source=self.source)

    def apply_command(self, msg_id, data):
        """ICD 0.5 command dispatch. Returns True when applied; raises ValueError when invalid."""
        data = validate_command(msg_id, data)
        q = self.ground_truth().quaternion_wxyz
        if msg_id == "SET_CONTROL_GAINS":
            c = self.controller
            values = dict(kp_nm_rad=c.kp_nm_rad, kd_nm_s_rad=c.kd_nm_s_rad, max_torque_nm=c.max_torque_nm,
                          max_reference_rate_rad_s=c.max_reference_rate_rad_s,
                          max_wheel_relative_rad_s=c.max_wheel_relative_rad_s, ki_nm_per_rad_s=c.ki_nm_per_rad_s)
            for key, value in data.items():
                if key == "max_reference_rate_deg_s":
                    values["max_reference_rate_rad_s"] = math.radians(value)
                elif key == "max_wheel_rad_s":
                    values["max_wheel_relative_rad_s"] = value
                else:
                    values[key] = value
            self.controller = DemoController(**values)
            self._integral = ZERO3
            return True
        if msg_id == "STOP":
            self._cmd_mode, self._status = "STOPPED", "Emergency stop - zero torque, not braking"
            self._search = self._turn_goal = self._spin = None
            self._integral = ZERO3
            return True
        if self._cmd_mode == "STOPPED" and msg_id in MOTION_COMMANDS:
            raise CommandError("NOT_ALLOWED_NOW", "stopped: send HOLD to re-arm")
        if self._cmd_mode == "STOPPED" and msg_id == "SEARCH_STOP":
            return True                      # the latch stays; only HOLD clears it
        # The remaining commands take control of the cube from the browser input.
        self._integral = ZERO3
        self._search = self._turn_goal = self._spin = None
        if self._reference is None or self._cmd_mode is None:
            self._reference = q
        if msg_id == "HOLD" or msg_id == "SEARCH_STOP":
            self._cmd_mode, self._reference, self._status = "HOLD", q, "Commanded - holding"
        elif msg_id == "POINT_AT":
            self._goal = direction_from_angles(data["azimuth_deg"], data["elevation_deg"])
            self._cmd_mode, self._status = "POINT", "Commanded - pointing"
        elif msg_id == "TURN_BY":
            self._reference = q
            self._turn_goal = rotate_about_body_axis(q, data["axis"], math.radians(data["delta_deg"]))
            self._turn_rate = math.radians(data["rate_deg_s"])
            self._cmd_mode, self._status = "TURN", f"Turning {data['delta_deg']:+.1f} deg about {data['axis']}"
        elif msg_id == "RETURN_TO_ZERO":
            self._reference, self._turn_goal = q, IDENTITY
            self._cmd_mode, self._status = "RETURN", "Returning to zero (magnetic north, level)"
        elif msg_id == "SPIN":
            self._reference = q
            self._spin = (data["axis"], math.radians(data["rate_deg_s"]))
            self._cmd_mode = "SPIN"
            self._status = f"Spinning {math.degrees(self._spin_rate()):+.1f} deg/s about {data['axis']}"
        elif msg_id == "SEARCH_START":
            self._search_cfg = (data["pattern"], math.radians(data["rate_deg_s"]), math.radians(data["elevation_deg"]))
            self._start_search()
        else:
            raise ValueError(f"{msg_id} is not a scenario command")
        return True

    # ---- simulator-only scene edits: local page / command line, never TMTC
    def _scene_take_control(self):
        # Scene edits also hand the cube to commanded control (hold) so that the
        # browser-session controller never runs without a session.
        if self._cmd_mode is None:
            self._cmd_mode, self._reference, self._status = "HOLD", self.ground_truth().quaternion_wxyz, "Commanded - holding"

    def scene_place_point(self, azimuth_deg, elevation_deg):
        """Put the dark point in the world; the cube does not move, only the virtual camera can see it."""
        for value, limit in ((azimuth_deg, 180.), (elevation_deg, 90.)):
            if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > limit:
                raise ValueError("point angles must be finite, azimuth in [-180, 180], elevation in [-90, 90]")
        self._scene_take_control()
        self._target = direction_from_angles(azimuth_deg, elevation_deg)
        self._virtual = self._visual_world = None

    def scene_clear_point(self):
        self._scene_take_control()
        self._target = self._visual_world = self._virtual = None
        if self._cmd_mode == "LOCKED":
            self._cmd_mode, self._reference, self._status = "HOLD", self.ground_truth().quaternion_wxyz, "Point cleared - holding"

    def scene_reset(self):
        """Reset the plant to its initial state; gains are kept, point, search and lock are cleared."""
        self.reset()

    def step(self, dt_us):
        sample = super().step(dt_us)
        if self._scene_reset_pending:
            sample = self.reset()
        return sample

    def capabilities(self):
        """CAPABILITIES payload (ICD 0.5): every command here is executed by this reference implementation."""
        slew = math.degrees(self.controller.max_reference_rate_rad_s)
        spin, turn = round(min(90., .8*slew), 3), round(min(90., slew), 3)
        commands = [name for name in COMMANDS if name not in MOTOR_CHECK_COMMANDS]
        return {"device": "SIMULATOR", "icd": "0.5", "commands": commands,
                "limits": {"spin_rate_deg_s": [-spin, spin], "turn_rate_deg_s": [1.0, max(1.0, turn)]},
                "sensors": ["MAGNETOMETER"], "zero_reference": "MAGNETIC_NORTH", "camera": "POINT_ONLY",
                "link_loss_action": "HOLD"}

    def link_lost(self):
        """The command session closed (for example a Wi-Fi drop): moving modes end in HOLD, STOPPED stays."""
        if self._cmd_mode in ("TURN", "SPIN", "RETURN", "SEARCH", "POINT", "LOCKED"):
            self._cmd_mode, self._reference = "HOLD", self.ground_truth().quaternion_wxyz
            self._status = "Link lost - holding"
            self._search = self._turn_goal = self._spin = None
            self._integral = ZERO3

    def control_status(self):
        c = self.controller
        truth = self.ground_truth()
        error = 0. if self._reference is None else math.sqrt(
            sum(e*e for e in attitude_error_body(truth.quaternion_wxyz, self._reference)))
        searching = self._cmd_mode == "SEARCH" and self._search is not None
        return {"mode": self._cmd_mode or "EXTERNAL", "detail": (self._status or "-")[:80],
                "search_pattern": self._search.pattern if searching else "NONE",
                "point_visible": bool(self._virtual is not None and self._virtual["usable"]),
                "gains": {"kp_nm_rad": c.kp_nm_rad, "ki_nm_per_rad_s": c.ki_nm_per_rad_s,
                          "kd_nm_s_rad": c.kd_nm_s_rad, "max_torque_nm": c.max_torque_nm,
                          "max_reference_rate_deg_s": math.degrees(c.max_reference_rate_rad_s),
                          "max_wheel_rad_s": c.max_wheel_relative_rad_s},
                "error_rad": error, "requested_motor_torque_nm": list(self._requested),
                "wheel_limited": bool(self._wheel_limited)}

    def camera_data(self):
        v = self._virtual
        point = None if v is None or not v["usable"] else {"x_px": float(v["x_px"]), "y_px": float(v["y_px"])}
        return {"width": 160, "height": 120, "hfov_deg": 100., "point": point}

    def attitude_3d(self):
        truth = self.ground_truth()
        return {"quaternion_wxyz": list(truth.quaternion_wxyz), "body_rate_rad_s": list(truth.body_rate_rad_s),
                "wheel_speed_relative_rad_s": list(truth.wheel_speed_relative_rad_s)}

    def reset(self):
        self._plant.reset(self.initial_state, run_id=self.run_id)
        fresh = ThreeAxisTrackingScenario(self.parameters, self.initial_state, controller=self.controller,
            run_id=self.run_id, max_substep_us=self.max_substep_us)
        fresh._plant = self._plant
        fresh._sample = fresh._capture()
        self.__dict__.update(fresh.__dict__)
        return self._sample

    def diagnostics(self):
        truth = self.ground_truth()
        body_x = rotate_vector(truth.quaternion_wxyz, (1., 0., 0.))
        return {"dimensions": 3, "state": self._status, "session": self._session,
            "config": None if self._config is None else dict(self._config),
            "target_direction_world": self._target, "reference_quaternion_wxyz": self._reference,
            "target_world_rad": None if self._target is None else math.atan2(self._target[1], self._target[0]),
            "target_elevation_rad": None if self._target is None else math.atan2(self._target[2], math.hypot(*self._target[:2])),
            "reference_rad": None if self._reference is None else euler_from_quaternion(self._reference)[2],
            "error_rad": None if self._reference is None else attitude_error_body(truth.quaternion_wxyz, self._reference),
            "target_error_rad": None if self._target is None else angular_distance(body_x, self._target),
            "requested_motor_torque_nm": self._requested, "requested_body_torque_nm": self._body_request,
            "wheel_limited": self._wheel_limited,
            "wheel_limit_exceeded": any(abs(w) > self.controller.max_wheel_relative_rad_s for w in truth.wheel_speed_relative_rad_s),
            "controller": asdict(self.controller), "virtual_camera": None if self._virtual is None else dict(self._virtual),
            "last_frame": None if self._last_frame is None else dict(self._last_frame), "input_queue_dropped": self._queue_dropped,
            "feedback_provenance": "Simulator Python PD; ideal full plant state; no S1/native/Cube_Firmware/SIL",
            "roll_reference": "World-up zero Euler roll; inertial ideal-state reference, not observed by point",
            "calibration_provenance": "Assumed pinhole intrinsics, no distortion or measured calibration"}
