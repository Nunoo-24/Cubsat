"""Simulator-only reference controller and webcam-driven physical scenario.

Ideal plant-state feedback, hypothetical gains/limits, no Cube_Firmware/S1/SIL claim.
External images move the world target. Only YawPlant changes the cube's pose.
"""
from copy import copy
from dataclasses import dataclass, asdict
import math

from .dynamics import AppliedTorques, InitialState, Parameters
from .physical import DynamicsScenario
from .samples import MAX_INTERNAL_TIME_US, _time_us
from .scenario_input import MAX_EVENTS, MAX_FRAME_AGE_US
from .vision import bearing_from_pixel, detect_point, virtual_frame, wrap


@dataclass(frozen=True)
class DemoController:
    kp_nm_rad: float = .08
    kd_nm_s_rad: float = .06
    max_torque_nm: float = .01
    max_reference_rate_rad_s: float = math.radians(30)
    max_wheel_relative_rad_s: float = 40.
    ki_nm_per_rad_s: float = 0.   # last field: keeps the positional order of the older fields

    def __post_init__(self):
        for name, value in asdict(self).items():
            lowest_ok = 0. if name == "ki_nm_per_rad_s" else None
            if (type(value) not in (int, float) or not math.isfinite(value) or
                    (value < 0 if lowest_ok == 0. else value <= 0)):
                raise ValueError("demo gains and limits must be finite and positive "
                                 "(the integral gain may be zero)")

    def request(self, error_rad, body_rate_rad_s, integral_rad_s=0.):
        # The motor torque is ON THE WHEEL: positive body correction needs negative torque.
        # With ki = 0 this is bit-identical to the original PD law.
        return (-self.kp_nm_rad*error_rad - self.ki_nm_per_rad_s*integral_rad_s
                + self.kd_nm_s_rad*body_rate_rad_s)


class TrackingScenario(DynamicsScenario):
    profile = "webcam"

    def __init__(self, parameters=None, initial_state=None, *, controller=None,
                 run_id="hypothetical-webcam-demo", max_substep_us=1000):
        self.controller = controller or DemoController()
        self._initialize_tracking()
        super().__init__(parameters or Parameters(.02, .001), initial_state or InitialState(0, 0, 0),
                         AppliedTorques(0), run_id=run_id, max_substep_us=max_substep_us)

    def _initialize_tracking(self):
        self._events = []
        self._session = None
        self._config = None
        self._target = None
        self._reference = None
        self._capture_sim_us = None
        self._next_control_us = 0
        self._next_camera_us = 0
        self._requested = 0.
        self._applied = AppliedTorques(0.)
        self._status = "Not started"
        self._virtual = None
        self._visual_world = None
        self._anchor = 0.
        self._last_frame = None
        self._queue_dropped = 0
        self._wheel_limited = False

    def enqueue(self, events, *, process_origin_ns, scenario_origin_us=0):
        for event in events:
            # Ingest time maps to the NEXT unintegrated interval; never rewrite history.
            due = max(self.time_us, (event.received_ns-process_origin_ns)//1000-scenario_origin_us)
            due = (due+999)//1000*1000
            if len(self._events) >= MAX_EVENTS:
                self._queue_dropped += 1
                continue
            self._events.append((due, event))
        self._events.sort(key=lambda item: item[0])

    def applied_torques(self, time_us=None):
        return self._applied

    def _accept_events(self):
        while self._events and self._events[0][0] <= self.time_us:
            due, event = self._events.pop(0)
            data = event.data
            if event.kind == "session":
                self._session, self._config = event.session, data
                # The webcam optical center anchors to the body direction at session start.
                self._anchor = self.ground_truth().body_yaw_wrapped_rad
                self._status = "Waiting for target"
                self._capture_sim_us = None
            elif event.session == self._session:
                if event.kind == "stop":
                    self._status = "Stopped · holding" if self._target is not None else "Stopped"
                    self._capture_sim_us = None
                else:
                    age_us = max(0, (event.received_ns-event.capture_host_ns)//1000)
                    self._capture_sim_us = due-age_us
                    self._last_frame = {"capture_browser_ms": data["capture_ms"],
                                        "acquisition_to_send_ms": data["age_ms"],
                                        "ingest_host_ns": event.received_ns,
                                        "ingest_simulation_us": due, "seq": data["seq"]}
                    point = data["point"]
                    if point is None or point["confidence"] < .35:
                        self._status = "Lost · holding" if self._target is not None else "No target"
                    else:
                        self._target = wrap(self._anchor + bearing_from_pixel(
                            point["x_px"], data["width"], self._config["hfov_deg"],
                            self._config["center_fraction"], self._config["sign"]))
                        if self._reference is None:
                            self._reference = self.ground_truth().body_yaw_wrapped_rad
                        self._status = "Tracking"

    def _camera(self):
        if self._target is None:
            self._virtual = None
            return
        truth = self.ground_truth()
        frame = virtual_frame(self._target, truth.body_yaw_wrapped_rad)
        detected = detect_point(frame, 160, 90)
        bearing = None if detected is None else bearing_from_pixel(detected.x_px, 160, 100.)
        self._virtual = {"width": 160, "height": 90, "hfov_deg": 100.,
                         "capture_simulation_us": self.time_us,
                         "body_yaw_at_capture_rad": truth.body_yaw_wrapped_rad,
                         "x_px": None if detected is None else detected.x_px,
                         "y_px": None if detected is None else detected.y_px,
                         "bearing_rad": bearing, "usable": detected is not None}
        if detected is not None:
            self._visual_world = wrap(truth.body_yaw_wrapped_rad+bearing)

    def _control(self):
        truth = self.ground_truth()
        if self._target is None:
            self._requested = 0.
            return
        goal = self._target
        if self._config["feedback"] == "virtual":
            goal = self._visual_world
            if goal is None:
                goal = self._reference  # No visual acquisition yet: hold, never invent zero error.
        if goal is not None:
            delta = wrap(goal-self._reference)
            limit = self.controller.max_reference_rate_rad_s*.01
            self._reference = wrap(self._reference+max(-limit, min(limit, delta)))
        self._requested = self.controller.request(
            wrap(self._reference-truth.body_yaw_wrapped_rad), truth.body_yaw_rate_rad_s)

    def _limit_actuator(self, dt_us):
        control = self.controller
        torque = max(-control.max_torque_nm, min(control.max_torque_nm, self._requested))
        truth = self.ground_truth()
        # Predict this constant-torque interval using the SAME ideal dynamics.
        slope = 1/self.parameters.wheel_inertia_kg_m2 + 1/self.parameters.body_inertia_kg_m2
        scale = slope*dt_us*1e-6
        lo = (-control.max_wheel_relative_rad_s-truth.wheel_speed_relative_rad_s)/scale
        hi = (control.max_wheel_relative_rad_s-truth.wheel_speed_relative_rad_s)/scale
        limited = max(min(lo, 0.), min(max(hi, 0.), torque))
        self._wheel_limited = abs(limited-torque) > 1e-12
        self._applied = AppliedTorques(limited)

    def step(self, dt_us):
        _time_us(dt_us, "dt_us")
        if dt_us == 0 or dt_us > MAX_INTERNAL_TIME_US-self.time_us:
            raise ValueError("step must be positive without timestamp overflow")
        # Commit the whole adapter atomically. No UI code is allowed to set plant state.
        candidate = copy(self)
        candidate._plant = copy(self._plant)
        candidate._events = list(self._events)
        candidate._advance(self.time_us+dt_us)
        self.__dict__.update(candidate.__dict__)
        return self._sample

    def _advance(self, end):
        while self.time_us < end:
            self._accept_events()
            if (self._capture_sim_us is not None and self._status == "Tracking" and
                    self.time_us-self._capture_sim_us > MAX_FRAME_AGE_US):
                self._status = "Stale · holding"
            if self.time_us >= self._next_camera_us:
                self._camera()
                self._next_camera_us = self.time_us+50_000
            if self.time_us >= self._next_control_us:
                self._control()
                self._next_control_us = self.time_us+10_000
            boundary = min(end, self.time_us+1000, self._next_control_us, self._next_camera_us)
            if self._events: boundary = min(boundary, self._events[0][0])
            dt = boundary-self.time_us
            self._limit_actuator(dt)
            self._plant.step(dt, self._applied)
        self._sample = self._capture()

    def reset(self):
        self._plant.reset(self.initial_state, run_id=self.run_id)
        fresh = TrackingScenario(self.parameters, self.initial_state, controller=self.controller,
                                 run_id=self.run_id, max_substep_us=self.max_substep_us)
        fresh._plant = self._plant
        fresh._sample = fresh._capture()
        self.__dict__.update(fresh.__dict__)
        return self._sample

    def diagnostics(self):
        truth = self.ground_truth()
        return {"state": self._status, "session": self._session,
                "config": None if self._config is None else dict(self._config),
                "target_world_rad": self._target, "reference_rad": self._reference,
                "error_rad": None if self._reference is None else wrap(self._reference-truth.body_yaw_wrapped_rad),
                "target_error_rad": None if self._target is None else wrap(self._target-truth.body_yaw_wrapped_rad),
                "requested_motor_torque_nm": self._requested, "wheel_limited": self._wheel_limited,
                "controller": asdict(self.controller),
                "virtual_camera": None if self._virtual is None else dict(self._virtual),
                "last_frame": None if self._last_frame is None else dict(self._last_frame),
                "input_queue_dropped": self._queue_dropped,
                "feedback_provenance": "Simulator Python reference controller; ideal plant state feedback",
                "calibration_provenance": "Assumed pinhole FOV/center/sign; not measured calibration"}
