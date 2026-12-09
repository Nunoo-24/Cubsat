"""Scenario adapter: physical truth demo, not an estimator or actuator driver."""
from copy import copy

from .dynamics import AppliedTorques, InitialState, Parameters, YawPlant
from .samples import MAX_INTERNAL_TIME_US, SimulationSample, _time_us


class DynamicsScenario:
    """One ideal Yaw plant with constant/pulsed motor torque and optional dropout.

    Time/torque scheduling belongs here, outside the physical plant. Samples
    explicitly carry SimulatedGroundTruth provenance for the endpoint demo.
    Ground truth is retained separately and never mutated by HTTP reads.
    """
    profile = "dynamics"
    source = "SimulatedGroundTruth"

    def __init__(self, parameters: Parameters, initial_state: InitialState,
                 torques: AppliedTorques, *, run_id="hypothetical-dynamics-demo",
                 max_substep_us=1000, motor_torque_duration_us=None,
                 dropout_start_us=None, dropout_duration_us=0):
        if not isinstance(torques, AppliedTorques):
            raise TypeError("torques must be AppliedTorques")
        if motor_torque_duration_us is not None:
            _time_us(motor_torque_duration_us, "motor_torque_duration_us")
        _time_us(dropout_duration_us, "dropout_duration_us")
        if dropout_start_us is not None:
            _time_us(dropout_start_us, "dropout_start_us")
            if dropout_start_us + dropout_duration_us > MAX_INTERNAL_TIME_US:
                raise ValueError("dropout interval overflows internal time")
        elif dropout_duration_us:
            raise ValueError("dropout duration needs a start instant")
        self.initial_state = initial_state
        self.torques = torques
        self.run_id = run_id
        self.motor_torque_duration_us = motor_torque_duration_us
        self.dropout_start_us = dropout_start_us
        self.dropout_duration_us = dropout_duration_us
        self._plant = YawPlant(parameters, initial_state, run_id=run_id,
                               max_substep_us=max_substep_us)
        self._sample = self._capture()

    @property
    def time_us(self):
        return self.ground_truth().simulation_time_us

    @property
    def epoch(self):
        return self.ground_truth().epoch

    @property
    def parameters(self):
        return self._plant.parameters

    @property
    def max_substep_us(self):
        return self._plant.max_substep_us

    def ground_truth(self):
        return self._plant.snapshot()

    def applied_torques(self, time_us=None):
        instant = self.time_us if time_us is None else time_us
        if (self.motor_torque_duration_us is not None and
                instant >= self.motor_torque_duration_us):
            return AppliedTorques(0, self.torques.external_body_torque_nm)
        return self.torques

    def reset(self):
        self._plant.reset(self.initial_state, run_id=self.run_id)
        self._sample = self._capture()
        return self._sample

    def step(self, dt_us):
        _time_us(dt_us, "dt_us")
        if dt_us == 0 or dt_us > MAX_INTERNAL_TIME_US - self.time_us:
            raise ValueError("step must be positive without timestamp overflow")
        # Each plant snapshot/configuration is immutable. A shallow local copy
        # makes the entire adapter call atomic even across the pulse boundary.
        candidate = copy(self._plant)
        end = self.time_us + dt_us
        boundary = self.motor_torque_duration_us
        if boundary is not None and self.time_us < boundary < end:
            candidate.step(boundary-self.time_us, self.applied_torques())
        instant = candidate.snapshot().simulation_time_us
        candidate.step(end-instant, self.applied_torques(instant))
        self._plant = candidate
        self._sample = self._capture()
        return self._sample

    def snapshot(self):
        return self._sample

    def _capture(self):
        truth = self.ground_truth()
        dropped = (self.dropout_start_us is not None and
                   self.dropout_start_us <= self.time_us <
                   self.dropout_start_us + self.dropout_duration_us)
        return SimulationSample(truth.body_yaw_wrapped_rad, truth.body_yaw_rate_rad_s,
                                self.time_us, self.epoch,
                                validity="Unavailable" if dropped else "Valid",
                                source=self.source)
