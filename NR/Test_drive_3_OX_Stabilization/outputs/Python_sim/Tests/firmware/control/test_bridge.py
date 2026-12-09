"""J1: real native torque path drives the independent coupled Python plant."""
from pathlib import Path
import sys

sys.path.insert(0, sys.argv[2])
from Simulator.native_bridge import NativeActuator
from Simulator.dynamics.three_axis import (Parameters3D, ThreeWheelPlant,
                                           InitialState3D, AppliedTorques3D)

PARAMS = dict(axes=((1, 0, 0), (0, 1, 0), (0, 0, 1)), max_torque=(0.1,)*3,
              max_speed=(1000,)*3, command_max_age_us=10000, feedback_max_age_us=10000,
              runtime_directory=str(Path(sys.argv[3]).parent))


def instance():
    return NativeActuator(str(Path(sys.argv[1]).resolve()), **PARAMS)


def must_reject(fn):
    try:
        fn()
    except ValueError:
        return
    raise AssertionError("call should have been rejected")


with instance() as a, instance() as b:
    first = a.step(0, 10000, (0.3, -0.02, 0), (0, 0, 0), wheel_timestamp_us=0)
    assert first.motor_torque_nm == (-0.1, 0.02, 0) and first.limited_mask == 1
    assert b.step(0, 10000, (0, 0, 0), (0, 0, 0), wheel_timestamp_us=0).motor_torque_nm == (0, 0, 0)
    must_reject(lambda: a.step(0, 10000, (0, 0, 0), (0, 0, 0), wheel_timestamp_us=0))
    must_reject(lambda: a.step(10000, 0, (0, 0, 0), (0, 0, 0), wheel_timestamp_us=10000))
    must_reject(lambda: a.step(10000, 10000, (0, 0, 0), (0, 0, 0), wheel_timestamp_us=10000, validity=3))
    assert a.step(10000, 10000, (0, 0, 0), (0, 0, 0), wheel_timestamp_us=10000, fault_mask=1).state == 5
    assert a.step(20000, 10000, (0, 0, 0), (0, 0, 0), wheel_timestamp_us=20000, validity=0).state == 4
    must_reject(lambda: a.reset(0))
    a.reset(1)
    repeat = a.step(0, 10000, (0.3, -0.02, 0), (0, 0, 0), wheel_timestamp_us=0, epoch=1)
    assert repeat.motor_torque_nm == first.motor_torque_nm and repeat.next_us == first.next_us

with instance() as native:
    plant = ThreeWheelPlant(Parameters3D.hypothetical_orthogonal(), InitialState3D(), run_id="J1")
    def replay(epoch):
        for _ in range(100):
            truth = plant.snapshot()
            # Truth is supplied as explicitly ideal actuator/encoder feedback.
            # It is not silently passed to the attitude estimator (absent here).
            applied = native.step(truth.simulation_time_us, 10000, (0.001, 0, 0),
                                  truth.wheel_speed_relative_rad_s,
                                  wheel_timestamp_us=truth.simulation_time_us, epoch=epoch)
            assert applied.state == 1
            truth = plant.step(10000, AppliedTorques3D(applied.motor_torque_nm))
            assert truth.simulation_time_us == applied.next_us
        return truth
    end = replay(0)
    assert abs(end.body_rate_rad_s[0]-0.05) < 1e-12
    assert abs(end.wheel_speed_relative_rad_s[0]+1.05) < 1e-12
    assert max(abs(x) for x in end.angular_momentum_world_kg_m2_rad_s) < 1e-12
    native.reset(1)
    plant.reset(InitialState3D(), run_id="J1-replay")
    repeated = replay(1)
    assert repeated.quaternion_wxyz == end.quaternion_wxyz
    assert repeated.body_rate_rad_s == end.body_rate_rad_s
must_reject(lambda: native.step(0, 10000, (0, 0, 0), (0, 0, 0), wheel_timestamp_us=0))
print("J1 native/direct parity, Python instance/reset checks and 1 s coupled-plant sign/momentum replay passed")
