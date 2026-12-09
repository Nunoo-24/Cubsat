"""C4 compiled PI -> C3 guards -> coupled plant with declared internal friction.

All parameters, encoder truth and device fault status are simulation fixtures.
The guide's 3000 rpm criterion remains TBC for the physical system.
"""
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, sys.argv[2])
from Simulator.native_bridge import NativeWheelSpeed
from Simulator.dynamics.three_axis import (Parameters3D, ThreeWheelPlant,
                                           InitialState3D, AppliedTorques3D)

PARAMS = dict(runtime_directory=str(Path(sys.argv[3]).parent), max_torque=(1,)*3,
              max_speed=(400,)*3, command_max_age_us=20000, feedback_max_age_us=20000,
              kp=(0.025,)*3, ki=(0.25,)*3, integral_limit=(0.2,)*3, max_dt_us=20000)
TARGET = 3000 * math.tau / 60
VISCOSITY = 0.0001  # N m/(rad/s), internal wheel bearing friction, hypothetical


def scenario(axis, substep=1000):
    plant = ThreeWheelPlant(Parameters3D.hypothetical_orthogonal(), InitialState3D(), run_id=f"C4-{axis}")
    target = tuple(TARGET if i == axis else 0 for i in range(3))
    last_outside, limited, history = 0, 0, []
    with NativeWheelSpeed(str(Path(sys.argv[1]).resolve()), **PARAMS) as core:
        for _ in range(300):
            truth = plant.snapshot()
            output = core.step(truth.simulation_time_us, 10000, target,
                               truth.wheel_speed_relative_rad_s, wheel_timestamp_us=truth.simulation_time_us)
            assert output.state == 1
            limited += bool(output.limited_mask)
            for _ in range(10000 // substep):
                truth = plant.snapshot()
                # The same internal friction acts on wheel/body with opposite
                # signs through the ideal plant's motor-torque input. It is not
                # a hidden external torque or fed to the controller as truth.
                net = tuple(u-VISCOSITY*w for u, w in zip(output.motor_torque_nm, truth.wheel_speed_relative_rad_s))
                truth = plant.step(substep, AppliedTorques3D(net))
                error = abs(truth.wheel_speed_relative_rad_s[axis]-TARGET)/TARGET
                if error >= 0.02:
                    last_outside = truth.simulation_time_us
            assert truth.simulation_time_us == output.next_us
            assert max(abs(x) for x in truth.angular_momentum_world_kg_m2_rad_s) < 1e-9
            history.append(truth.wheel_speed_relative_rad_s[axis])
        result = {"axis": axis, "substep_us": substep, "settling_2percent_s": last_outside/1e6,
                  "final_relative_error": abs(history[-1]-TARGET)/TARGET,
                  "overshoot_fraction": max(0, max(history)/TARGET-1), "limited_opportunities": limited,
                  "last_speed_rad_s": history[-1]}
        assert result["settling_2percent_s"] < 0.5, result
        assert result["final_relative_error"] < 0.02, result
        # Missing feedback and disable immediately produce no active motor torque.
        stopped = core.step(truth.simulation_time_us, 10000, target,
                            truth.wheel_speed_relative_rad_s, wheel_timestamp_us=truth.simulation_time_us, validity=0)
        assert stopped.state == 4 and stopped.motor_torque_nm == (0, 0, 0)
    return result


results = [scenario(axis) for axis in range(3)]
refined = scenario(0, 500)
assert abs(refined["last_speed_rad_s"]-results[0]["last_speed_rad_s"]) < 1e-4
assert abs(refined["overshoot_fraction"]-results[0]["overshoot_fraction"]) < 1e-4
assert abs(refined["settling_2percent_s"]-results[0]["settling_2percent_s"]) < 0.002
Path(sys.argv[4]).write_text(json.dumps({"evidence": "compiled-code simulation, ideal encoders, hypothetical parameters",
                                      "cases": results, "refinement": refined}, indent=2), encoding="utf-8")
print(json.dumps(results))
