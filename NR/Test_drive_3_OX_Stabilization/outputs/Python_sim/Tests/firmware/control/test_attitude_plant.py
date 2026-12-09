"""C5/S3 closed loop: independent noisy sensor readings, no attitude truth input.

Hypothetical coupled plant, declared sensor models and ideal wheel encoders.
This validates compiled-source simulation, not kit parameters or hardware.
"""
import json
import math
from pathlib import Path
import random
import sys

sys.path.insert(0, sys.argv[2])
from Simulator.native_bridge import NativeAttitude
from Simulator.dynamics.three_axis import (Parameters3D, ThreeWheelPlant, InitialState3D, AppliedTorques3D,
                                           inverse_rotate_vector, quaternion_from_euler)

FIELD = (25e-6, 0, -40e-6)
PARAMS = dict(runtime_directory=str(Path(sys.argv[3]).parent), axes=((1, 0, 0), (0, 1, 0), (0, 0, 1)),
              max_torque=(0.05,)*3, max_speed=(400,)*3, command_max_age_us=20000, feedback_max_age_us=20000,
              angle_gain=(1.5,)*3, rate_gain=(0.12, 0.15, 0.18), max_rate=(0.8,)*3,
              attitude_max_age_us=20000, max_dt_us=20000, magnetic_reference_world_T=FIELD)


def distance(a, b):
    dot = abs(sum(x*y for x, y in zip(a, b)))
    return 2*math.acos(min(1, dot))


def sensor_inputs(truth, rng):
    # Independent sensor-model boundary: only these generated readings enter
    # acquisition/calibration/S3. Physical truth remains outside the controller.
    gyro = tuple(w+b+rng.gauss(0, 0.0003) for w, b in zip(truth.body_rate_rad_s, (0.001, -0.0015, 0.0005)))
    accel = tuple(v+rng.gauss(0, 0.01) for v in inverse_rotate_vector(truth.quaternion_wxyz, (0, 0, 9.80665)))
    mag = tuple(v+rng.gauss(0, 0.1e-6) for v in inverse_rotate_vector(truth.quaternion_wxyz, FIELD))
    return dict(gyro_sensor_rad_s=gyro, specific_force_sensor_m_s2=accel, magnetic_sensor_T=mag,
                relative_wheel_rad_s=truth.wheel_speed_relative_rad_s, imu_timestamp_us=truth.simulation_time_us,
                mag_timestamp_us=truth.simulation_time_us, wheel_timestamp_us=truth.simulation_time_us)


def scenario(name, target, seed, operation=2, reference_rate=(0, 0, 0)):
    plant = ThreeWheelPlant(Parameters3D.hypothetical_orthogonal(), InitialState3D(), run_id=name)
    rng = random.Random(seed)
    last_outside, max_estimate_error, max_post_settle_error, limited = 0, 0, 0, 0
    final_error, final_rate_error = 0, 0
    with NativeAttitude(str(Path(sys.argv[1]).resolve()), **PARAMS) as core:
        for tick in range(900):
            truth = plant.snapshot()
            active = tick >= 300
            output = core.step(truth.simulation_time_us, 10000, **sensor_inputs(truth, rng),
                               operation=operation if active else 2,
                               reference_wxyz=target if active else (1, 0, 0, 0),
                               reference_body_rate_rad_s=reference_rate if active else (0, 0, 0))
            if output.estimate_validity != 1:
                assert output.actuation.state == 4 and output.actuation.motor_torque_nm == (0, 0, 0)
            else:
                assert output.actuation.state == 1
                max_estimate_error = max(max_estimate_error, distance(output.estimated_wxyz, truth.quaternion_wxyz))
            limited += bool(output.actuation.limited_mask)
            # Hypothetical internal viscous wheel friction; net internal torque
            # acts through the coupled plant with equal/opposite reaction.
            net = tuple(u-1e-5*w for u, w in zip(output.actuation.motor_torque_nm, truth.wheel_speed_relative_rad_s))
            truth = plant.step(10000, AppliedTorques3D(net))
            assert truth.simulation_time_us == output.actuation.next_us
            if active:
                final_error = distance(target, truth.quaternion_wxyz)
                final_rate_error = math.hypot(*(w-r for w, r in zip(truth.body_rate_rad_s, reference_rate)))
                if final_error > math.pi/180:
                    last_outside = truth.simulation_time_us-3000000
                if tick >= 700:
                    max_post_settle_error = max(max_post_settle_error, final_error)
        result = dict(name=name, seed=seed, max_estimator_error_deg=max_estimate_error*180/math.pi,
                      final_body_rate_error_rad_s=final_rate_error, limited_opportunities=limited)
        assert max_estimate_error < 2*math.pi/180, result
        if operation == 2:
            # First sampled instant after the final outside sample, rather
            # than reporting that outside sample itself as settled.
            result.update(settling_1deg_s=(last_outside+10000)/1e6, final_error_deg=final_error*180/math.pi,
                          max_last_2s_error_deg=max_post_settle_error*180/math.pi)
            assert result["settling_1deg_s"] < 4 and result["max_last_2s_error_deg"] < 1, result
        else:
            result["commanded_body_rate_rad_s"] = reference_rate
            assert final_rate_error < 0.01, result
        # Sustained loss of IMU samples ages the S3 output; no fresh attitude is
        # fabricated. Disable occurs on the first control opportunity at which
        # age exceeds the configured limit (equality remains usable under S1).
        for _ in range(4):
            truth = plant.snapshot()
            output = core.step(truth.simulation_time_us, 10000, **sensor_inputs(truth, rng),
                               operation=2, reference_wxyz=target, imu_status=0, mag_status=0)
            if truth.simulation_time_us-output.estimate_timestamp_us > 20000:
                assert output.actuation.state == 4 and output.actuation.motor_torque_nm == (0, 0, 0)
            else:
                assert output.actuation.state == 1
            plant.step(10000, AppliedTorques3D(output.actuation.motor_torque_nm))
        assert output.actuation.state == 4 and output.actuation.motor_torque_nm == (0, 0, 0)
        core.reset(1)
        truth = ThreeWheelPlant(Parameters3D.hypothetical_orthogonal(), InitialState3D(), run_id="reset").snapshot()
        output = core.step(0, 10000, **sensor_inputs(truth, rng), operation=2, epoch=1)
        assert output.estimate_validity == 0 and output.actuation.state == 4
    return result


results = []
for axis in range(3):
    angles = [0, 0, 0]
    angles[axis] = math.pi/4
    results.append(scenario(f"45deg-axis-{axis}", quaternion_from_euler(*angles), 100+axis))
results.append(scenario("three-axis", quaternion_from_euler(0.3, -0.25, 0.5), 104))
results.append(scenario("body-rate-Z", (1, 0, 0, 0), 105, 1, (0, 0, 0.2)))
Path(sys.argv[4]).write_text(json.dumps({"evidence": "C++ S2/S3/C5 closed-loop simulation; hypothetical parameters",
                                      "cases": results}, indent=2), encoding="utf-8")
print(json.dumps(results))
