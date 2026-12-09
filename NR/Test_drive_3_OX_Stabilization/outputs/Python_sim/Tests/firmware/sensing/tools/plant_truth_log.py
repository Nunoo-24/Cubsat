"""Write an adcs-truth-log v1 file from the team's coupled three-wheel plant.

SIMULATION TRUTH FOR EVALUATION ONLY. The file is read by the C++ sensing tool,
which generates simulated sensor readings from it and compares estimates with
it. Nothing here is a sensor model or an estimator, and the truth is never an
estimator input.

The plant is simulator.dynamics.three_axis.ThreeWheelPlant with
Parameters3D.hypothetical_orthogonal() (hypothetical inertias and wheel axes).
Manoeuvres are open-loop rest-to-rest slews: a body reaction torque
tau = J_eff[i][i] * alpha * axis_i is allocated to the wheels with the plant's own
motor_torques_for_body (A u = -tau). Gyroscopic coupling with stored wheel
momentum makes the real path deviate slightly from a pure single-axis rotation;
the log records what the plant actually did.

Usage (from anywhere; -I keeps the interpreter isolated):
    python -I Tests/firmware/sensing/tools/plant_truth_log.py --repo . \
        --scenario level2_slews --out chat_outputs/sensing/truth.csv
"""
import argparse
import math
import os
import sys

SCENARIOS = ("static", "level2_slews", "short_slews")


def build_profile(name):
    """Return (initial Euler roll/pitch/yaw in rad, list of segments).

    A segment is ("rest", duration_s) or ("slew", axis_index, angle_rad,
    peak_rate_rad_s, accel_rad_s2)."""
    deg = math.pi / 180.0
    if name == "static":
        return (5 * deg, -3 * deg, 20 * deg), [("rest", 120.0)]
    if name == "short_slews":
        return (0.0, 0.0, 0.0), [("rest", 5.0), ("slew", 2, 45 * deg, 0.3, 0.6), ("rest", 3.0),
                                 ("slew", 1, 20 * deg, 0.3, 0.6), ("rest", 3.0),
                                 ("slew", 0, -15 * deg, 0.3, 0.6), ("rest", 3.0)]
    if name == "level2_slews":
        return (2 * deg, -1 * deg, 10 * deg), [
            ("rest", 10.0),
            ("slew", 2, 45 * deg, 0.25, 0.5), ("rest", 10.0),
            ("slew", 1, 30 * deg, 0.25, 0.5), ("rest", 10.0),
            ("slew", 0, -20 * deg, 0.25, 0.5), ("rest", 10.0),
            ("slew", 2, -90 * deg, 0.25, 0.5), ("rest", 10.0),
            ("slew", 1, -30 * deg, 0.25, 0.5), ("rest", 10.0),
            ("slew", 0, 20 * deg, 0.25, 0.5), ("rest", 10.0),
            ("slew", 2, 45 * deg, 0.25, 0.5), ("rest", 30.0),
        ]
    raise ValueError(f"unknown scenario {name}")


def accel_schedule(segments):
    """Expand segments into (duration_us, axis_index, alpha_rad_s2) pieces."""
    pieces = []
    for seg in segments:
        if seg[0] == "rest":
            pieces.append((round(seg[1] * 1e6), 0, 0.0))
            continue
        _, axis, angle, peak, accel = seg
        sign = -1.0 if angle < 0 else 1.0
        angle = abs(angle)
        ta = peak / accel
        tc = 0.0
        if accel * ta * ta >= angle:
            ta = math.sqrt(angle / accel)
        else:
            tc = (angle - accel * ta * ta) / peak
        pieces.append((round(ta * 1e6), axis, sign * accel))
        if tc > 0:
            pieces.append((round(tc * 1e6), axis, 0.0))
        pieces.append((round(ta * 1e6), axis, -sign * accel))
    return pieces


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--repo", required=True, help="repository root (contains Simulator/)")
    parser.add_argument("--scenario", choices=SCENARIOS, required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--step-us", type=int, default=2000, help="truth row spacing (integer microseconds)")
    args = parser.parse_args(argv)
    if args.step_us <= 0:
        parser.error("--step-us must be positive")

    sys.path.insert(0, os.path.abspath(args.repo))
    from Simulator.dynamics.three_axis import (AppliedTorques3D, InitialState3D, Parameters3D,
                                               ThreeWheelPlant, inverse_rotate_vector,
                                               motor_torques_for_body, quaternion_from_euler)

    params = Parameters3D.hypothetical_orthogonal()
    j_eff = params.effective_inertia_kg_m2
    (roll, pitch, yaw), segments = build_profile(args.scenario)
    q0 = quaternion_from_euler(roll, pitch, yaw)
    plant = ThreeWheelPlant(params, InitialState3D(quaternion_wxyz=q0), run_id=f"sensing-{args.scenario}")

    def row(truth):
        q = truth.quaternion_wxyz
        up = inverse_rotate_vector(q, (0.0, 0.0, 1.0))
        values = [truth.simulation_time_us, *q, *truth.body_rate_rad_s, *up]
        return ",".join([str(values[0])] + [repr(float(v)) for v in values[1:]])

    out_dir = os.path.dirname(os.path.abspath(args.out))
    os.makedirs(out_dir, exist_ok=True)
    rows = 0
    with open(args.out, "w", newline="\n") as f:
        f.write("# adcs-truth-log v1\n")
        f.write(f"# clock_domain=Simulation epoch={plant.snapshot().epoch} source=Simulated "
                "frame=q_WB_hamilton_wxyz rates=body units=SI\n")
        f.write(f"# plant=simulator.dynamics.three_axis.ThreeWheelPlant parameters=hypothetical_orthogonal "
                f"scenario={args.scenario} step_us={args.step_us}\n")
        f.write("timestamp_us,qw,qx,qy,qz,wx,wy,wz,up_body_x,up_body_y,up_body_z\n")
        f.write(row(plant.snapshot()) + "\n")
        rows += 1
        for duration_us, axis, alpha in accel_schedule(segments):
            body_torque = [0.0, 0.0, 0.0]
            body_torque[axis] = j_eff[axis][axis] * alpha
            torques = AppliedTorques3D(motor_torque_nm=motor_torques_for_body(params, tuple(body_torque)))
            remaining = duration_us
            while remaining > 0:
                step = min(args.step_us, remaining)
                truth = plant.step(step, torques)
                remaining -= step
                f.write(row(truth) + "\n")
                rows += 1
    sys.stderr.write(f"wrote {rows} truth rows to {args.out}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
