"""Run python -m Simulator.dynamics.examples from the repository root."""
import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path
import platform

from Simulator.dynamics import AppliedTorques, InitialState, Parameters, YawPlant

ROOT = Path(__file__).resolve().parents[2]
PARAMETERS = Parameters(.02, .001)  # Hypothetical fixtures, revision fixture-v1.
INITIAL = InitialState(.3, .4, -2)


def run(output_dir: Path):
    results = output_dir
    results.mkdir(parents=True, exist_ok=True)
    cases = {"free": AppliedTorques(0), "motor": AppliedTorques(.002),
             "external": AppliedTorques(0, .003),
             "combined": AppliedTorques(.002, -.001)}
    summary = {"python": platform.python_version(), "fixture_revision": "fixture-v1",
               "parameters": asdict(PARAMETERS), "initial_state": asdict(INITIAL),
               "tolerance": {"relative": 2e-11, "absolute": 2e-12}, "cases": {}}
    for name, torques in cases.items():
        step_results = []
        for substep in (1000, 500, 250):
            plant = YawPlant(PARAMETERS, INITIAL, run_id=f"hypothetical-{name}-{substep}",
                             max_substep_us=substep)
            start = plant.snapshot()
            rows = [asdict(start)]
            max_errors = dict.fromkeys(("angle_rad", "body_rate_rad_s", "relative_rate_rad_s",
                                       "absolute_rate_rad_s", "momentum_kg_m2_rad_s"), 0.0)
            # Same terminal instant and sample boundaries for all solver settings.
            for dt in [10000]*200 + [123]:
                truth = plant.step(dt, torques)
                rows.append(asdict(truth))
                t = truth.simulation_time_us * 1e-6
                body = INITIAL.body_yaw_rate_rad_s + (
                    torques.external_body_torque_nm-torques.applied_motor_torque_nm
                ) * t / PARAMETERS.body_inertia_kg_m2
                absolute = start.wheel_speed_absolute_rad_s + (
                    torques.applied_motor_torque_nm*t/PARAMETERS.wheel_inertia_kg_m2)
                expected = (INITIAL.body_yaw_continuous_rad +
                            (INITIAL.body_yaw_rate_rad_s+body)*t/2,
                            body, absolute-body, absolute,
                            start.total_angular_momentum_kg_m2_rad_s +
                            torques.external_body_torque_nm*t)
                actual = (truth.body_yaw_continuous_rad, truth.body_yaw_rate_rad_s,
                          truth.wheel_speed_relative_rad_s, truth.wheel_speed_absolute_rad_s,
                          truth.total_angular_momentum_kg_m2_rad_s)
                for key, value, target in zip(max_errors, actual, expected):
                    error = abs(value-target)
                    max_errors[key] = max(max_errors[key], error)
                    if error > 2e-12 + 2e-11*abs(target):
                        raise AssertionError((name, substep, key, error))
            filename = f"trajectory_{name}_{substep}us.csv"
            with (results / filename).open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
            step_results.append({"max_substep_us": substep, "trajectory": filename,
                                 "samples": len(rows), "max_absolute_errors": max_errors,
                                 "terminal_ground_truth": asdict(truth)})
        spreads = {}
        for field in ("body_yaw_continuous_rad", "body_yaw_rate_rad_s",
                      "wheel_speed_relative_rad_s", "wheel_speed_absolute_rad_s",
                      "total_angular_momentum_kg_m2_rad_s"):
            values = [item["terminal_ground_truth"][field] for item in step_results]
            spreads[field] = max(values)-min(values)
            if spreads[field] > 2e-12 + 2e-11*max(abs(v) for v in values):
                raise AssertionError((name, field, "substep disagreement"))
        summary["cases"][name] = {"applied_torques": asdict(torques), "runs": step_results,
                                  "terminal_substep_spread": spreads}
    summary["interpretation"] = (
        "Constant-input ideal solutions are polynomial. RK4 errors are at roundoff scale; "
        "these checks do not establish fourth-order convergence for future dynamics.")
    (results / "validation.json").write_text(json.dumps(summary, indent=2)+"\n", encoding="utf-8")
    print("PASS: 12 trajectories, 202 samples each, common terminal time 2000123 us.")
    print("PASS: analytic state and external-impulse checks at all sample instants.")
    print(f"Results: {results / 'validation.json'} and trajectory_*.csv")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Validate hypothetical ideal Yaw scenarios.")
    parser.add_argument("--output-dir", type=Path,
                        default=ROOT / "chat_outputs" / "dynamics_model" / "validation",
                        help="Generated JSON/CSV directory (default: ignored chat_outputs).")
    run(parser.parse_args().output_dir)
