"""Independent closed-form and physical balance checks; hypothetical fixtures."""
from dataclasses import FrozenInstanceError
import math
import unittest

from Simulator.dynamics import AppliedTorques, InitialState, Parameters, YawPlant, MAX_TIME_US

P = Parameters(0.02, 0.001)  # Hypothetical numerical fixture, NOT hardware data.
S = InitialState(0.3, 0.4, -2.0)


def make(state=S, **kwargs):
    return YawPlant(P, state, run_id="hypothetical-test", **kwargs)


def physical_oracle(state, t, motor, external):
    # Integrate body torque impulse and absolute wheel torque impulse separately.
    body = state.body_yaw_rate_rad_s + (external-motor)*t/P.body_inertia_kg_m2
    absolute = (state.body_yaw_rate_rad_s + state.wheel_speed_relative_rad_s
                + motor*t/P.wheel_inertia_kg_m2)
    angle = state.body_yaw_continuous_rad + (
        state.body_yaw_rate_rad_s + body)*t/2
    return angle, body, absolute-body, absolute


class PhysicsTests(unittest.TestCase):
    def assert_scaled(self, actual, expected):
        self.assertTrue(math.isclose(actual, expected, rel_tol=2e-11, abs_tol=2e-12),
                        (actual, expected))

    def check_oracle(self, truth, initial, t, motor, external):
        expected = physical_oracle(initial, t, motor, external)
        for actual, value in zip((truth.body_yaw_continuous_rad,
                                 truth.body_yaw_rate_rad_s,
                                 truth.wheel_speed_relative_rad_s,
                                 truth.wheel_speed_absolute_rad_s), expected):
            self.assert_scaled(actual, value)

    def test_zero_torques_free_motion(self):
        p = make()
        self.check_oracle(p.step(1234567, AppliedTorques(0)), S, 1.234567, 0, 0)

    def test_motor_signs_and_absolute_relative_rates(self):
        initial = InitialState(0, 0, 0)
        for motor in (0.002, -0.002):
            with self.subTest(motor=motor):
                truth = make(initial).step(2_000_000, AppliedTorques(motor))
                self.assertLess(truth.body_yaw_rate_rad_s*motor, 0)
                self.assertGreater(truth.wheel_speed_absolute_rad_s*motor, 0)
                self.assertNotEqual(truth.wheel_speed_relative_rad_s,
                                    truth.wheel_speed_absolute_rad_s)
                self.check_oracle(truth, initial, 2, motor, 0)

    def test_internal_torque_conserves_momentum_through_reversals(self):
        p = make()
        h0 = p.snapshot().total_angular_momentum_kg_m2_rad_s
        for i in range(300):
            truth = p.step(10001, AppliedTorques(0.003 if i % 2 else -0.002))
            self.assert_scaled(truth.total_angular_momentum_kg_m2_rad_s, h0)

    def test_external_impulse_changes_total_momentum(self):
        for motor, external in ((0, 0.004), (0.002, -0.003), (-0.002, 0.003)):
            with self.subTest(motor=motor, external=external):
                p = make()
                h0 = p.snapshot().total_angular_momentum_kg_m2_rad_s
                truth = p.step(1_234_567, AppliedTorques(motor, external))
                self.assert_scaled(truth.total_angular_momentum_kg_m2_rad_s-h0,
                                   external*1.234567)
                self.check_oracle(truth, S, 1.234567, motor, external)

    def test_external_only_does_not_accelerate_absolute_wheel(self):
        p = make()
        initial_absolute = p.snapshot().wheel_speed_absolute_rad_s
        truth = p.step(1000000, AppliedTorques(0, 0.004))
        self.assert_scaled(truth.wheel_speed_absolute_rad_s, initial_absolute)
        self.assertNotEqual(truth.wheel_speed_relative_rad_s, S.wheel_speed_relative_rad_s)

    def test_input_boundaries_and_final_short_substeps(self):
        p = make()
        a = p.step(2501, AppliedTorques(0.002, 0.001))
        self.check_oracle(a, S, .002501, .002, .001)
        after_a = InitialState(a.body_yaw_continuous_rad, a.body_yaw_rate_rad_s,
                               a.wheel_speed_relative_rad_s)
        self.check_oracle(p.step(777, AppliedTorques(-.004, -.002)),
                          after_a, .000777, -.004, -.002)
        self.assertEqual(p.snapshot().simulation_time_us, 3278)

    def test_partition_equivalence(self):
        a, b = make(), make()
        torque = AppliedTorques(.002, -.001)
        a.step(12345, torque)
        for dt in (1000, 5000, 6345):
            b.step(dt, torque)
        for field in ("body_yaw_continuous_rad", "body_yaw_rate_rad_s",
                      "wheel_speed_relative_rad_s"):
            self.assert_scaled(getattr(a.snapshot(), field), getattr(b.snapshot(), field))

    def test_common_terminal_states_three_substeps(self):
        values = []
        for step in (1000, 500, 250):
            p = make(max_substep_us=step)
            truth = p.step(2_000_123, AppliedTorques(.002, -.001))
            self.check_oracle(truth, S, 2.000123, .002, -.001)
            values.append(truth)
        for truth in values[1:]:
            self.assert_scaled(truth.body_yaw_continuous_rad, values[0].body_yaw_continuous_rad)

    def test_wrap_endpoints_and_continuous_angle(self):
        for angle, wrapped in ((math.pi, -math.pi), (-math.pi, -math.pi),
                               (3*math.pi, -math.pi), (0, 0)):
            truth = make(InitialState(angle, 0, 0)).snapshot()
            self.assertEqual(truth.body_yaw_wrapped_rad, wrapped)
            self.assertEqual(truth.body_yaw_continuous_rad, angle)
        p = make(InitialState(math.pi-.01, 1, 0))
        truth = p.step(20000, AppliedTorques(0))
        self.assertGreater(truth.body_yaw_continuous_rad, math.pi)
        self.assertLess(truth.body_yaw_wrapped_rad, 0)
        self.assert_scaled(truth.body_yaw_continuous_rad, math.pi+.01)
        for angle in (math.nextafter(math.pi, 0), math.nextafter(-math.pi, -math.inf),
                      -1e-16, 1e-16, 1e10):
            wrapped = make(InitialState(angle, 0, 0)).snapshot().body_yaw_wrapped_rad
            self.assertTrue(-math.pi <= wrapped < math.pi)


class LifecycleTests(unittest.TestCase):
    def test_snapshot_is_immutable_and_does_not_step(self):
        p = make()
        old = p.snapshot()
        self.assertEqual(old.simulation_time_us, 0)
        self.assertEqual(p.snapshot(), old)
        with self.assertRaises(FrozenInstanceError):
            old.epoch = 3
        p.step(1000, AppliedTorques(.001))
        self.assertEqual(old.simulation_time_us, 0)

    def test_reset_replay_and_instances(self):
        a, b = make(), make()
        b_before = b.snapshot()
        first = a.step(123456, AppliedTorques(.002))
        reset = a.reset(S, run_id="replay")
        self.assertEqual(reset.simulation_time_us, 0)
        self.assertEqual(reset.epoch, 1)
        replay = a.step(123456, AppliedTorques(.002))
        self.assertEqual(first.body_yaw_continuous_rad, replay.body_yaw_continuous_rad)
        self.assertEqual(first.wheel_speed_relative_rad_s, replay.wheel_speed_relative_rad_s)
        self.assertEqual(replay.run_id, "replay")
        self.assertEqual(b.snapshot(), b_before)
        a.reset(InitialState(0, 0, 0), run_id="third")
        self.assertEqual(a.snapshot().epoch, 2)

    def test_rejected_dt_and_inputs_preserve_advanced_state(self):
        p = make()
        before = p.step(1000, AppliedTorques(.001))
        for dt in (0, -1, True, 1.0, "1", None, MAX_TIME_US+1):
            with self.subTest(dt=dt), self.assertRaises((TypeError, ValueError)):
                p.step(dt, AppliedTorques(0))
            self.assertEqual(p.snapshot(), before)
        with self.assertRaises(TypeError):
            p.step(1000, None)
        self.assertEqual(p.snapshot(), before)

    def test_parameter_state_torque_validation(self):
        for value in (math.nan, math.inf, -math.inf, True, "1", None, 10**400):
            for factory in (lambda: Parameters(value, .001),
                            lambda: Parameters(.02, value),
                            lambda: InitialState(value, 0, 0),
                            lambda: InitialState(0, value, 0),
                            lambda: InitialState(0, 0, value),
                            lambda: AppliedTorques(value),
                            lambda: AppliedTorques(0, value)):
                with self.assertRaises((TypeError, ValueError)):
                    factory()
        for value in (0, -1):
            with self.assertRaises(ValueError):
                Parameters(value, .001)
            with self.assertRaises(ValueError):
                Parameters(.02, value)
        for value in (0, -1, True, 1.0, MAX_TIME_US+1):
            with self.assertRaises((TypeError, ValueError)):
                make(max_substep_us=value)

    def test_invalid_reset_is_atomic(self):
        p = make()
        before = p.step(1001, AppliedTorques(.002))
        for run_id in ("", " ", None, 3):
            with self.assertRaises(ValueError):
                p.reset(S, run_id=run_id)
            self.assertEqual(p.snapshot(), before)
        with self.assertRaises(TypeError):
            p.reset(None, run_id="new")
        self.assertEqual(p.snapshot(), before)

    def test_timestamp_uint64_boundary_and_overflow(self):
        p = make(InitialState(0, 0, 0), max_substep_us=MAX_TIME_US)
        truth = p.step(MAX_TIME_US, AppliedTorques(0))
        self.assertEqual(truth.simulation_time_us, MAX_TIME_US)
        with self.assertRaises(OverflowError):
            p.step(1, AppliedTorques(0))
        self.assertEqual(p.snapshot(), truth)

    def test_nonfinite_dynamics_and_late_failure_are_atomic(self):
        p = make()
        before = p.snapshot()
        with self.assertRaises(ValueError):
            p.step(1000, AppliedTorques(1e308))
        self.assertEqual(p.snapshot(), before)
        p = make(InitialState(0, 1e308, 0), max_substep_us=1000000)
        before = p.snapshot()
        with self.assertRaises(ValueError):
            p.step(3000000, AppliedTorques(0))
        self.assertEqual(p.snapshot(), before)


if __name__ == "__main__":
    unittest.main()
