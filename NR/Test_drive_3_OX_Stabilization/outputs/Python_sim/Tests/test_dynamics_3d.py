"""Independent analytic, invariant and convergence checks of the 3D plant."""
import dataclasses
import math
import unittest
from unittest.mock import patch

from Simulator.dynamics import three_axis as model
from Simulator.dynamics.three_axis import (
    AppliedTorques3D, InitialState3D, Parameters3D, ThreeWheelPlant,
    euler_from_quaternion, inverse_rotate_vector, motor_torques_for_body,
    quaternion_from_euler, rotate_vector,
)
from Simulator.dynamics.yaw import AppliedTorques, InitialState, Parameters, YawPlant


def magnitude(vector):
    return math.sqrt(sum(value*value for value in vector))


def distance(a, b):
    return magnitude(tuple(x-y for x, y in zip(a, b)))


class RotationTests(unittest.TestCase):
    def assertVectorClose(self, actual, expected, tolerance=1e-12):
        self.assertLessEqual(distance(actual, expected), tolerance, (actual, expected))

    def test_positive_yaw_rotates_body_forward_to_world_left(self):
        q = quaternion_from_euler(0, 0, math.pi/2)
        self.assertVectorClose(rotate_vector(q, (1, 0, 0)), (0, 1, 0))

    def test_positive_pitch_rotates_body_forward_towards_negative_world_z(self):
        self.assertVectorClose(rotate_vector(quaternion_from_euler(0, math.pi/2, 0),
                                            (1, 0, 0)), (0, 0, -1))

    def test_positive_roll_rotates_body_left_towards_world_up(self):
        self.assertVectorClose(rotate_vector(quaternion_from_euler(math.pi/2, 0, 0),
                                            (0, 1, 0)), (0, 0, 1))

    def test_general_rotation_inverse_preserves_vector_and_norm(self):
        q = quaternion_from_euler(.6, -.8, 1.2)
        vector = (.3, -2.4, .7)
        rotated = rotate_vector(q, vector)
        self.assertAlmostEqual(magnitude(rotated), magnitude(vector), places=12)
        self.assertVectorClose(inverse_rotate_vector(q, rotated), vector)
        self.assertVectorClose(rotate_vector(tuple(-v for v in q), vector), rotated)
        self.assertVectorClose(euler_from_quaternion(q), (.6, -.8, 1.2))

    def test_gimbal_display_boundary_does_not_break_quaternion_state(self):
        for pitch in (-math.pi/2, math.pi/2):
            q = quaternion_from_euler(.2, pitch, .4)
            self.assertTrue(all(math.isfinite(value) for value in euler_from_quaternion(q)))
            plant = ThreeWheelPlant(Parameters3D.hypothetical_orthogonal(),
                InitialState3D(q, (0, .1, 0)), run_id="pole")
            truth = plant.step(2000, AppliedTorques3D())
            self.assertAlmostEqual(magnitude(truth.quaternion_wxyz), 1, places=14)

    def test_invalid_rotation_inputs(self):
        for q in ((0, 0, 0, 0), (2, 0, 0, 0), (1, 0, 0), (True, 0, 0, 0),
                  (math.nan, 0, 0, 0)):
            with self.subTest(q=q), self.assertRaises((TypeError, ValueError)):
                rotate_vector(q, (1, 0, 0))


class ThreeWheelDynamicsTests(unittest.TestCase):
    def setUp(self):
        self.parameters = Parameters3D.hypothetical_orthogonal()

    def plant(self, state=None, step=1000, parameters=None):
        return ThreeWheelPlant(parameters or self.parameters,
            state or InitialState3D(), run_id="fixture-not-hardware", max_substep_us=step)

    def test_each_axis_reduces_to_the_independent_single_axis_solution(self):
        for axis in range(3):
            with self.subTest(axis=axis):
                omega, wheel = [0.0]*3, [0.0]*3
                omega[axis], wheel[axis] = .3, -.5
                plant = self.plant(InitialState3D(body_rate_rad_s=tuple(omega),
                                      wheel_speed_relative_rad_s=tuple(wheel)))
                inertia = self.parameters.effective_inertia_kg_m2[axis][axis]
                scalar = YawPlant(Parameters(inertia, .001), InitialState(0, .3, -.5),
                                   run_id="scalar-oracle")
                motor, external = [0.0]*3, [0.0]*3
                motor[axis], external[axis] = .001, -.0002
                actual = plant.step(400000, AppliedTorques3D(tuple(motor), tuple(external)))
                expected = scalar.step(400000, AppliedTorques(.001, -.0002))
                # Independently derived constant acceleration, not just scalar-code parity.
                alpha = (-.0002-.001)/inertia
                self.assertAlmostEqual(actual.body_rate_rad_s[axis], .3+alpha*.4, places=12)
                self.assertAlmostEqual(actual.wheel_speed_relative_rad_s[axis],
                                        -.5+(.001/.001-alpha)*.4, places=12)
                angle = (actual.roll_rad, actual.pitch_rad, actual.yaw_rad)[axis]
                self.assertAlmostEqual(angle, .3*.4+.5*alpha*.4**2, places=11)
                self.assertAlmostEqual(actual.body_rate_rad_s[axis], expected.body_yaw_rate_rad_s,
                                       places=12)
                self.assertAlmostEqual(actual.wheel_speed_absolute_rad_s[axis],
                                       expected.wheel_speed_absolute_rad_s, places=12)
                for other in set(range(3))-{axis}:
                    self.assertAlmostEqual(actual.body_rate_rad_s[other], 0, places=13)

    def test_internal_torques_conserve_world_momentum_with_general_attitude(self):
        state = InitialState3D(quaternion_from_euler(.4, -.3, .7), (.7, -.4, .5), (40, -25, 15))
        plant = self.plant(state)
        before = plant.snapshot()
        after = plant.step(1000000, AppliedTorques3D((.001, -.0007, .0012)))
        self.assertLess(distance(after.angular_momentum_world_kg_m2_rad_s,
                                 before.angular_momentum_world_kg_m2_rad_s), 2e-11)
        self.assertGreater(distance(after.angular_momentum_body_kg_m2_rad_s,
                                    before.angular_momentum_body_kg_m2_rad_s), 1e-4)
        self.assertAlmostEqual(magnitude(after.quaternion_wxyz), 1, places=14)

    def test_free_asymmetric_body_has_cross_axis_motion_and_conserves_energy(self):
        p = Parameters3D(((.021, .002, .001), (.002, .026, -.001), (.001, -.001, .031)),
                          (.001, .001, .001), self.parameters.wheel_axes_body)
        plant = self.plant(InitialState3D(body_rate_rad_s=(.7, -.4, .5),
                              wheel_speed_relative_rad_s=(40, -25, 15)), parameters=p)
        initial = plant.snapshot()
        final = plant.step(1000000, AppliedTorques3D())
        self.assertGreater(distance(initial.body_rate_rad_s, final.body_rate_rad_s), .01)
        self.assertLess(distance(initial.angular_momentum_world_kg_m2_rad_s,
                                 final.angular_momentum_world_kg_m2_rad_s), 2e-11)
        self.assertAlmostEqual(initial.rotational_energy_j, final.rotational_energy_j,
                               delta=2e-11)

    def test_constant_external_axis_torque_changes_momentum_by_impulse(self):
        plant = self.plant()
        truth = plant.step(750000, AppliedTorques3D((0, 0, .001), (0, 0, .003)))
        self.assertAlmostEqual(truth.angular_momentum_world_kg_m2_rad_s[2], .003*.75,
                               delta=1e-12)
        self.assertAlmostEqual(truth.body_rate_rad_s[2], (.003-.001)/.03*.75, places=12)

    def test_spherical_constant_body_rate_matches_axis_angle_solution(self):
        p = Parameters3D(((.021, 0, 0), (0, .021, 0), (0, 0, .021)),
                         (.001, .001, .001), self.parameters.wheel_axes_body)
        omega = (.4, -.5, .2)
        plant = self.plant(InitialState3D(body_rate_rad_s=omega), parameters=p)
        t = .8
        actual = plant.step(800000, AppliedTorques3D())
        speed = magnitude(omega)
        expected = (math.cos(speed*t/2), *(v/speed*math.sin(speed*t/2) for v in omega))
        self.assertLess(distance(actual.quaternion_wxyz, expected), 1e-12)
        self.assertLess(distance(actual.body_rate_rad_s, omega), 1e-12)

    def test_motor_work_uses_relative_speed_and_agrees_with_energy_change(self):
        plant = self.plant(InitialState3D(body_rate_rad_s=(.2, -.3, .1),
                              wheel_speed_relative_rad_s=(2, -3, 4)), step=500)
        initial_energy = plant.snapshot().rotational_energy_j
        torque = (.001, -.0007, .0012)
        work = 0.0
        previous = plant.snapshot()
        for _ in range(1000):
            current = plant.step(500, AppliedTorques3D(torque))
            work += sum(u*(a+b)/2 for u, a, b in zip(torque,
                       previous.wheel_speed_relative_rad_s,
                       current.wheel_speed_relative_rad_s))*.0005
            previous = current
        self.assertAlmostEqual(previous.rotational_energy_j-initial_energy, work, delta=2e-10)

    def test_nonlinear_step_refinement(self):
        state = InitialState3D(quaternion_from_euler(.2, -.4, .3), (7, 11, 5), (80, -60, 100))
        outcomes = []
        for step in (1000, 500, 250, 125):
            truth = self.plant(state, step=step).step(200000, AppliedTorques3D())
            outcomes.append(truth.quaternion_wxyz+truth.body_rate_rad_s)
        errors = [distance(result, outcomes[-1]) for result in outcomes[:-1]]
        self.assertGreater(errors[0], 1e-12)
        self.assertGreater(errors[0]/errors[1], 10)
        self.assertGreater(errors[1]/errors[2], 10)
        self.assertLess(errors[0]/errors[1], 24)
        self.assertLess(errors[1]/errors[2], 28)

    def test_reset_replay_instances_and_snapshot_reads(self):
        state = InitialState3D(quaternion_from_euler(.1, .2, .3), (.2, .4, -.1), (1, 2, 3))
        first, second = self.plant(state), self.plant(state)
        before = second.snapshot()
        result = first.step(1501, AppliedTorques3D((.001, -.002, .003)))
        self.assertEqual(second.snapshot(), before)
        self.assertIs(second.snapshot(), before)
        reset = first.reset(state, run_id="new-run")
        self.assertEqual(reset.epoch, 1)
        self.assertEqual(reset.simulation_time_us, 0)
        replay = first.step(1501, AppliedTorques3D((.001, -.002, .003)))
        self.assertEqual(replay.quaternion_wxyz, result.quaternion_wxyz)
        self.assertEqual(replay.body_rate_rad_s, result.body_rate_rad_s)
        self.assertEqual(replay.wheel_speed_relative_rad_s, result.wheel_speed_relative_rad_s)
        with self.assertRaises(dataclasses.FrozenInstanceError):
            before.epoch = 9

    def test_bad_calls_leave_state_time_and_epoch_unchanged(self):
        plant = self.plant()
        before = plant.snapshot()
        for dt in (0, -1, 1.0, True, 1 << 64):
            with self.subTest(dt=dt), self.assertRaises((TypeError, ValueError)):
                plant.step(dt, AppliedTorques3D())
            self.assertIs(plant.snapshot(), before)
        with self.assertRaises((ValueError, OverflowError)):
            plant.step(1000, AppliedTorques3D((1e308, 0, 0)))
        self.assertIs(plant.snapshot(), before)
        with self.assertRaises(ValueError):
            plant.reset(InitialState3D(), run_id=" ")
        self.assertIs(plant.snapshot(), before)
        with patch.object(model, "MAX_TIME_US", 2000):
            plant.step(2000, AppliedTorques3D())
            current = plant.snapshot()
            with self.assertRaises(OverflowError):
                plant.step(1, AppliedTorques3D())
            self.assertIs(plant.snapshot(), current)

    def test_invalid_configuration_and_torques(self):
        valid = self.parameters
        invalid = [
            (((-1, 0, 0), (0, 1, 0), (0, 0, 1)), valid.wheel_inertias_kg_m2, valid.wheel_axes_body),
            (((1, .1, 0), (0, 1, 0), (0, 0, 1)), valid.wheel_inertias_kg_m2, valid.wheel_axes_body),
            (((.0005, 0, 0), (0, .026, 0), (0, 0, .031)), valid.wheel_inertias_kg_m2, valid.wheel_axes_body),
            (valid.locked_inertia_kg_m2, (0, .001, .001), valid.wheel_axes_body),
            (valid.locked_inertia_kg_m2, valid.wheel_inertias_kg_m2, ((1, 0, 0), (1, 0, 0), (0, 0, 1))),
            (valid.locked_inertia_kg_m2, valid.wheel_inertias_kg_m2, ((2, 0, 0), (0, 1, 0), (0, 0, 1))),
        ]
        for parameters in invalid:
            with self.subTest(parameters=parameters), self.assertRaises(ValueError):
                Parameters3D(*parameters)
        for value in ((0, 0, math.inf), (False, 0, 0), (0, 0), (math.nan, 0, 0)):
            with self.subTest(value=value), self.assertRaises((TypeError, ValueError)):
                AppliedTorques3D(value)

    def test_arbitrary_full_rank_mounting_allocation(self):
        s = math.sqrt(.5)
        axes = ((1, 0, 0), (s, s, 0), (0, 0, -1))
        parameters = Parameters3D(((.1, .002, 0), (.002, .12, 0), (0, 0, .14)),
                                   (.001, .002, .0015), axes)
        demand = (.001, -.003, .002)
        motors = motor_torques_for_body(parameters, demand)
        reaction = tuple(-sum(axis[i]*torque for axis, torque in zip(axes, motors))
                         for i in range(3))
        self.assertLess(distance(reaction, demand), 1e-14)
        plant = self.plant(parameters=parameters)
        truth = plant.step(300000, AppliedTorques3D(motors))
        self.assertLess(magnitude(truth.angular_momentum_world_kg_m2_rad_s), 1e-10)


if __name__ == "__main__":
    unittest.main()
