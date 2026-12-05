"""Exercise the 20 ms F103-style actuator without an Isaac Sim app."""
import importlib.util
import math
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

import torch
from isaac_lab.motor_operating_range import MotorRawTransform
from isaac_lab.firmware_pid_torch import firmware_pid_step
from isaac_lab.motor_current_model import MotorCurrentModel


def load_actuator():
    actuators = types.ModuleType('isaaclab.actuators')
    actuators.IdealPDActuator = type('IdealPDActuator', (), {})
    actuators.IdealPDActuatorCfg = type('IdealPDActuatorCfg', (), {})
    utils = types.ModuleType('isaaclab.utils')
    utils.configclass = lambda cls: cls
    sim = types.ModuleType('isaaclab.sim')
    sim.SimulationContext = type('SimulationContext', (), {})
    isaaclab = types.ModuleType('isaaclab')
    isaaclab.__path__ = []
    path = Path(__file__).resolve().parents[1] / 'linked_motor_training.py'
    spec = importlib.util.spec_from_file_location('isaac_lab._hold_test', path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {'isaaclab': isaaclab, 'isaaclab.actuators': actuators, 'isaaclab.utils': utils, 'isaaclab.sim': sim}):
        spec.loader.exec_module(module)
    return module.LinkedMotorActuator


class LinkedMotorHoldTests(unittest.TestCase):
    def setUp(self):
        self.drive = object.__new__(load_actuator())
        self.drive.cfg = types.SimpleNamespace(control_decimation=20, control_period_s=0.020,
            motor_torque_limit=1.024, motor_speed_limit=4.6, kp_pwm=7., ki_pwm=3., kd_pwm=.13,
            integral_limit_pwm=100., duty_limit_pwm=1000.)
        self.drive.thigh = [1, 4, 7, 10]
        self.drive.shin = [2, 5, 8, 11]
        names = [f'{leg}_{part}' for leg in ('lf','rf','lb','rb') for part in ('shoulder','thigh','shin')]
        self.drive.raw_transform = MotorRawTransform(names)
        self.drive.computed_effort = torch.zeros(2, 12)
        self.drive.motor_effort = torch.zeros(2, 12)
        self.drive.motor_pwm = torch.zeros(2, 12)
        self.drive.current_model = MotorCurrentModel(device='cpu', dtype=torch.float32,
                                                    control_period_s=self.drive.cfg.control_period_s)
        self.drive.motor_current_a = torch.zeros(2, 12)
        self.drive.current_history = self.drive.current_model.new_history(self.drive.motor_current_a)
        self.drive._gait_schedule = None
        self.drive._initial_motor_phase = torch.tensor((.5, .5, .5, 0., 0., 0., 0., 0., 0., .5, .5, .5))
        self.drive.previous_goal_raw = torch.zeros(2, 12)
        self.drive.integral_pwm = torch.zeros(2, 12)
        self.drive.previous_raw = torch.zeros(2, 12)
        self.drive.pid_initialized = torch.zeros(2, 12, dtype=torch.bool)
        self.drive.pid_guard = torch.zeros(2, dtype=torch.bool)
        self.drive._base_integral = self.drive.integral_pwm.clone()
        self.drive._base_previous = self.drive.previous_raw.clone()
        self.drive._base_initialized = self.drive.pid_initialized.clone()
        self.drive._base_guard = self.drive.pid_guard.clone()
        self.drive._pid_last_step = torch.full((2,), -1, dtype=torch.long)
        self.drive._refresh_mask = torch.ones(2, dtype=torch.bool)
        self.drive._refresh_pending = True
        self.drive._sim = types.SimpleNamespace(current_time_step_index=0)
        self.drive._clock_origin = None
        self.drive._passive_resistance = None

    def step(self, goal, speed=0.0):
        action = types.SimpleNamespace(joint_positions=torch.full((2, 12), goal),
                                       joint_velocities=torch.zeros(2, 12),
                                       joint_efforts=torch.zeros(2, 12))
        self.drive.compute(action, torch.zeros(2, 12), torch.full((2, 12), speed))
        self.drive._sim.current_time_step_index += 1
        return self.drive.motor_effort.clone()

    def test_torque_is_held_for_twenty_physics_steps(self):
        first = self.step(0.02)
        for _ in range(19):
            torch.testing.assert_close(self.step(0.04), first)
        self.assertFalse(torch.equal(self.step(0.04), first))

    def test_passive_effort_is_sent_to_physics_without_changing_motor_effort(self):
        self.drive._passive_resistance = lambda effort, velocity, guarded: effort - 0.02 * velocity
        action = types.SimpleNamespace(joint_positions=torch.full((2, 12), 0.02),
                                       joint_velocities=None, joint_efforts=None)
        velocity = torch.ones(2, 12)
        self.drive.compute(action, torch.zeros_like(velocity), velocity)
        motor_velocity = velocity.clone()
        motor_velocity[:, self.drive.shin] *= 2
        torch.testing.assert_close(
            action.joint_efforts,
            self.drive.applied_effort - 0.02 * motor_velocity[:, self.drive.raw_transform.indices],
        )

    def test_zero_pwm_braking_replaces_fitted_torque_and_opposes_motion(self):
        model = self.drive.current_model
        speed = torch.tensor([[0., 1., -1., 1., -1., 0.] * 2])
        pwm = torch.tensor([[0., 0., 0., 50., -50., 50.] * 2])
        current = torch.ones_like(speed)
        baseline = current * 0.765 * pwm.sign()
        torch.testing.assert_close(model.motor_effort(current, pwm, speed), baseline)

        model.zero_pwm_brake_fraction = 1.0
        torque = model.motor_effort(current, pwm, speed)
        expected_brake = -0.765 * (6.8 / 3000) * model.pwm_per_rad_s * speed
        torch.testing.assert_close(torque, torch.where(pwm == 0, expected_brake, baseline))
        self.assertTrue(torch.all(torque[pwm == 0] * speed[pwm == 0] <= 0))

    def test_active_brake_applies_at_nonzero_and_zero_pwm(self):
        model = MotorCurrentModel(device="cpu", dtype=torch.float32, control_period_s=.020,
                                  active_brake_nm_s_rad_by_motor=(.1, .2, .3) * 4)
        speed = torch.tensor([[1., -1., 1.] * 4])
        pwm = torch.tensor([[50., -50., 0.] * 4])
        current = torch.ones_like(speed)
        expected = torch.tensor([[.665, -.565, -.3] * 4])
        torch.testing.assert_close(model.motor_effort(current, pwm, speed), expected)

    def test_default_active_brake_coefficients(self):
        actuators = types.ModuleType('isaaclab.actuators')
        actuators.IdealPDActuator = type('IdealPDActuator', (), {})
        actuators.IdealPDActuatorCfg = type('IdealPDActuatorCfg', (), {})
        utils = types.ModuleType('isaaclab.utils')
        utils.configclass = lambda cls: cls
        sim = types.ModuleType('isaaclab.sim')
        sim.SimulationContext = type('SimulationContext', (), {})
        isaaclab = types.ModuleType('isaaclab')
        isaaclab.__path__ = []
        path = Path(__file__).resolve().parents[1] / 'linked_motor_training.py'
        spec = importlib.util.spec_from_file_location('isaac_lab._hold_cfg_test', path)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {'isaaclab': isaaclab, 'isaaclab.actuators': actuators, 'isaaclab.utils': utils, 'isaaclab.sim': sim}):
            spec.loader.exec_module(module)
        self.assertEqual(module.LinkedMotorActuatorCfg.active_brake_nm_s_rad, (0.290, 0.250, 0.145))

    def test_first_step_predicts_current_then_converts_it_to_torque(self):
        with patch.object(self.drive.current_model, "predict", wraps=self.drive.current_model.predict) as predict:
            effort = self.step(0.02)
        ids = self.drive.raw_transform.indices
        values = predict.call_args.kwargs
        pwm = self.drive.motor_pwm[:, ids]
        current = self.drive.motor_current_a
        self.assertTrue(torch.any(current > 0))
        torch.testing.assert_close(values['pwm'], pwm * self.drive.raw_transform.signs)
        torch.testing.assert_close(effort[:, ids], current * 0.765 * pwm.sign())

    def test_partial_reset_updates_only_reset_environment(self):
        first = self.step(0.02)
        saved = self.drive.motor_current_a[1].clone()
        history = {name: value[1].clone() for name, value in self.drive.current_history.items()}
        self.drive.reset(torch.tensor([0]))
        self.assertEqual(self.drive.motor_current_a[0].abs().max().item(), 0.0)
        self.assertEqual(self.drive.previous_goal_raw[0].abs().max().item(), 0.0)
        updated = self.step(0.04)
        self.assertFalse(torch.equal(updated[0], first[0]))
        torch.testing.assert_close(updated[1], first[1])
        torch.testing.assert_close(self.drive.motor_current_a[1], saved)
        self.assertTrue(self.drive.pid_initialized[0].all())
        self.assertTrue(self.drive.current_history['age_ms'][0, 1:].isinf().all())
        for name, value in self.drive.current_history.items():
            torch.testing.assert_close(value[1], history[name])

    def test_held_drive_direction_and_speed_cutoff(self):
        held_torque = self.step(0.02)
        held_pwm = self.drive.motor_pwm.clone()
        held_current = self.drive.motor_current_a.clone()
        torch.testing.assert_close(self.step(0.02, speed=1), held_torque)
        torch.testing.assert_close(self.step(0.02, speed=10), held_torque.clamp_max(0))
        torch.testing.assert_close(self.drive.motor_pwm, held_pwm)
        torch.testing.assert_close(self.drive.motor_current_a, held_current)

    def test_peak_correction_uses_travel_partial_strength_and_elapsed_time(self):
        model = self.drive.current_model
        model.coefficients.zero_()
        position = torch.full((2, 12), 2048.0)
        history = model.new_history(position)
        update = torch.ones((2, 1), dtype=torch.bool)
        pwm = torch.full_like(position, 234.0)
        error = torch.full_like(position, 160.0)
        zero = torch.zeros_like(position)

        def predict(elapsed_ms):
            return model.predict(
                history, position=position, error=error, speed=zero, pwm=pwm, goal_change=zero,
                applied_pwm=pwm, previous_integral=zero, elapsed_ms=torch.full((2, 1), elapsed_ms),
                leg_phase=zero, duty_factor=0.6, previous_a=zero, update=update,
            )

        def expected(qualified_ms):
            progress = .06 + .94 * min(qualified_ms / 250, 1)
            return torch.full_like(position, 1.25 * math.expm1(progress) / math.expm1(1))

        for elapsed_ms in (20.0, 5.0, 20.0, 20.0):
            torch.testing.assert_close(predict(elapsed_ms), zero)
        torch.testing.assert_close(predict(20.0), expected(0))
        torch.testing.assert_close(predict(20.0), expected(20))
        for _ in range(12):
            result = predict(20.0)
        torch.testing.assert_close(result, expected(250))
        pwm.neg_()
        torch.testing.assert_close(predict(20.0), expected(0))
        error.zero_()
        torch.testing.assert_close(predict(20.0), zero)

    def test_extra_nonphysics_write_does_not_shift_or_double_integrate(self):
        self.step(0.02)
        first_i = self.drive.integral_pwm.clone()
        first_current = self.drive.motor_current_a.clone()
        first_history = {name: value.clone() for name, value in self.drive.current_history.items()}
        self.drive._sim.current_time_step_index -= 1
        self.step(0.02)
        torch.testing.assert_close(self.drive.integral_pwm, first_i)
        torch.testing.assert_close(self.drive.motor_current_a, first_current)
        for name, value in self.drive.current_history.items():
            torch.testing.assert_close(value, first_history[name])
        held = self.drive.motor_effort.clone()
        for _ in range(19):
            torch.testing.assert_close(self.step(0.04), held)
        with patch.object(self.drive.current_model, "predict", wraps=self.drive.current_model.predict) as predict:
            self.assertFalse(torch.equal(self.step(0.04), held))
        predicted_from = predict.call_args.kwargs
        torch.testing.assert_close(predicted_from['previous_a'], first_current)
        delta = (self.drive.raw_transform(torch.full((2, 12), 0.04)).round()
                 - self.drive.raw_transform(torch.full((2, 12), 0.02)).round())
        torch.testing.assert_close(predicted_from['goal_change'], delta)

    def test_nonzero_simulator_start_aligns_to_first_action(self):
        self.drive._sim.current_time_step_index = 2
        first = self.step(0.02)
        for _ in range(19):
            torch.testing.assert_close(self.step(0.04), first)
        self.assertFalse(torch.equal(self.step(0.04), first))

    def test_invalid_raw_position_stops_only_affected_env_until_reset(self):
        action = types.SimpleNamespace(joint_positions=torch.zeros(2, 12),
                                       joint_velocities=torch.zeros(2, 12),
                                       joint_efforts=torch.zeros(2, 12))
        action.joint_positions[0] = 100.0
        self.drive.compute(action, torch.zeros(2, 12), torch.zeros(2, 12))
        self.assertTrue(self.drive.pid_guard[0].item())
        self.assertFalse(self.drive.pid_guard[1].item())
        self.assertEqual(self.drive.motor_effort[0].abs().max().item(), 0.0)
        self.drive.reset(torch.tensor([0]))
        self.assertFalse(self.drive.pid_guard[0].item())

    def test_calibrated_sides_and_coupled_shin_drive_direction(self):
        goal = torch.zeros(2, 12)
        goal[:, [0, 3, 6, 9]] = 0.02
        goal[:, self.drive.thigh] = 0.02
        goal[:, self.drive.shin] = -0.02  # linked shin motor target remains fixed
        action = types.SimpleNamespace(joint_positions=goal, joint_velocities=torch.zeros(2, 12),
                                       joint_efforts=torch.zeros(2, 12))
        self.drive.compute(action, torch.zeros(2, 12), torch.zeros(2, 12))
        self.assertTrue(torch.all(self.drive.motor_effort[:, [0, 3, 6, 9]] > 0))
        self.assertTrue(torch.all(self.drive.motor_effort[:, self.drive.thigh] > 0))
        torch.testing.assert_close(self.drive.motor_effort[:, self.drive.shin], torch.zeros(2, 4))


class FirmwarePidTests(unittest.TestCase):
    def test_integral_limit_antiwindup_unwind_and_first_derivative(self):
        def step(goal, measured, previous, integral, initialized=True):
            x = lambda v: torch.tensor([[v]], dtype=torch.float32)
            return firmware_pid_step(x(goal), x(measured), x(previous), x(integral),
                                     torch.tensor([[initialized]]), .02)
        pwm, integral, _ = step(2010, 2000, 1900, 0, False)
        self.assertEqual(pwm.item(), 71)
        self.assertAlmostEqual(integral.item(), .6, places=5)
        _, integral, _ = step(4000, 2000, 2000, 10)
        self.assertEqual(integral.item(), 10)  # stop integrating into saturation
        _, integral, _ = step(2010, 2000, 2000, 99.9)
        self.assertEqual(integral.item(), 100)
        _, integral, _ = step(1990, 2000, 2000, 100)
        self.assertLess(integral.item(), 100)


if __name__ == '__main__':
    unittest.main()
