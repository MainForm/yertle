"""Check aggregate current threshold and ideal linked-joint virtual work."""
import importlib.util
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS
from unittest.mock import patch
import sys
import unittest
import ast
import torch

managers = ModuleType('isaaclab.managers')
managers.SceneEntityCfg = lambda name: NS(name=name)
path = Path(__file__).resolve().parents[1] / 'estimated_current_reward.py'
spec = importlib.util.spec_from_file_location('estimated_current_reward_test', path)
mod = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {'isaaclab.managers': managers}):
    spec.loader.exec_module(mod)


class EstimatedCurrentTests(unittest.TestCase):
    def test_explicit_model_currents_and_thresholds(self):
        current = torch.tensor([[1., 2., 1., 1., 1., 1., 0., 0., 0., 2., 2., 2.],
                                [0.] * 12], dtype=torch.float64)
        env = NS(scene={'robot': NS(actuators={'legs': NS(motor_current_a=current)})})
        torch.testing.assert_close(mod.model_leg_current_sums(env),
                                   torch.tensor([[3., 4., 6., 0.], [0., 0., 0., 0.]], dtype=torch.float64))
        torch.testing.assert_close(mod.model_total_current_excess(env), torch.tensor([25., 0.], dtype=torch.float64))
        torch.testing.assert_close(mod.model_leg_current_excess(env), torch.tensor([10., 0.], dtype=torch.float64))
        torch.testing.assert_close(mod.model_low_total_current_reward(env), torch.tensor([0., 1.], dtype=torch.float64))

    def make_env(self, values):
        names = [f'{leg}_{kind}' for leg in mod.LEGS for kind in ('shoulder', 'thigh', 'shin')]
        return NS(scene={'robot': NS(joint_names=names, data=NS(applied_torque=torch.tensor(values, dtype=torch.float64)))})

    def test_threshold_and_quadratic_excess(self):
        env = self.make_env([[7,0,0] + [0]*9, [8,0,0] + [0]*9, [9,0,0] + [0]*9])
        torch.testing.assert_close(mod.estimated_total_current_excess(env, 1.0), torch.tensor([0.,1.,4.], dtype=torch.float64))

    def test_low_current_reward_is_linear_and_clamped(self):
        env = self.make_env([[value,0,0] + [0]*9 for value in (0, 3.5, 7, 8)])
        torch.testing.assert_close(mod.estimated_low_total_current_reward(env, 1.0),
                                   torch.tensor([1., .5, 0., 0.], dtype=torch.float64))
        with self.assertRaises(ValueError):
            mod.estimated_low_total_current_reward(env, 1.0, threshold_a=0)

    def test_linked_thigh_shin_motor_torques(self):
        env = self.make_env([[0,2,1] + [0]*9, [0,-2,-1] + [0]*9])
        torch.testing.assert_close(mod.estimated_motor_current_sum(env, 2.0), torch.tensor([4.,4.], dtype=torch.float64))

    def test_per_leg_excess_is_independent_and_summed(self):
        env = self.make_env([[3,0,0, 4,0,0, 5,0,0, 0,0,0], [0,2,1] + [0]*9])
        expected = torch.tensor([[3.,4.,5.,0.],[2.,0.,0.,0.]], dtype=torch.float64)
        torch.testing.assert_close(mod.estimated_leg_current_sums(env, 1.0), expected)
        torch.testing.assert_close(mod.estimated_leg_current_excess(env, 1.0), torch.tensor([5.,0.], dtype=torch.float64))
        torch.testing.assert_close(mod.estimated_motor_current_sum(env, 1.0), expected.sum(dim=1))

    def test_invalid_model_or_scale_rejected(self):
        env = self.make_env([[0]*12])
        for kwargs in ({'amp_per_nm':0}, {'amp_per_nm':1,'scale_a':0}, {'amp_per_nm':1,'threshold_a':-1}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                mod.estimated_total_current_excess(env, **kwargs)

    def test_registration_parameters(self):
        tree = ast.parse((path.parent / 'flat_env_cfg_reward.py').read_text(encoding='utf8'))
        configure = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'configure_rewards')
        low = next(n for n in configure.body if isinstance(n, ast.Assign) and
                   any(isinstance(t, ast.Attribute) and t.attr == 'estimated_low_total_current_reward' for t in n.targets))
        low_rewards = NS()
        low_ns = {'rewards': low_rewards, 'RewTerm': lambda **kw:NS(**kw), 'SceneEntityCfg': managers.SceneEntityCfg,
                  'estimated_low_total_current_reward': mod.estimated_low_total_current_reward}
        exec(compile(ast.Module(body=[low], type_ignores=[]), str(path), 'exec'), low_ns)
        self.assertEqual(low_rewards.estimated_low_total_current_reward.weight, .2)
        self.assertEqual(low_rewards.estimated_low_total_current_reward.params['threshold_a'], 7.)
        self.assertAlmostEqual(low_rewards.estimated_low_total_current_reward.params['amp_per_nm'], 2.5/(19.5*.0980665))
        assignment = next(n for n in configure.body if isinstance(n, ast.Assign) and
                          any(isinstance(t, ast.Attribute) and t.attr == 'estimated_total_current_excess' for t in n.targets))
        rewards = NS()
        ns = {'rewards': rewards, 'RewTerm': lambda **kw:NS(**kw), 'SceneEntityCfg': managers.SceneEntityCfg,
              'estimated_total_current_excess': mod.estimated_total_current_excess}
        exec(compile(ast.Module(body=[assignment],type_ignores=[]),str(path),'exec'),ns)
        term = rewards.estimated_total_current_excess
        self.assertEqual(term.weight, -.3)
        self.assertEqual(term.params['threshold_a'], 8.)
        self.assertAlmostEqual(term.params['amp_per_nm'], 2.5/(19.5*.0980665))
        leg = next(n for n in configure.body if isinstance(n, ast.Assign) and
                   any(isinstance(t, ast.Attribute) and t.attr == 'estimated_leg_current_excess' for t in n.targets))
        ns['estimated_leg_current_excess'] = mod.estimated_leg_current_excess
        exec(compile(ast.Module(body=[leg],type_ignores=[]),str(path),'exec'),ns)
        self.assertEqual(rewards.estimated_leg_current_excess.weight, -.3)
        self.assertEqual(rewards.estimated_leg_current_excess.params['threshold_a'], 3.)
        self.assertFalse(any(isinstance(t, ast.Attribute) and t.attr == 'estimated_total_current_severe_excess'
                             for n in configure.body if isinstance(n, ast.Assign) for t in n.targets))

if __name__ == '__main__':
    unittest.main()
