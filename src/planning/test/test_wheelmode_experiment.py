"""离线校验实验速度包络及停止互锁；不导入 ROS，不连接机器人。"""
import importlib.util
import math
from pathlib import Path
import sys
import unittest

path = Path(__file__).resolve().parents[1] / 'tools/wheelmode_experiment.py'
spec = importlib.util.spec_from_file_location('wheelmode_experiment', path)
experiment = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = experiment
spec.loader.exec_module(experiment)


class WheelmodeExperimentTest(unittest.TestCase):
    limits = dict(max_speed=1., max_yaw_rate=.8, acceleration=.15, deceleration=.30,
                  angular_acceleration=.30, angular_deceleration=.50)

    def test_all_profiles_respect_configured_limits_and_end_at_zero(self):
        # 检查完整分段的斜率和总位移，不能只验证最终速度。
        for profile in ('speed', 'acceleration', 'rotation', 'steady'):
            stages = experiment.plan(profile, self.limits)
            distance = angle = 0.
            previous_v = previous_w = 0.
            for stage in stages:
                self.assertGreater(stage.duration, 0.)
                self.assertEqual((stage.start_v, stage.start_w), (previous_v, previous_w))
                a = (stage.end_v-stage.start_v)/stage.duration
                alpha = (stage.end_w-stage.start_w)/stage.duration
                self.assertLessEqual(a, self.limits['acceleration']+1e-9)
                self.assertGreaterEqual(a, -self.limits['deceleration']-1e-9)
                self.assertLessEqual(alpha, self.limits['angular_acceleration']+1e-9)
                self.assertGreaterEqual(alpha, -self.limits['angular_deceleration']-1e-9)
                self.assertLessEqual(max(stage.start_v, stage.end_v), .2)
                self.assertLessEqual(max(stage.start_w, stage.end_w), .2)
                distance += .5*(stage.start_v+stage.end_v)*stage.duration
                angle += .5*(stage.start_w+stage.end_w)*stage.duration
                previous_v, previous_w = stage.end_v, stage.end_w
            self.assertLess(distance, 1.8)
            self.assertLess(angle, 1.5)
            self.assertEqual(experiment.command_at(stages, 10000), ('complete', 0., 0.))

    def test_invalid_or_too_small_hard_limits_fail_before_motion(self):
        for value in (0., -1., math.nan, True):
            with self.assertRaises(ValueError):
                experiment.plan('speed', {**self.limits, 'acceleration': value})
        with self.assertRaises(ValueError):
            experiment.plan('speed', {**self.limits, 'max_speed': .1})

    def test_long_hold_rejects_higher_speed_or_acceleration(self):
        # 第二组只降低爬升斜率并延长观测，拒绝悄悄抬高实车实验包络。
        stages = experiment.plan('steady', self.limits, .15, .05)
        ramp = next(s for s in stages if s.name.endswith('_ramp'))
        hold = next(s for s in stages if s.name.endswith('_hold'))
        self.assertAlmostEqual(ramp.duration, 3.)
        self.assertEqual(hold.duration, 6.)
        for speed, acceleration in ((.21, .05), (.15, .16), (.15, 0.)):
            with self.assertRaises(ValueError):
                experiment.plan('steady', self.limits, speed, acceleration)
        # 用户追加的 0.20 m/s、0.05 m/s² 单组仍须完整落在 1.8 m 限制内。
        higher = experiment.plan('steady', self.limits, .20, .05)
        distance = sum(.5*(s.start_v+s.end_v)*s.duration for s in higher)
        self.assertAlmostEqual(distance, 5./3.)
        self.assertLess(distance, 1.8)

    def state(self):
        # 所有采样时刻一致的新鲜静止反馈；下列测试只修改单一故障条件。
        return dict(joy_time=10., odom_time=10., wheels_time=10., bridge_time=10.,
                    wheel_valid=True, navigation_enabled=False, position=[0., 0., 0.],
                    yaw=0., wheel_v=0., odom_w=0., bridge_v=0., bridge_w=0.)

    def test_fresh_feedback_passes_and_each_fault_stops(self):
        state = self.state()
        self.assertEqual(experiment.abort_reason(10., state, [0., 0., 0.], 'speed'), '')
        for field, value in (('b_pressed', True), ('navigation_enabled', True),
                             ('wheel_valid', False), ('wheel_v', .51), ('odom_w', .81),
                             ('bridge_v', math.nan), ('position', [1.81, 0., 0.]), ('yaw', .31)):
            with self.subTest(field=field):
                self.assertTrue(experiment.abort_reason(10., {**state, field: value}, [0., 0., 0.], 'speed'))
        for topic in ('joy', 'odom', 'wheels', 'bridge'):
            for value in (0., 11.):
                self.assertTrue(experiment.abort_reason(10., {**state, topic+'_time': value}, None, 'speed'))

    def test_rotation_has_independent_translation_and_angle_bounds(self):
        state = self.state()
        self.assertTrue(experiment.abort_reason(10., {**state, 'position': [.21, 0., 0.]}, [0., 0., 0.], 'rotation'))
        self.assertTrue(experiment.abort_reason(10., {**state, 'yaw': 1.51}, [0., 0., 0.], 'rotation'))


if __name__ == '__main__':
    unittest.main()
