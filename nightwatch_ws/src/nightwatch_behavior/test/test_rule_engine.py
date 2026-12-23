import math
import unittest
from pathlib import Path

import yaml

from nightwatch_behavior.rule_engine import (
    ReversalCounter, count_reversals, level_of)


PKG_ROOT = Path(__file__).resolve().parents[1]
RULES_PATH = PKG_ROOT / 'config' / 'rules.yaml'


def load_rules():
    with open(RULES_PATH, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def make_samples(n_reversals, start=10.0, leg_seconds=6.0, speed=1.0,
                 dt=0.1, noise_amp=0.0, noise_hz=1.3):
    """合成 n 次方向反转的轨迹；最后一段用来确认第 n 次反转。"""
    samples = []
    t = 0.0
    s = start
    direction = 1.0
    steps = int(round(leg_seconds / dt))
    for _ in range(n_reversals + 1):
        for _ in range(steps):
            noise = noise_amp * math.sin(2 * math.pi * noise_hz * t)
            samples.append((t, s + noise))
            t += dt
            s += direction * speed * dt
        direction = -direction
    return samples


class TestReversalCounter(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.cfg = load_rules()['rules']
        cls.params = load_rules()['params']

    def test_straight_line_has_zero_reversals(self):
        samples = [(i * 0.1, 3.0 + i * 0.1) for i in range(100)]
        self.assertEqual(count_reversals(samples, self.params), 0)

    def test_one_reversal(self):
        self.assertEqual(
            count_reversals(make_samples(1), self.params), 1)

    def test_eleven_reversals(self):
        self.assertEqual(
            count_reversals(make_samples(11), self.params), 11)

    def test_five_and_ten_reversals(self):
        self.assertEqual(count_reversals(make_samples(5), self.params), 5)
        self.assertEqual(count_reversals(make_samples(10), self.params), 10)

    def test_small_noise_still_counts_eleven(self):
        samples = make_samples(11, noise_amp=0.2)
        self.assertEqual(count_reversals(samples, self.params), 11)

    def test_low_amplitude_wiggle_is_ignored(self):
        samples = []
        for i in range(600):
            t = i * 0.1
            # 峰峰值 0.8 m 的小幅往复，不应触发 1 m 的折返门限
            s = 5.0 + 0.4 * math.sin(2 * math.pi * 0.5 * t)
            samples.append((t, s))
        self.assertEqual(count_reversals(samples, self.params), 0)

    def test_high_frequency_noise_is_filtered(self):
        samples = [
            (t, s + 0.6 * math.sin(2 * math.pi * 2.0 * t))
            for t, s in make_samples(1)
        ]
        self.assertEqual(count_reversals(samples, self.params), 1)

    def test_incremental_counter_matches_offline_wrapper(self):
        samples = make_samples(5)
        counter = ReversalCounter(self.params)
        for t, s in samples:
            counter.add(t, s)
        self.assertEqual(counter.count, count_reversals(samples, self.params))

    def test_bad_timestamps_do_not_break_state(self):
        counter = ReversalCounter(self.params)
        counter.add(0.0, 10.0)
        counter.add(0.0, 12.0)      # 重复时间，忽略
        counter.add(-1.0, 12.0)     # 倒退时间，忽略
        counter.add(float('nan'), 12.0)
        counter.add(1.0, 12.0)
        self.assertEqual(counter.count, 0)

    def test_legacy_s_sequence_still_accepted(self):
        self.assertEqual(
            count_reversals([3.0 + i * 0.1 for i in range(100)],
                            self.params),
            0)

    def test_rules_yaml_has_required_params(self):
        for key in ('corridor_filter_window', 'reversal_min_amp',
                    'reversal_min_gap', 'room_max_dist', 'still_speed',
                    'track_timeout', 'eval_dt_max'):
            self.assertIn(key, self.params)
        self.assertIn('alert_dedup_window', load_rules())
        self.assertGreater(load_rules()['alert_dedup_window'], 0.0)


class TestLevelOf(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.cfg = load_rules()['rules']

    def level(self, reversals=0, exit_dwell=0.0, still_time=0.0,
              in_rest=False, crossed=False):
        return level_of(reversals, exit_dwell, still_time, in_rest,
                        crossed, self.cfg)

    def test_reversal_levels(self):
        self.assertEqual(self.level(0), (0, 'normal'))
        self.assertEqual(self.level(1), (0, 'normal'))
        self.assertEqual(self.level(2), (1, 'reversals'))
        self.assertEqual(self.level(4), (1, 'reversals'))
        self.assertEqual(self.level(5), (2, 'reversals'))
        self.assertEqual(self.level(11), (2, 'reversals'))

    def test_exit_dwell_levels(self):
        self.assertEqual(self.level(exit_dwell=19.9), (0, 'normal'))
        self.assertEqual(self.level(exit_dwell=20.0), (2, 'exit_dwell'))
        self.assertEqual(self.level(exit_dwell=59.9), (2, 'exit_dwell'))
        self.assertEqual(self.level(exit_dwell=60.0), (3, 'exit_dwell'))

    def test_still_levels(self):
        self.assertEqual(self.level(still_time=179.0), (0, 'normal'))
        self.assertEqual(self.level(still_time=180.0), (2, 'still'))
        self.assertEqual(self.level(still_time=180.0, in_rest=True),
                         (0, 'normal'))

    def test_cross_line_priority(self):
        self.assertEqual(self.level(crossed=True), (3, 'cross_line'))
        self.assertEqual(self.level(reversals=11, exit_dwell=60.0,
                                    crossed=True), (3, 'cross_line'))

    def test_priority_when_multiple_conditions_match(self):
        self.assertEqual(self.level(reversals=5, exit_dwell=20.0),
                         (2, 'exit_dwell'))
        self.assertEqual(self.level(reversals=5, still_time=180.0),
                         (2, 'reversals'))
        self.assertEqual(self.level(exit_dwell=60.0, still_time=180.0),
                         (3, 'exit_dwell'))


if __name__ == '__main__':
    unittest.main()
