import unittest

from nightwatch_behavior.behavior_utils import (
    clamp_dt, event_type_for, finite_float, is_still_speed,
    should_emit_event, stamp_to_sec)


class TestTimeHelpers(unittest.TestCase):

    def test_stamp_to_sec(self):
        self.assertAlmostEqual(stamp_to_sec(1, 500000000), 1.5)
        self.assertAlmostEqual(stamp_to_sec(0, 500000000), 0.5)
        self.assertIsNone(stamp_to_sec(0, 0))
        self.assertIsNone(stamp_to_sec(-1, 0))
        self.assertIsNone(stamp_to_sec(1, -1))
        self.assertIsNone(stamp_to_sec(float('nan'), 0))
        self.assertIsNone(stamp_to_sec(1, float('inf')))

    def test_clamp_dt_normal(self):
        self.assertAlmostEqual(clamp_dt(1.0, 1.1, 0.5), 0.1)
        self.assertAlmostEqual(clamp_dt(1.0, 1.4, 0.5), 0.4)

    def test_clamp_dt_bad_or_backwards(self):
        self.assertEqual(clamp_dt(1.0, 1.0, 0.5), 0.0)
        self.assertEqual(clamp_dt(1.0, 0.9, 0.5), 0.0)
        self.assertEqual(clamp_dt(None, 1.0, 0.5), 0.0)
        self.assertEqual(clamp_dt(1.0, float('nan'), 0.5), 0.0)
        self.assertEqual(clamp_dt(1.0, float('inf'), 0.5), 0.0)

    def test_clamp_dt_large_jump(self):
        self.assertAlmostEqual(clamp_dt(1.0, 11.0, 0.5), 0.5)
        self.assertEqual(clamp_dt(1.0, 11.0, 0.0), 0.0)
        self.assertEqual(clamp_dt(1.0, 11.0, -1.0), 0.0)
        self.assertEqual(clamp_dt(1.0, 11.0, float('nan')), 0.0)

    def test_finite_float(self):
        self.assertEqual(finite_float('1.5'), 1.5)
        self.assertIsNone(finite_float('abc'))
        self.assertIsNone(finite_float(None))
        self.assertIsNone(finite_float(float('nan')))
        self.assertIsNone(finite_float(float('inf')))


class TestStillSpeed(unittest.TestCase):

    def test_threshold_is_strict_lower(self):
        self.assertTrue(is_still_speed(0.05, 0.10))
        self.assertTrue(is_still_speed(0.0, 0.10))
        self.assertFalse(is_still_speed(0.10, 0.10))
        self.assertFalse(is_still_speed(0.11, 0.10))

    def test_bad_speed_is_not_still(self):
        self.assertFalse(is_still_speed(float('nan'), 0.10))
        self.assertFalse(is_still_speed(-0.1, 0.10))
        self.assertFalse(is_still_speed(0.05, float('nan')))
        self.assertFalse(is_still_speed(0.05, -1.0))


class TestEventHelpers(unittest.TestCase):

    def test_event_type_mapping(self):
        self.assertEqual(event_type_for('reversals'), 'wander')
        self.assertEqual(event_type_for('exit_dwell'), 'exit')
        self.assertEqual(event_type_for('cross_line'), 'cross_line')
        self.assertEqual(event_type_for('still'), 'still')
        self.assertEqual(event_type_for('normal'), 'wander')

    def test_dedup_window(self):
        window = {}
        key = (1, 'wander', 1)
        self.assertTrue(
            should_emit_event(window, key, 100.0, 1800.0))
        self.assertFalse(
            should_emit_event(window, key, 101.0, 1800.0))
        self.assertFalse(
            should_emit_event(window, key, 1899.9, 1800.0))
        self.assertTrue(
            should_emit_event(window, key, 1900.0, 1800.0))

    def test_dedup_key_contains_level_and_track(self):
        window = {}
        self.assertTrue(
            should_emit_event(window, (1, 'wander', 1), 100.0, 1800.0))
        self.assertTrue(
            should_emit_event(window, (1, 'wander', 2), 100.0, 1800.0))
        self.assertTrue(
            should_emit_event(window, (2, 'wander', 1), 100.0, 1800.0))
        self.assertTrue(
            should_emit_event(window, (1, 'exit', 1), 100.0, 1800.0))
        self.assertFalse(
            should_emit_event(window, (1, 'wander', 1), 101.0, 1800.0))

    def test_dedup_zero_window_allows_every_time(self):
        window = {}
        key = (1, 'wander', 1)
        self.assertTrue(should_emit_event(window, key, 1.0, 0.0))
        self.assertTrue(should_emit_event(window, key, 1.0, 0.0))

    def test_dedup_bad_time_fails_open_without_recording(self):
        window = {}
        key = (1, 'wander', 1)
        self.assertTrue(
            should_emit_event(window, key, float('nan'), 1800.0))
        self.assertNotIn(key, window)
        self.assertTrue(
            should_emit_event(window, key, 1.0, float('nan')))
        self.assertNotIn(key, window)
        self.assertTrue(
            should_emit_event(window, key, 1.0, 1800.0))
        self.assertIn(key, window)

    def test_dedup_clock_backwards_does_not_suppress(self):
        window = {}
        key = (1, 'wander', 1)
        self.assertTrue(should_emit_event(window, key, 100.0, 1800.0))
        self.assertTrue(should_emit_event(window, key, 50.0, 1800.0))


if __name__ == '__main__':
    unittest.main()
