import math
import unittest

from nightwatch_patrol.patrol_logic import (
    STATE_HOLD, STATE_IDLE, STATE_NAMES, STATE_OBSERVE, STATE_PATROL,
    nearest_track_distance, state_after, waypoints_from_arrays)


class TestWaypoints(unittest.TestCase):

    def test_basic(self):
        pts = waypoints_from_arrays([0, 1.5], [2, 3], [0.0, 1.57])
        self.assertEqual(pts, [(0.0, 2.0, 0.0), (1.5, 3.0, 1.57)])

    def test_length_mismatch_truncates(self):
        pts = waypoints_from_arrays([0, 1, 2], [0, 1], [0, 1, 2])
        self.assertEqual(len(pts), 2)

    def test_empty(self):
        self.assertEqual(waypoints_from_arrays([], [], []), [])


class TestDistance(unittest.TestCase):

    def test_nearest(self):
        self.assertAlmostEqual(
            nearest_track_distance((0.0, 0.0), [(3, 4), (1, 0)]), 1.0)

    def test_no_tracks(self):
        self.assertIsNone(nearest_track_distance((0.0, 0.0), []))

    def test_unknown_robot_pose(self):
        self.assertIsNone(nearest_track_distance(None, [(1, 2)]))

    def test_single_track(self):
        self.assertAlmostEqual(
            nearest_track_distance((0.0, 0.0), [(3.0, 4.0)]), 5.0)


class TestStateMachine(unittest.TestCase):

    def st(self, **kw):
        current = kw.pop('current', STATE_PATROL)
        base = dict(nav_ready=True, near_person=False, max_level=0,
                    person_gone_for=99.0, l3_gone_for=99.0)
        base.update(kw)
        return state_after(current, **base)

    def test_idle_when_nav_not_ready(self):
        self.assertEqual(self.st(nav_ready=False), STATE_IDLE)

    def test_patrol_when_idle_and_nav_ready(self):
        self.assertEqual(
            state_after(STATE_IDLE, True, False, 0, 99.0, 99.0),
            STATE_PATROL)

    def test_l3_forces_hold(self):
        self.assertEqual(self.st(max_level=3), STATE_HOLD)

    def test_hold_grace_keeps_holding(self):
        self.assertEqual(
            state_after(STATE_HOLD, True, False, 0, 99.0, 1.0, hold_grace=2.0),
            STATE_HOLD)

    def test_hold_releases_after_grace(self):
        self.assertEqual(
            state_after(STATE_HOLD, True, False, 0, 99.0, 2.0, hold_grace=2.0),
            STATE_PATROL)

    def test_person_triggers_observe(self):
        self.assertEqual(self.st(near_person=True), STATE_OBSERVE)

    def test_observe_grace_holds_observe(self):
        self.assertEqual(
            state_after(STATE_OBSERVE, True, False, 0, 1.0, 99.0,
                        observe_grace=3.0),
            STATE_OBSERVE)

    def test_observe_releases_after_grace(self):
        self.assertEqual(
            state_after(STATE_OBSERVE, True, False, 0, 3.0, 99.0,
                        observe_grace=3.0),
            STATE_PATROL)

    def test_person_overrides_observe_grace(self):
        self.assertEqual(
            state_after(STATE_OBSERVE, True, True, 0, 1.0, 99.0,
                        observe_grace=3.0),
            STATE_OBSERVE)

    def test_l2_does_not_hold(self):
        self.assertEqual(self.st(max_level=2), STATE_PATROL)

    def test_names_complete(self):
        for s in (STATE_IDLE, STATE_PATROL, STATE_OBSERVE, STATE_HOLD):
            self.assertIn(s, STATE_NAMES)


if __name__ == '__main__':
    unittest.main()
