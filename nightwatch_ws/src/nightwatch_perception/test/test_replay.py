"""Callback-level tests using the project's real ray caster and tracker (no ROS)."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from offline_scan import CONFIG, LocalNode, Replay, evaluate, perception


class ReplayTests(unittest.TestCase):
    def test_yaml_defaults_and_ros_override(self):
        # Test one override against the real config file read by the node.
        def bare_node(self, name):
            self.params = {'max_range': 4.5}
            self.logger = Mock()

        with patch.object(LocalNode, '__init__', bare_node):
            node = perception.PerceptionNode()
        self.assertEqual(node.p['max_range'], 4.5)
        self.assertEqual(node.p['pair_owner_gate'],
                         CONFIG['perception_node']['ros__parameters']['pair_owner_gate'])

    def test_rotate_and_translate_before_tracking(self):
        replay = Replay('single')
        tf = NS(translation=NS(x=3., y=1.), rotation=NS(x=0., y=0., z=2**-.5, w=2**-.5))
        replay.node.tf_buffer.lookup_transform = Mock(return_value=NS(transform=tf))
        for i in range(1, 10):
            tracks = replay.step(i)
        self.assertEqual(len(tracks), 1)
        self.assertAlmostEqual(tracks[0].x, 3., delta=.1)
        self.assertAlmostEqual(tracks[0].y, 2.36, delta=.1)
        self.assertGreater(tracks[0].vy, 0)
        self.assertEqual(replay.out[-1].header.frame_id, 'map')

    def test_tf_missing_after_long_silence_then_restart(self):
        replay = Replay('single')
        for i in range(1, 6):
            replay.step(i)
        replay.node._last_scan_wall -= replay.node.p['clear_after_sec'] + 1
        replay.node.tf_buffer.lookup_transform = Mock(side_effect=LookupError())
        self.assertEqual(replay.step(1), [])
        self.assertEqual(len(replay.out), 1)
        self.assertEqual(replay.out[0].header.stamp, replay.node._last_stamp)
        self.assertIsNotNone(replay.out[0].header.stamp)
        replay.node.tf_buffer.lookup_transform = replay.lookup
        for i in range(2, 6):
            tracks = replay.step(i)
        self.assertEqual([t.id for t in tracks], [2])

    def test_cross3_turn_and_parallel_occlusion(self):
        # Includes the far turnaround near 80 s and two adjacent walkers near 180 s.
        result = evaluate(3000)
        self.assertEqual(result['people'], 3)
        self.assertEqual(result['switches'], [], result)
        self.assertEqual(result['created'], 3, result)
        self.assertLess(result['misses'], 0.05 * 3 * 3000, result)
        self.assertLess(result['extra'], 0.05 * 3 * 3000, result)

    def test_empty_corridor_and_single_person(self):
        self.assertEqual(evaluate(150, 'idle')['created'], 0)
        result = evaluate(300, 'single')
        self.assertEqual(result['created'], 1, result)
        self.assertEqual(result['people'], 1, result)
        self.assertLess(result['misses'], 15, result)

    def test_drop_one_untransformable_scan_without_losing_identity(self):
        replay = Replay('single')
        for i in range(1, 7):
            tracks = replay.step(i)
        self.assertEqual(len(tracks), 1)
        lookup = Mock(side_effect=LookupError('not available'))
        replay.node.tf_buffer.lookup_transform = lookup
        self.assertFalse(replay.step(7))
        self.assertTrue(all(call.args[2] == replay.scan.header.stamp
                            for call in lookup.call_args_list))
        replay.node.tf_buffer.lookup_transform = replay.lookup
        self.assertEqual([t.id for t in replay.step(8)], [tracks[0].id])

    def test_new_samples_only_and_one_stale_clear(self):
        replay = Replay('single')
        for i in range(1, 6):
            replay.step(i)
        node = replay.node
        self.assertTrue(replay.out[0].tracks)
        self.assertEqual(replay.out[0].header.stamp, replay.scan.header.stamp)
        node.timer.callback()
        self.assertEqual(len(replay.out), 1)
        node._last_scan_wall -= node.p['track_stale_timeout'] + 1
        node.timer.callback()
        node.timer.callback()
        self.assertEqual(len(replay.out), 2)
        self.assertFalse(replay.out[-1].tracks)

    def test_reject_duplicate_reordered_and_zero_scans(self):
        replay = Replay('single')
        for i in range(1, 6):
            replay.step(i)
        before = replay.node.track_states[0].hits
        replay.node.on_scan(replay.scan)
        replay.step(4)
        replay.scan.header.stamp.sec = replay.scan.header.stamp.nanosec = 0
        replay.node.on_scan(replay.scan)
        self.assertEqual(replay.node.track_states[0].hits, before)
        self.assertEqual(replay.out, [])

    def test_lost_target_expires(self):
        replay = Replay('single')
        for i in range(1, 10):
            replay.step(i)
        replay.source.routes = []
        for i in range(10, 10 + CONFIG['perception_node']['ros__parameters']['max_misses']):
            tracks = replay.step(i)
        self.assertEqual(tracks, [])
        self.assertEqual(replay.node.track_states, [])
