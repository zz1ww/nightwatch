"""ROS-free regression checks for the TF and timestamp safety contract."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest


SOURCE = Path(__file__).resolve().parents[1] / 'nightwatch_perception' / 'perception_node.py'
TREE = ast.parse(SOURCE.read_text(encoding='utf-8'))
NODE = next(n for n in TREE.body if isinstance(n, ast.ClassDef) and n.name == 'PerceptionNode')


def method(name, **env):
    definition = next(n for n in NODE.body if isinstance(n, ast.FunctionDef) and n.name == name)
    scope = dict(env)
    exec(compile(ast.Module(body=[definition], type_ignores=[]), str(SOURCE), 'exec'), scope)
    return scope[name]


class ContractTests(unittest.TestCase):
    def test_same_frame_is_explicit_identity(self):
        node = SimpleNamespace(p={'output_frame': 'map'}, tf_buffer=None)
        self.assertEqual(method('_lookup_tf')(node, SimpleNamespace(frame_id='map')),
                         (1.0, 0.0, 0.0, 0.0))

    def test_missing_tf_is_not_identity(self):
        node = SimpleNamespace(p={'output_frame': 'map'}, tf_buffer=None)
        self.assertIsNone(method('_lookup_tf')(node, SimpleNamespace(frame_id='laser_link')))

    def test_publish_preserves_sample_stamp(self):
        published = []
        stamp = SimpleNamespace(sec=100, nanosec=25)
        node = SimpleNamespace(
            p={'output_frame': 'map', 'track_stale_timeout': 0.5},
            _last_scan_wall=10.0, _last_stamp=stamp, tracks=['track'],
            pub=SimpleNamespace(publish=published.append))
        array = lambda: SimpleNamespace(header=SimpleNamespace(), tracks=[])
        publish = method('publish', TrackArray=array,
                         time=SimpleNamespace(monotonic=lambda: 10.1))
        publish(node)
        self.assertIs(published[-1].header.stamp, stamp)
        self.assertEqual(published[-1].tracks, ['track'])
        node.publish = lambda: publish(node)
        node._last_scan_wall = 1.0
        method('check_stale', time=SimpleNamespace(monotonic=lambda: 10.1))(node)
        self.assertEqual(published[-1].tracks, [])

    def test_width_has_no_fixed_cap(self):
        import math
        width = method('_width', math=math)
        self.assertEqual(width([(0, 0, 0), (1, 0, 1), (2, 0, 2)]), 2.0)


if __name__ == '__main__':
    unittest.main()
