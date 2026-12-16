import unittest
from pathlib import Path

import yaml

from nightwatch_behavior.zone_manager import ZoneManager, point_in_poly


PKG_ROOT = Path(__file__).resolve().parents[1]
ZONES_PATH = PKG_ROOT.parent / 'nightwatch_bringup' / 'config' / 'zones.yaml'


def load_zones():
    with open(ZONES_PATH, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


class TestPointInPoly(unittest.TestCase):

    def test_inside_and_outside(self):
        poly = [[0.0, 0.0], [24.0, 0.0], [24.0, 1.0], [0.0, 1.0]]
        self.assertTrue(point_in_poly(12.0, 0.5, poly))
        self.assertFalse(point_in_poly(-0.1, 0.5, poly))
        self.assertFalse(point_in_poly(24.1, 0.5, poly))
        self.assertFalse(point_in_poly(12.0, 1.1, poly))

    def test_boundary_is_inside(self):
        poly = [[0.0, 0.0], [24.0, 0.0], [24.0, 1.0], [0.0, 1.0]]
        self.assertTrue(point_in_poly(0.0, 0.5, poly))
        self.assertTrue(point_in_poly(24.0, 0.5, poly))
        self.assertTrue(point_in_poly(12.0, 1.0, poly))
        self.assertTrue(point_in_poly(24.0, 1.0, poly))

    def test_degenerate_polygon(self):
        self.assertFalse(point_in_poly(0.0, 0.0, []))
        self.assertFalse(point_in_poly(0.0, 0.0, [[0.0, 0.0], [1.0, 0.0]]))


class TestZoneManager(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.zones_data = load_zones()
        cls.manager = ZoneManager(cls.zones_data)

    def test_zone_priority(self):
        # exit/rest 完全落在 corridor 内，但必须优先返回更具体的区域
        self.assertEqual(self.manager.zone_of(23.0, 0.5), 'exit_fire')
        self.assertEqual(self.manager.zone_of(15.5, 0.5), 'rest_area')
        self.assertEqual(self.manager.zone_of(12.0, 0.5), 'corridor')
        self.assertEqual(self.manager.zone_of(30.0, 0.5), '')

    def test_zone_type(self):
        self.assertEqual(self.manager.zone_type('exit_fire'), 'exit')
        self.assertEqual(self.manager.zone_type('rest_area'), 'rest')
        self.assertEqual(self.manager.zone_type('corridor'), 'corridor')
        self.assertEqual(self.manager.zone_type('unknown'), '')

    def test_projection_on_corridor_axis(self):
        self.assertAlmostEqual(self.manager.project_s(12.0, 0.5), 12.0)
        self.assertAlmostEqual(self.manager.project_s(23.0, 0.5), 23.0)
        self.assertAlmostEqual(self.manager.project_s(0.0, 0.0), 0.0)

    def test_projection_on_rotated_corridor(self):
        rotated = {
            'zones': [{
                'name': 'corridor',
                'type': 'corridor',
                'polygon': [[0.0, 0.0], [0.0, 20.0], [1.0, 20.0], [1.0, 0.0]],
            }],
        }
        manager = ZoneManager(rotated)
        self.assertAlmostEqual(manager.project_s(0.5, 7.0), 7.0)

    def test_room_nearest_door(self):
        self.assertEqual(self.manager.room_of(4.2, 0.5), '302')
        self.assertEqual(self.manager.room_of(1.2, 0.5), '301')
        self.assertEqual(self.manager.room_of(10.4, 0.6), '304')
        # 离最近房门超过默认 5 m
        self.assertEqual(self.manager.room_of(20.0, 0.5), '')

    def test_room_max_dist_configurable(self):
        near = ZoneManager(self.zones_data, room_max_dist=1.0)
        self.assertEqual(near.room_of(4.2, 1.2), '302')   # 距 302 门 0.7 m
        self.assertEqual(near.room_of(4.2, 2.0), '')      # 距最近门 1.5 m

        far = ZoneManager(self.zones_data, room_max_dist=6.0)
        self.assertEqual(far.room_of(4.2, 5.6), '302')    # 距 302 门 5.1 m
        self.assertEqual(self.manager.room_of(4.2, 5.6), '')

    def test_line_crossing(self):
        self.assertTrue(
            self.manager.crossed_line((22.8, 0.5), (23.0, 0.5)))
        self.assertTrue(
            self.manager.crossed_line((23.0, 0.5), (22.8, 0.5)))
        self.assertTrue(
            self.manager.crossed_line((22.8, 0.2), (23.0, 0.8)))
        self.assertFalse(
            self.manager.crossed_line((22.7, 0.5), (22.8, 0.5)))
        self.assertFalse(self.manager.crossed_line(None, (23.0, 0.5)))
        self.assertFalse(self.manager.crossed_line((22.8, 0.5), (22.9, 0.5)))
        self.assertFalse(self.manager.crossed_line((22.9, 0.5), (23.0, 0.5)))
        self.assertFalse(
            self.manager.crossed_line((22.8, 1.2), (23.0, 1.2)))
        self.assertFalse(
            self.manager.crossed_line((22.8, 0.5), (22.8, 0.5)))

    def test_invalid_inputs_do_not_crash(self):
        self.assertFalse(self.manager.crossed_line(
            (float('nan'), 0.5), (23.0, 0.5)))
        self.assertEqual(self.manager.room_of(float('nan'), 0.5), '')

    def test_config_file_is_usable(self):
        self.assertIn('zones', self.zones_data)
        self.assertIn('rooms', self.zones_data)
        self.assertIn('door_lines', self.zones_data)
        self.assertGreaterEqual(len(self.zones_data['zones']), 3)


if __name__ == '__main__':
    unittest.main()
