import copy
import unittest

import yaml

from nightwatch_tools.check_zones import check_zones
from nightwatch_tools.zones_file import upsert_room_text

BASE_TEXT = '''# 注释应保留
zones:
  - name: corridor
    type: corridor
    polygon: [[0.0, 0.0], [10.0, 0.0], [10.0, 1.0], [0.0, 1.0]]
  - name: exit_fire
    type: exit
    polygon: [[9.0, 0.0], [10.0, 0.0], [10.0, 1.0], [9.0, 1.0]]
  - name: rest_area
    type: rest
    polygon: [[5.0, 0.0], [6.0, 0.0], [6.0, 1.0], [5.0, 1.0]]
rooms:
  - {id: "301", door: [1.0, 0.5], yaw: 0.0}
door_lines:
  - {name: fire_door, p1: [9.4, 0.0], p2: [9.4, 1.0]}
'''


def load():
    return yaml.safe_load(BASE_TEXT)


class TestZonesFile(unittest.TestCase):

    def test_append_room_keeps_other_text(self):
        text, added = upsert_room_text(BASE_TEXT, '302', 2.5, 0.5, 0.0)
        self.assertTrue(added)
        self.assertIn('# 注释应保留', text)
        self.assertIn('door_lines:', text)
        data = yaml.safe_load(text)
        self.assertEqual([r['id'] for r in data['rooms']], ['301', '302'])
        self.assertEqual(data['rooms'][1]['door'][0], 2.5)

    def test_update_existing_room(self):
        text, added = upsert_room_text(BASE_TEXT, '301', 2.0, 0.4, 1.57)
        self.assertFalse(added)
        data = yaml.safe_load(text)
        self.assertEqual(len(data['rooms']), 1)
        self.assertEqual(data['rooms'][0]['door'], [2.0, 0.4])
        self.assertAlmostEqual(data['rooms'][0]['yaw'], 1.57)

    def test_add_rooms_section_when_missing(self):
        text = 'zones:\n  - {name: c, type: corridor, polygon: [[0,0],[1,0],[1,1]]}\n'
        new_text, added = upsert_room_text(text, '401', 0.5, 0.5, 0.0)
        self.assertTrue(added)
        data = yaml.safe_load(new_text)
        self.assertEqual(data['rooms'][0]['id'], '401')

    def test_no_duplicate_insert_after_update(self):
        text, _ = upsert_room_text(BASE_TEXT, '302', 2.0, 0.5, 0.0)
        text, added = upsert_room_text(text, '302', 3.0, 0.5, 0.0)
        self.assertFalse(added)
        data = yaml.safe_load(text)
        self.assertEqual(len(data['rooms']), 2)
        self.assertEqual(data['rooms'][1]['door'][0], 3.0)


class TestCheckZones(unittest.TestCase):

    def test_ok(self):
        errors, warnings = check_zones(load())
        self.assertEqual(errors, [])

    def test_duplicate_room_id(self):
        data = load()
        data['rooms'].append({'id': '301', 'door': [7.0, 0.5], 'yaw': 0.0})
        errors, _ = check_zones(data)
        self.assertTrue(any('重复' in e for e in errors))

    def test_door_outside_corridor(self):
        data = load()
        data['rooms'][0]['door'] = [1.0, 5.0]
        errors, _ = check_zones(data)
        self.assertTrue(any('不在 corridor' in e for e in errors))

    def test_doors_too_close(self):
        data = load()
        data['rooms'].append({'id': '302', 'door': [1.2, 0.5], 'yaw': 0.0})
        errors, _ = check_zones(data, min_door_dist=0.5)
        self.assertTrue(any('门间距' in e for e in errors))

    def test_exit_rest_overlap(self):
        data = load()
        data['zones'][2]['polygon'] = [[8.5, 0.0], [9.5, 0.0], [9.5, 1.0], [8.5, 1.0]]
        errors, _ = check_zones(data)
        self.assertTrue(any('重叠' in e for e in errors))

    def test_corridor_may_contain_exit_and_rest(self):
        # 默认数据里 exit/rest 就在 corridor 内，不应报错
        errors, _ = check_zones(load())
        self.assertEqual(errors, [])

    def test_missing_corridor(self):
        data = load()
        data['zones'] = [z for z in data['zones'] if z['type'] != 'corridor']
        errors, _ = check_zones(data)
        self.assertTrue(any('corridor' in e for e in errors))

    def test_invalid_polygon(self):
        data = load()
        data['zones'][0]['polygon'] = [[0.0, 0.0], [1.0, 0.0]]
        errors, _ = check_zones(data)
        self.assertTrue(any('polygon' in e for e in errors))

    def test_bad_door_line(self):
        data = load()
        data['door_lines'][0]['p1'] = None
        errors, _ = check_zones(data)
        self.assertTrue(any('door_lines' in e for e in errors))

    def test_unknown_zone_type_is_warning(self):
        data = load()
        extra = copy.deepcopy(data['zones'][0])
        extra['name'] = 'mystery'
        extra['type'] = 'unknown'
        extra['polygon'] = [[100.0, 100.0], [101.0, 100.0], [101.0, 101.0]]
        data['zones'].append(extra)
        errors, warnings = check_zones(data)
        self.assertEqual(errors, [])
        self.assertTrue(any('未知' in w for w in warnings))


if __name__ == '__main__':
    unittest.main()
