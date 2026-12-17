import os
import shutil
import tempfile
import unittest
from datetime import datetime
from zoneinfo import ZoneInfo

from nightwatch_ui.storage import Storage, median, night_of

TZ = ZoneInfo('Asia/Shanghai')


class TestNightOf(unittest.TestCase):

    def ts(self, y, m, d, hh, mm):
        return datetime(y, m, d, hh, mm, tzinfo=TZ).timestamp()

    def test_evening_belongs_to_same_day(self):
        self.assertEqual(night_of(self.ts(2026, 12, 16, 21, 0)), '2026-12-16')

    def test_after_midnight_belongs_to_previous_day(self):
        self.assertEqual(night_of(self.ts(2026, 12, 17, 3, 0)), '2026-12-16')

    def test_six_am_still_previous_night(self):
        self.assertEqual(night_of(self.ts(2026, 12, 17, 6, 0)), '2026-12-16')

    def test_20_00_starts_new_night(self):
        self.assertEqual(night_of(self.ts(2026, 12, 17, 20, 0)), '2026-12-17')

    def test_1959_still_previous_night(self):
        self.assertEqual(night_of(self.ts(2026, 12, 17, 19, 59)), '2026-12-16')

    def test_bad_input_does_not_raise(self):
        self.assertEqual(len(night_of('bad')), 10)


class TestMedian(unittest.TestCase):

    def test_odd_and_even(self):
        self.assertEqual(median([3, 1, 2]), 2.0)
        self.assertEqual(median([4, 1, 3, 2]), 2.5)
        self.assertIsNone(median([]))


class TestStorage(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix='nw_test_')
        self.path = os.path.join(self.tmp, 'nightwatch.db')
        self.storage = Storage(self.path)

    def tearDown(self):
        self.storage.close()
        shutil.rmtree(self.tmp, ignore_errors=True)

    # ---------- 空库 ----------

    def test_empty_queries(self):
        st = self.storage
        self.assertEqual(st.nights(), [])
        self.assertEqual(st.tracks('2026-12-16'), [])
        self.assertEqual(st.events('2026-12-16'), [])
        rooms = st.rooms()
        self.assertEqual([r['room'] for r in rooms], [''])
        self.assertIsNone(rooms[0]['baseline'])
        self.assertFalse(rooms[0]['pending'])

    # ---------- 轨迹 ----------

    def test_tracks_order_and_filter(self):
        st = self.storage
        st.insert_track('2026-12-16', 1, '302', 10.1, 1.1, 0.5)
        st.insert_track('2026-12-16', 1, '302', 10.0, 1.0, 0.5)
        st.insert_track('2026-12-16', 2, '', 10.1, 2.0, 0.5)
        rows = st.tracks('2026-12-16')
        self.assertEqual(len(rows), 3)
        self.assertEqual([r['t'] for r in rows], [10.0, 10.1, 10.1])
        filtered = st.tracks('2026-12-16', t0=10.05)
        self.assertEqual(len(filtered), 2)
        self.assertEqual(st.tracks('2026-12-17'), [])

    def test_tracks_downsample(self):
        st = self.storage
        for i in range(20):
            st.insert_track('2026-12-16', 1, '302', 10.0 + i * 0.1,
                            float(i), 0.0)
        rows = st.tracks('2026-12-16', ds=2)
        self.assertLess(len(rows), 20)
        self.assertGreaterEqual(len(rows), 3)
        # 首点保留
        self.assertAlmostEqual(rows[0]['t'], 10.0)

    # ---------- 事件 ----------

    def test_event_idempotent(self):
        st = self.storage
        st.insert_event('e1', '2026-12-16', 2, 'wander', '302', 20.0,
                        11, 760.0, 'first')
        st.insert_event('e1', '2026-12-16', 3, 'wander', '302', 21.0,
                        12, 800.0, 'dup')
        rows = st.events('2026-12-16')
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]['level'], 2)
        self.assertEqual(rows[0]['message'], 'first')
        self.assertEqual(rows[0]['reversals'], 11)

    def test_event_updates_baseline_and_nights(self):
        st = self.storage
        st.insert_event('e1', '2026-12-16', 2, 'wander', '302', 20.0,
                        7, 100.0, 'm')
        rooms = {r['room']: r for r in st.rooms()}
        self.assertEqual(rooms['302']['last_night_reversals'], 7)
        nights = st.nights()
        self.assertEqual(nights[0], {'night': '2026-12-16', 'events': 1,
                                     'max_level': 2})

    # ---------- 基线 ----------

    def test_baseline_median_and_latest(self):
        st = self.storage
        for i, rev in enumerate([12, 0, 2, 2, 3], start=1):
            st.upsert_baseline('302', '2026-12-0%d' % i, rev)
        r = {x['room']: x for x in st.rooms()}['302']
        self.assertEqual(r['nights'], 5)
        self.assertEqual(r['baseline'], 2.0)
        self.assertTrue(r['baseline_ready'])
        self.assertEqual(r['last_night_reversals'], 3)

    def test_baseline_keeps_max(self):
        st = self.storage
        st.upsert_baseline('302', '2026-12-01', 5)
        st.upsert_baseline('302', '2026-12-01', 3)
        r = {x['room']: x for x in st.rooms()}['302']
        self.assertEqual(r['last_night_reversals'], 5)

    def test_baseline_not_ready(self):
        st = self.storage
        st.upsert_baseline('302', '2026-12-01', 2)
        st.upsert_baseline('302', '2026-12-02', 3)
        r = {x['room']: x for x in st.rooms()}['302']
        self.assertEqual(r['nights'], 2)
        self.assertIsNone(r['baseline'])
        self.assertFalse(r['baseline_ready'])

    # ---------- ack / pending ----------

    def test_ack_and_pending(self):
        st = self.storage
        st.insert_event('e1', '2026-12-16', 2, 'wander', '302', 20.0,
                        11, 760.0, 'm')
        self.assertTrue({x['room']: x for x in st.rooms()}['302']['pending'])
        self.assertEqual(st.ack_event('e1', 'normal'), 1)
        self.assertFalse({x['room']: x for x in st.rooms()}['302']['pending'])
        # 幂等：再次 ack 不报错
        self.assertGreaterEqual(st.ack_event('e1', 'normal'), 0)

    def test_ack_rejects_bad_label(self):
        with self.assertRaises(ValueError):
            self.storage.ack_event('e1', 'whatever')

    def test_ack_defaults_to_normal(self):
        st = self.storage
        st.insert_event('e9', '2026-12-16', 2, 'wander', '302', 20.0,
                        11, 760.0, 'm')
        self.assertEqual(st.ack_event('e9'), 1)
        self.assertFalse({x['room']: x for x in st.rooms()}['302']['pending'])

    def test_pending_ignores_low_level(self):
        st = self.storage
        st.insert_event('e1', '2026-12-16', 1, 'wander', '302', 20.0,
                        5, 60.0, 'm')
        self.assertFalse({x['room']: x for x in st.rooms()}['302']['pending'])

    def test_pending_only_latest_night(self):
        st = self.storage
        st.insert_event('e1', '2026-12-15', 3, 'wander', '302', 20.0,
                        11, 760.0, 'old')
        st.insert_event('e2', '2026-12-16', 0, 'normal', '302', 20.0,
                        0, 0.0, 'new')
        self.assertFalse({x['room']: x for x in st.rooms()}['302']['pending'])

    # ---------- 排序 / 未归属 ----------

    def test_rooms_ordering_unattributed_last(self):
        st = self.storage
        st.upsert_baseline('302', '2026-12-01', 2)
        st.upsert_baseline('301', '2026-12-01', 1)
        names = [x['room'] for x in st.rooms()]
        self.assertEqual(names[-1], '')
        self.assertEqual(names[:-1], sorted(names[:-1]))

    def test_unattributed_entry(self):
        st = self.storage
        st.insert_event('e1', '2026-12-16', 2, 'wander', '', 20.0,
                        9, 500.0, 'm')
        r = {x['room']: x for x in st.rooms()}['']
        self.assertEqual(r['last_night_reversals'], 9)
        self.assertIsNone(r['baseline'])
        self.assertFalse(r['baseline_ready'])
        self.assertTrue(r['pending'])

    # ---------- 旧库迁移 ----------

    def test_migrate_adds_ack_column(self):
        import sqlite3
        path = os.path.join(self.tmp, 'old.db')
        con = sqlite3.connect(path)
        con.executescript("""
            CREATE TABLE events(
              event_id TEXT PRIMARY KEY, night TEXT, level INTEGER, type TEXT,
              room TEXT, t REAL, reversals INTEGER, duration REAL, message TEXT);
        """)
        con.commit()
        con.close()
        st = Storage(path)
        cols = [r[1] for r in st._conn.execute('PRAGMA table_info(events)')]
        self.assertIn('ack', cols)
        st.insert_event('e1', '2026-12-16', 2, 'wander', '302', 20.0,
                        11, 760.0, 'm')
        self.assertEqual(st.ack_event('e1', 'false_alarm'), 1)
        st.close()


if __name__ == '__main__':
    unittest.main()
