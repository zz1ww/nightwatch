# 存储（负责人：P0）
# 职责：SQLite 落库、回放查询、房间基线
# 纯 Python（标准库），不依赖 ROS，可在 Windows 上单测
#
# 表结构见 docs/interfaces.md

import math
import os
import sqlite3
import threading
import time
from datetime import datetime, timedelta

try:
    from zoneinfo import ZoneInfo
except ImportError:          # 极老的 Python
    ZoneInfo = None

NIGHT_START_HOUR = 20      # 夜班起点 20:00
BASELINE_WINDOW = 7        # 基线取最近最多 7 夜
BASELINE_MIN_NIGHTS = 3    # 少于 3 夜视为基线未就绪
ACK_LABELS = ('normal', 'false_alarm')
NIGHT_TZ_NAME = os.environ.get('NIGHTWATCH_TZ', 'Asia/Shanghai')

SCHEMA = """
CREATE TABLE IF NOT EXISTS tracks(
  night TEXT, track_id INTEGER, room TEXT, t REAL, x REAL, y REAL);
CREATE TABLE IF NOT EXISTS events(
  event_id TEXT PRIMARY KEY, night TEXT, level INTEGER, type TEXT,
  room TEXT, t REAL, reversals INTEGER, duration REAL, message TEXT,
  ack TEXT);
CREATE TABLE IF NOT EXISTS room_baseline(
  room TEXT, night TEXT, max_reversals INTEGER, PRIMARY KEY(room, night));
CREATE INDEX IF NOT EXISTS idx_tracks_night_t ON tracks(night, t);
CREATE INDEX IF NOT EXISTS idx_events_night_t ON events(night, t);
"""


def _load_tz():
    if ZoneInfo is not None:
        try:
            return ZoneInfo(NIGHT_TZ_NAME)
        except Exception:
            pass
    return None             # 回退到系统本地时区


_NIGHT_TZ = _load_tz()


def night_of(epoch_sec):
    """夜班标签：最近一个 20:00 所在的日期（YYYY-MM-DD）。

    例：2026-12-16 20:00 ~ 2026-12-17 06:00 都归到 "2026-12-16"。
    时区默认 Asia/Shanghai（可用环境变量 NIGHTWATCH_TZ 覆盖），
    避免 Ubuntu 虚拟机默认 UTC 导致夜班边界偏 8 小时。
    非法时间返回当前夜班，避免上层因脏数据崩溃。
    """
    try:
        ts = float(epoch_sec)
    except (TypeError, ValueError):
        ts = time.time()
    if not math.isfinite(ts):
        ts = time.time()
    dt = datetime.fromtimestamp(ts, _NIGHT_TZ) - timedelta(hours=NIGHT_START_HOUR)
    return dt.date().isoformat()


def median(values):
    """中位数；空序列返回 None。偶数个取中间两个的平均。"""
    data = sorted(values)
    n = len(data)
    if n == 0:
        return None
    mid = n // 2
    if n % 2 == 1:
        return float(data[mid])
    return (data[mid - 1] + data[mid]) / 2.0


class Storage:

    def __init__(self, path='nightwatch.db', window=BASELINE_WINDOW,
                 min_nights=BASELINE_MIN_NIGHTS):
        self.path = path
        self.window = max(1, int(window))
        self.min_nights = max(1, int(min_nights))

        parent = os.path.dirname(os.path.abspath(path))
        if parent and not os.path.isdir(parent):
            os.makedirs(parent, exist_ok=True)

        self._lock = threading.RLock()
        self._conn = sqlite3.connect(path, check_same_thread=False, timeout=5.0)
        try:
            self._conn.execute('PRAGMA journal_mode=WAL')
        except sqlite3.DatabaseError:
            pass
        self._conn.execute('PRAGMA synchronous=NORMAL')
        self._conn.executescript(SCHEMA)
        self._migrate()
        self._conn.commit()

    # ---------------- 内部 ----------------

    def _migrate(self):
        """兼容旧库：老版本 events 表没有 ack 列。"""
        cols = {row[1] for row in self._conn.execute('PRAGMA table_info(events)')}
        if 'ack' not in cols:
            self._conn.execute('ALTER TABLE events ADD COLUMN ack TEXT')

    def _query(self, con, sql, params=()):
        return con.execute(sql, params).fetchall()

    def _open_read(self):
        """独立读连接：WAL 下可与写连接并发，不阻塞写入。"""
        con = sqlite3.connect(self.path, timeout=5.0)
        con.row_factory = sqlite3.Row
        return con

    def _upsert_baseline_locked(self, room, night, reversals):
        self._conn.execute(
            "INSERT INTO room_baseline(room, night, max_reversals) "
            "VALUES (?,?,?) ON CONFLICT(room, night) DO UPDATE SET "
            "max_reversals = MAX(max_reversals, excluded.max_reversals)",
            (room, night, int(reversals)))

    # ---------------- 写入 ----------------

    def insert_track(self, night, track_id, room, t, x, y):
        with self._lock:
            self._conn.execute(
                "INSERT INTO tracks(night, track_id, room, t, x, y) "
                "VALUES (?,?,?,?,?,?)",
                (str(night), int(track_id), str(room or ''),
                 float(t), float(x), float(y)))
            self._conn.commit()

    def insert_event(self, event_id, night, level, event_type, room, t,
                     reversals, duration, message):
        """写入事件；同 event_id 幂等。房间非空时顺带更新该夜基线。"""
        with self._lock:
            cur = self._conn.execute(
                "INSERT OR IGNORE INTO events"
                "(event_id, night, level, type, room, t, reversals, duration, message) "
                "VALUES (?,?,?,?,?,?,?,?,?)",
                (str(event_id), str(night), int(level), str(event_type),
                 str(room or ''), float(t), int(reversals),
                 float(duration), str(message or '')))
            if room:
                self._upsert_baseline_locked(str(room), str(night), reversals)
            self._conn.commit()
            return cur.rowcount

    def upsert_baseline(self, room, night, reversals):
        """记录某房间某夜的最大折返数（单值 upsert）。"""
        if not room:
            return
        with self._lock:
            self._upsert_baseline_locked(str(room), str(night), reversals)
            self._conn.commit()

    def ack_event(self, event_id, label='normal'):
        """护理员确认事件；label 必须是 normal / false_alarm。返回受影响行数。"""
        if label not in ACK_LABELS:
            raise ValueError('label must be one of %s' % (ACK_LABELS,))
        with self._lock:
            cur = self._conn.execute(
                "UPDATE events SET ack=? WHERE event_id=?",
                (label, str(event_id)))
            self._conn.commit()
            return cur.rowcount

    # ---------------- 查询 ----------------

    def nights(self):
        con = self._open_read()
        try:
            rows = self._query(con, """
                SELECT n.night AS night,
                       COALESCE(e.cnt, 0) AS events,
                       COALESCE(e.mx, 0) AS max_level
                FROM (SELECT night FROM tracks UNION SELECT night FROM events) AS n
                LEFT JOIN (
                    SELECT night, COUNT(*) AS cnt, MAX(level) AS mx
                    FROM events GROUP BY night
                ) AS e ON e.night = n.night
                ORDER BY n.night DESC
            """)
        finally:
            con.close()
        return [{'night': r['night'],
                 'events': int(r['events']),
                 'max_level': int(r['max_level'])} for r in rows]

    def tracks(self, night, t0=None, t1=None, ds=None):
        """按时间升序返回轨迹点。t0/t1 为 epoch 秒，ds 为降采样后每秒最多点数。"""
        sql = "SELECT track_id, t, x, y, room FROM tracks WHERE night = ?"
        params = [str(night)]
        if t0 is not None:
            sql += " AND t >= ?"
            params.append(float(t0))
        if t1 is not None:
            sql += " AND t <= ?"
            params.append(float(t1))
        sql += " ORDER BY track_id, t"

        con = self._open_read()
        try:
            rows = self._query(con, sql, tuple(params))
        finally:
            con.close()

        if ds:
            try:
                ds = float(ds)
            except (TypeError, ValueError):
                ds = 0.0
            if ds > 0.0:
                step = 1.0 / ds
                kept = []
                last = {}
                for r in rows:
                    tid = r['track_id']
                    ts = float(r['t'])
                    if tid in last and ts - last[tid] < step - 1e-9:
                        continue
                    last[tid] = ts
                    kept.append(r)
                rows = kept

        rows = sorted(rows, key=lambda r: float(r['t']))
        return [{'track_id': int(r['track_id']), 't': float(r['t']),
                 'x': float(r['x']), 'y': float(r['y']),
                 'room': r['room'] or ''} for r in rows]

    def events(self, night):
        con = self._open_read()
        try:
            rows = self._query(
                con,
                "SELECT event_id, level, type, room, t, reversals, duration, message "
                "FROM events WHERE night = ? ORDER BY t ASC", (str(night),))
        finally:
            con.close()
        return [{'event_id': r['event_id'], 'level': int(r['level']),
                 'type': r['type'], 'room': r['room'] or '',
                 't': float(r['t']), 'reversals': int(r['reversals']),
                 'duration': float(r['duration']),
                 'message': r['message']} for r in rows]

    @staticmethod
    def _pending(con, room, latest_night):
        if not latest_night:
            return False
        row = con.execute(
            "SELECT 1 AS x FROM events WHERE room=? AND night=? "
            "AND level >= 2 AND ack IS NULL LIMIT 1",
            (room, latest_night)).fetchone()
        return bool(row)

    def rooms(self):
        """房间档案：含未归属（room=""）条目，排在最后。"""
        con = self._open_read()
        try:
            latest_night = con.execute(
                "SELECT MAX(night) AS n FROM events").fetchone()['n']

            names = set()
            for r in con.execute(
                    "SELECT DISTINCT room FROM room_baseline WHERE room != ''"):
                names.add(r['room'])
            for r in con.execute(
                    "SELECT DISTINCT room FROM tracks WHERE room != ''"):
                names.add(r['room'])

            out = []
            for room in sorted(names) + ['']:
                if room == '':
                    last_rev = 0
                    if latest_night:
                        row = con.execute(
                            "SELECT MAX(reversals) AS m FROM events "
                            "WHERE room='' AND night=?", (latest_night,)).fetchone()
                        last_rev = int(row['m'] or 0)
                    out.append({
                        'room': '', 'last_night_reversals': last_rev,
                        'baseline': None, 'nights': 0,
                        'baseline_ready': False,
                        'pending': self._pending(con, '', latest_night)})
                    continue

                rows = self._query(
                    con,
                    "SELECT night, max_reversals FROM room_baseline "
                    "WHERE room=? ORDER BY night DESC LIMIT ?",
                    (room, self.window))
                nights = len(rows)
                last_rev = int(rows[0]['max_reversals']) if rows else 0
                baseline = (float(median([int(r['max_reversals']) for r in rows]))
                            if nights >= self.min_nights else None)
                out.append({
                    'room': room,
                    'last_night_reversals': last_rev,
                    'baseline': baseline,
                    'nights': nights,
                    'baseline_ready': nights >= self.min_nights,
                    'pending': self._pending(con, room, latest_night)})
            return out
        finally:
            con.close()

    def close(self):
        with self._lock:
            try:
                self._conn.close()
            except sqlite3.Error:
                pass
