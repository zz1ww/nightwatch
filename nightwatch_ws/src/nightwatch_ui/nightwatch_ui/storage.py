# 存储（负责人：P0）
# 职责：SQLite 落库、回放查询、房间基线
#
# 表结构见 docs/interfaces.md

import os
import sqlite3

SCHEMA = """
CREATE TABLE IF NOT EXISTS tracks(
  night TEXT, track_id INTEGER, room TEXT, t REAL, x REAL, y REAL);
CREATE TABLE IF NOT EXISTS events(
  event_id TEXT PRIMARY KEY, night TEXT, level INTEGER, type TEXT,
  room TEXT, t REAL, reversals INTEGER, duration REAL, message TEXT);
CREATE TABLE IF NOT EXISTS room_baseline(
  room TEXT, night TEXT, max_reversals INTEGER, PRIMARY KEY(room, night));
"""


class Storage:

    def __init__(self, path='nightwatch.db'):
        self.path = path
        con = sqlite3.connect(path)
        con.executescript(SCHEMA)
        con.commit()
        con.close()

    def conn(self):
        return sqlite3.connect(self.path)

    # TODO(P0-3)：insert_track / insert_event / upsert_baseline
    # TODO(P0-4)：query_tracks(night, t0, t1, ds=2) 降采样
    # TODO(P0-5)：baseline(room) 取最近 7 夜中位数
