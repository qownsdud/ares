"""11. 임무 기록 DB (SQLite, ROS 없이 테스트 가능).

mission_recorder 노드가 /mission/record · /mission/events · odom · 후보 영상을 받아 여기에 쓴다.
파일 하나 (~/ares_logs/ares.db) 라 설치할 것이 없고, 여러 임무가 한 파일에 쌓인다.

테이블
  missions          임무 1회 (시작 · 종료 · 종료 이유 · 탐색 순서 · 요약)
  operator_actions  관제 조작 1번 (출동 · 정지 · 초기화 · 로봇별 출동/정지 · 지원/취소 · 목표 지정)
  candidates        후보 1명 (발견 · 판단 · 판단까지 걸린 시간 · 전달 결과 · 영상 파일 경로)
  events            웹 로그와 같은 이벤트 한 줄
  robot_tracks      로봇 위치 (기본 1 초 간격)

시각은 두 가지를 같이 둔다: wall = 실제 시각 문자열 ('2026-12-14 17:09:11.615'), sim = ROS 시각 [s]
(Isaac 이면 시뮬레이션 시각). 판단까지 걸린 시간 같은 차이는 sim 으로 잰다.

/mission/record JSON 형식 (mission_fsm 이 보낸다): {"type": ..., "sim": float, "mission_id": str|null, ...}
  MISSION_START  explore_order [이름], time_limit_s, estimated_tour_m
  MISSION_END    record (mission_fsm 의 결과 dict, JSON 파일과 같은 내용)
  OPERATOR       action, target, decision, success, message
  CANDIDATE      id, x, y, confidence, source, path_distance
  REPORT         report (/report_victim 요청과 같은 dict)
"""

import json
import math
import os
import sqlite3
from datetime import datetime

DEFAULT_DB = os.path.join('~', 'ares_logs', 'ares.db')
PRIVATE_DIR = 0o700     # 기록 폴더: 내 계정만 열람 (요구조자 사진이 들어 있다)
PRIVATE_FILE = 0o600    # DB·사진 파일: 내 계정만 읽기/쓰기


def make_private_dir(path):
    """폴더를 만들고 (이미 있어도) 내 계정만 열 수 있게 권한을 맞춘다."""
    os.makedirs(path, mode=PRIVATE_DIR, exist_ok=True)
    os.chmod(path, PRIVATE_DIR)


def write_private(path, data):
    """내 계정만 읽을 수 있는 파일로 쓴다 (덮어쓰기)."""
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, PRIVATE_FILE)
    with os.fdopen(fd, 'wb') as f:
        f.write(data)
    os.chmod(path, PRIVATE_FILE)        # 이미 있던 파일이면 open 의 mode 가 적용되지 않는다


SCHEMA = """
CREATE TABLE IF NOT EXISTS missions (
    mission_id        TEXT PRIMARY KEY,
    started_wall      TEXT,
    started_sim       REAL,
    ended_wall        TEXT,
    ended_sim         REAL,
    elapsed_s         REAL,
    end_reason        TEXT,
    final_state       TEXT,
    time_limit_s      REAL,
    waypoints_total   INTEGER,
    waypoints_done    INTEGER,
    explore_order     TEXT,
    estimated_tour_m  REAL,
    summary           TEXT
);
CREATE TABLE IF NOT EXISTS operator_actions (
    id          INTEGER PRIMARY KEY AUTOINCREMENT,
    mission_id  TEXT,
    wall        TEXT,
    sim         REAL,
    action      TEXT,
    target      TEXT,
    decision    TEXT,
    success     INTEGER,
    message     TEXT
);
CREATE TABLE IF NOT EXISTS candidates (
    mission_id        TEXT,
    candidate_id      INTEGER,
    found_wall        TEXT,
    found_sim         REAL,
    x                 REAL,
    y                 REAL,
    confidence        REAL,
    source            TEXT,
    path_distance     REAL,
    snapshot_path     TEXT,
    decision          TEXT,
    decided_by        TEXT,
    decided_wall      TEXT,
    decide_latency_s  REAL,
    support           INTEGER,
    support_reason    TEXT,
    result            TEXT,
    PRIMARY KEY (mission_id, candidate_id)
);
CREATE TABLE IF NOT EXISTS events (
    id          INTEGER PRIMARY KEY AUTOINCREMENT,
    mission_id  TEXT,
    wall        TEXT,
    sim         REAL,
    robot       TEXT,
    kind        TEXT,
    text        TEXT
);
CREATE TABLE IF NOT EXISTS robot_tracks (
    mission_id  TEXT,
    robot       TEXT,
    wall        TEXT,
    sim         REAL,
    x           REAL,
    y           REAL,
    yaw         REAL,
    speed       REAL
);
CREATE INDEX IF NOT EXISTS idx_events_mission ON events (mission_id);
CREATE INDEX IF NOT EXISTS idx_actions_mission ON operator_actions (mission_id);
CREATE INDEX IF NOT EXISTS idx_tracks_mission ON robot_tracks (mission_id, robot);
"""


def wall_text(when=None):
    """'2026-12-14 17:09:11.615'"""
    return (when or datetime.now()).isoformat(sep=' ', timespec='milliseconds')


def _num(v):
    return None if v is None else float(v)


class MissionDB:
    """기록 DB. mission_id 는 MISSION_START 부터 MISSION_END 까지 '지금 임무' 로 기억한다."""

    def __init__(self, path=DEFAULT_DB):
        if path != ':memory:':
            path = os.path.expanduser(path)
            if os.path.dirname(path):
                make_private_dir(os.path.dirname(path))
        self.path = path
        self.conn = sqlite3.connect(path)
        self.conn.row_factory = sqlite3.Row
        if path != ':memory:':
            os.chmod(path, PRIVATE_FILE)        # SQLite 의 임시 journal 파일도 이 권한을 따른다
            # 본 파일에 바로 쓴다 (WAL 이면 새 기록이 ares.db-wal 에 있어 일부 DB 뷰어에 빈 표로 보인다).
            # 한 건마다 commit 하므로 도중에 죽어도 그때까지 기록은 남는다.
            self.conn.execute('PRAGMA journal_mode=DELETE')
        self.conn.executescript(SCHEMA)
        self.conn.commit()
        self.mission_id = None

    def close(self):
        self.conn.close()

    def _exec(self, sql, args=()):
        self.conn.execute(sql, args)
        self.conn.commit()

    # ------------------------------------------------------------ /mission/record
    def handle(self, rec, wall=None):
        """mission_fsm 의 /mission/record 한 건을 반영한다. 모르는 type 은 무시하고 False."""
        wall = wall or wall_text()
        kind = rec.get('type')
        sim = _num(rec.get('sim'))
        mid = rec.get('mission_id') or self.mission_id
        if kind == 'MISSION_START':
            self.mission_id = mid
            order = rec.get('explore_order') or []
            self._exec('INSERT OR REPLACE INTO missions (mission_id, started_wall, started_sim, time_limit_s, '
                       'waypoints_total, explore_order, estimated_tour_m) VALUES (?, ?, ?, ?, ?, ?, ?)',
                       (mid, wall, sim, _num(rec.get('time_limit_s')), len(order),
                        json.dumps(order, ensure_ascii=False), _num(rec.get('estimated_tour_m'))))
            # 출동 버튼은 임무 번호가 생기기 전에 눌린다 → 바로 앞의 출동 조작을 이 임무에 붙인다
            self._exec("UPDATE operator_actions SET mission_id = ? WHERE id = (SELECT MAX(id) FROM operator_actions "
                       "WHERE mission_id IS NULL AND action IN ('START', 'ROBOT_START') AND success = 1)", (mid,))
        elif kind == 'MISSION_END':
            self._end(rec.get('record') or {}, wall, sim)
            self.mission_id = None
        elif kind == 'OPERATOR':
            self._exec('INSERT INTO operator_actions (mission_id, wall, sim, action, target, decision, success, '
                       'message) VALUES (?, ?, ?, ?, ?, ?, ?, ?)',
                       (mid, wall, sim, rec.get('action'), _str(rec.get('target')), rec.get('decision'),
                        None if rec.get('success') is None else int(bool(rec.get('success'))),
                        rec.get('message')))
        elif kind == 'CANDIDATE':
            self._exec('INSERT OR IGNORE INTO candidates (mission_id, candidate_id, found_wall, found_sim, x, y, '
                       'confidence, source, path_distance, result) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
                       (mid, int(rec['id']), wall, sim, _num(rec.get('x')), _num(rec.get('y')),
                        _num(rec.get('confidence')), rec.get('source') or '', _num(rec.get('path_distance')),
                        'PENDING'))
        elif kind == 'REPORT':
            self._report(mid, rec.get('report') or {}, wall)
        else:
            return False
        return True

    def _end(self, r, wall, sim):
        mid = r.get('mission_id') or self.mission_id
        if mid is None:
            return
        self._exec('INSERT OR IGNORE INTO missions (mission_id) VALUES (?)', (mid,))
        self._exec('UPDATE missions SET ended_wall = ?, ended_sim = ?, elapsed_s = ?, end_reason = ?, '
                   'final_state = ?, waypoints_total = COALESCE(?, waypoints_total), waypoints_done = ?, '
                   'summary = ? WHERE mission_id = ?',
                   (wall, sim, _num(r.get('elapsed_s')), r.get('end_reason'), r.get('final_state'),
                    r.get('waypoints_total'), r.get('waypoints_done'),
                    json.dumps(r, ensure_ascii=False), mid))
        for v in r.get('victims', []):
            self._exec('INSERT OR IGNORE INTO candidates (mission_id, candidate_id, x, y, confidence, path_distance) '
                       'VALUES (?, ?, ?, ?, ?, ?)',
                       (mid, int(v['id']), _num(v.get('x')), _num(v.get('y')), _num(v.get('confidence')),
                        _num(v.get('path_distance'))))
            self._exec('UPDATE candidates SET result = ?, decision = COALESCE(decision, ?) '
                       'WHERE mission_id = ? AND candidate_id = ?',
                       (v.get('result'), v.get('confirm'), mid, int(v['id'])))

    def _report(self, mid, rep, wall):
        if 'id' not in rep:
            return
        cid = int(rep['id'])
        decision = rep.get('decision') or ''
        found, decided = _num(rep.get('found_at')), _num(rep.get('decided_at'))
        latency = None if found is None or decided is None else round(decided - found, 3)
        self._exec('INSERT OR IGNORE INTO candidates (mission_id, candidate_id, x, y, path_distance, found_sim) '
                   'VALUES (?, ?, ?, ?, ?, ?)',
                   (mid, cid, _num(rep.get('x')), _num(rep.get('y')), _num(rep.get('path_distance')), found))
        self._exec('UPDATE candidates SET decision = ?, decided_by = ?, decided_wall = ?, decide_latency_s = ?, '
                   'support = ?, support_reason = ? WHERE mission_id = ? AND candidate_id = ?',
                   (decision, 'AUTO' if decision.startswith('AUTO_') else 'OPERATOR', wall, latency,
                    int(bool(rep.get('support'))), rep.get('support_reason'), mid, cid))

    # ------------------------------------------------------------ 그 밖의 입력
    def add_event(self, robot, kind, text, sim=None, wall=None):
        self._exec('INSERT INTO events (mission_id, wall, sim, robot, kind, text) VALUES (?, ?, ?, ?, ?, ?)',
                   (self.mission_id, wall or wall_text(), _num(sim), robot, kind, text))

    def add_operator_action(self, action, target='', message='', sim=None, wall=None, success=True):
        """mission_fsm 을 거치지 않는 관제 조작 (예: 웹의 목표 지정 /robot1/goal_pose)."""
        self.handle({'type': 'OPERATOR', 'sim': sim, 'action': action, 'target': target,
                     'success': success, 'message': message}, wall)

    def add_track(self, robot, x, y, yaw, speed, sim=None, wall=None):
        if self.mission_id is None:
            return False
        self._exec('INSERT INTO robot_tracks (mission_id, robot, wall, sim, x, y, yaw, speed) '
                   'VALUES (?, ?, ?, ?, ?, ?, ?, ?)',
                   (self.mission_id, robot, wall or wall_text(), _num(sim), x, y, yaw, speed))
        return True

    def set_snapshot(self, candidate_id, path):
        """후보 영상 파일 경로. 이미 경로가 있으면 그대로 둔다 (같은 후보가 1초마다 다시 온다)."""
        if self.mission_id is None:
            return False
        cur = self.conn.execute('SELECT snapshot_path FROM candidates WHERE mission_id = ? AND candidate_id = ?',
                                (self.mission_id, int(candidate_id))).fetchone()
        if cur is None or cur['snapshot_path']:
            return False
        self._exec('UPDATE candidates SET snapshot_path = ? WHERE mission_id = ? AND candidate_id = ?',
                   (path, self.mission_id, int(candidate_id)))
        return True

    # ------------------------------------------------------------ 조회
    def distance_travelled(self, mission_id, robot):
        """robot_tracks 로 잰 이동 거리 [m] (1 초 간격 점을 잇는 길이)."""
        rows = self.conn.execute('SELECT x, y FROM robot_tracks WHERE mission_id = ? AND robot = ? ORDER BY rowid',
                                 (mission_id, robot)).fetchall()
        return sum(math.hypot(b['x'] - a['x'], b['y'] - a['y']) for a, b in zip(rows, rows[1:]))


def _str(v):
    return None if v is None else str(v)
