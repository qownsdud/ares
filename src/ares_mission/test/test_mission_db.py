import json
import os
import stat

import pytest

from ares_mission.mission_db import MissionDB, make_private_dir, wall_text, write_private


@pytest.fixture
def db():
    d = MissionDB(':memory:')
    yield d
    d.close()


def start(db, mid='ares_1', sim=100.0):
    db.handle({'type': 'MISSION_START', 'mission_id': mid, 'sim': sim, 'time_limit_s': 600.0,
               'explore_order': ['동관', '서관'], 'estimated_tour_m': 292.4}, wall='2026-12-14 17:00:00.000')


def test_mission_start_and_end(db):
    start(db)
    assert db.mission_id == 'ares_1'
    record = {'mission_id': 'ares_1', 'elapsed_s': 300.5, 'end_reason': 'COMPLETED', 'final_state': 'DONE',
              'waypoints_total': 2, 'waypoints_done': 2, 'victims': []}
    db.handle({'type': 'MISSION_END', 'mission_id': 'ares_1', 'sim': 400.5, 'record': record},
              wall='2026-12-14 17:05:00.500')
    assert db.mission_id is None
    m = db.conn.execute('SELECT * FROM missions').fetchone()
    assert m['started_wall'] == '2026-12-14 17:00:00.000' and m['ended_wall'] == '2026-12-14 17:05:00.500'
    assert m['end_reason'] == 'COMPLETED' and m['waypoints_done'] == 2 and m['elapsed_s'] == 300.5
    assert json.loads(m['explore_order']) == ['동관', '서관'] and m['estimated_tour_m'] == 292.4
    assert json.loads(m['summary'])['final_state'] == 'DONE'


def test_operator_actions_belong_to_current_mission(db):
    db.handle({'type': 'OPERATOR', 'sim': 1.0, 'action': 'START', 'success': False, 'message': '지도 없음'})
    start(db)
    db.handle({'type': 'OPERATOR', 'sim': 101.0, 'action': 'CONFIRM', 'target': 3, 'decision': 'SUPPORT',
               'success': True, 'message': 'ok'})
    rows = db.conn.execute('SELECT * FROM operator_actions ORDER BY id').fetchall()
    assert [r['mission_id'] for r in rows] == [None, 'ares_1']      # 임무 전 거절된 출동도 남는다
    assert rows[0]['success'] == 0 and rows[1]['target'] == '3' and rows[1]['decision'] == 'SUPPORT'


def test_candidate_report_and_result(db):
    start(db)
    db.handle({'type': 'CANDIDATE', 'sim': 120.0, 'id': 7, 'x': 1.0, 'y': 2.0, 'confidence': 0.8,
               'source': 'fake', 'path_distance': 12.5})
    db.handle({'type': 'CANDIDATE', 'sim': 121.0, 'id': 7, 'x': 9.0, 'y': 9.0})     # 같은 후보 다시: 무시
    db.handle({'type': 'REPORT', 'report': {'id': 7, 'decision': 'AUTO_SUPPORT', 'support': True,
                                            'support_reason': '15초 판단 없음', 'found_at': 120.0,
                                            'decided_at': 135.0}})
    db.handle({'type': 'MISSION_END', 'sim': 300.0, 'record': {
        'mission_id': 'ares_1', 'end_reason': 'COMPLETED',
        'victims': [{'id': 7, 'x': 1.0, 'y': 2.0, 'result': 'DELIVERED', 'confirm': 'AUTO_SUPPORT'}]}})
    c = db.conn.execute('SELECT * FROM candidates').fetchone()
    assert (c['x'], c['y'], c['source']) == (1.0, 2.0, 'fake')
    assert c['decision'] == 'AUTO_SUPPORT' and c['decided_by'] == 'AUTO' and c['decide_latency_s'] == 15.0
    assert c['support'] == 1 and c['result'] == 'DELIVERED'


def test_operator_decision_is_marked_operator(db):
    start(db)
    db.handle({'type': 'CANDIDATE', 'sim': 10.0, 'id': 1})
    db.handle({'type': 'REPORT', 'report': {'id': 1, 'decision': 'CANCELLED', 'support': False,
                                            'found_at': 10.0, 'decided_at': 13.5}})
    c = db.conn.execute('SELECT decided_by, decide_latency_s FROM candidates').fetchone()
    assert c['decided_by'] == 'OPERATOR' and c['decide_latency_s'] == 3.5


def test_events_tracks_and_distance(db):
    db.add_event('', 'info', '임무 전 로그')
    assert db.add_track('robot1', 0, 0, 0, 0) is False            # 임무 중이 아니면 위치는 안 쓴다
    start(db)
    db.add_event('robot1', 'state', '탐색 1/8', sim=101.0)
    for x, y in [(0, 0), (3, 0), (3, 4)]:
        assert db.add_track('robot1', x, y, 0.0, 0.5)
    ev = db.conn.execute('SELECT mission_id, robot FROM events ORDER BY id').fetchall()
    assert [(e['mission_id'], e['robot']) for e in ev] == [(None, ''), ('ares_1', 'robot1')]
    assert db.distance_travelled('ares_1', 'robot1') == pytest.approx(7.0)


def test_snapshot_saved_once(db):
    start(db)
    assert db.set_snapshot(5, '/x/a.jpg') is False                # 아직 모르는 후보
    db.handle({'type': 'CANDIDATE', 'id': 5})
    assert db.set_snapshot(5, '/x/a.jpg') is True
    assert db.set_snapshot(5, '/x/b.jpg') is False
    assert db.conn.execute('SELECT snapshot_path FROM candidates').fetchone()[0] == '/x/a.jpg'


def test_unknown_type_ignored(db):
    assert db.handle({'type': 'NOPE'}) is False


def test_file_db_survives_reopen(tmp_path):
    path = str(tmp_path / 'sub' / 'ares.db')
    d = MissionDB(path)
    start(d)
    d.close()
    d2 = MissionDB(path)
    assert d2.conn.execute('SELECT COUNT(*) FROM missions').fetchone()[0] == 1
    d2.close()


def test_wall_text_format():
    assert len(wall_text()) == len('2026-12-14 17:09:11.615')


def test_start_action_is_attached_to_new_mission(db):
    db.handle({'type': 'OPERATOR', 'action': 'START', 'success': False, 'message': '지도 없음'})
    db.handle({'type': 'OPERATOR', 'action': 'START', 'success': True, 'message': '접수'})
    start(db)
    rows = db.conn.execute('SELECT mission_id, success FROM operator_actions ORDER BY id').fetchall()
    assert [(r['mission_id'], r['success']) for r in rows] == [(None, 0), ('ares_1', 1)]   # 거절된 출동은 그대로


def mode(path):
    return stat.S_IMODE(os.stat(path).st_mode)


def test_db_folder_and_file_are_private(tmp_path):
    folder = tmp_path / 'logs'
    folder.mkdir(mode=0o775)
    path = folder / 'ares.db'
    path.touch(mode=0o644)                     # 예전에 열린 권한으로 만들어진 DB 도 잠근다
    os.chmod(path, 0o644)
    MissionDB(str(path)).close()
    assert mode(folder) == 0o700
    assert mode(path) == 0o600


def test_snapshot_file_is_private(tmp_path):
    folder = tmp_path / 'ares_1'
    make_private_dir(str(folder))
    pic = folder / 'cand_1.jpg'
    write_private(str(pic), b'jpeg')
    assert mode(folder) == 0o700
    assert mode(pic) == 0o600
    assert pic.read_bytes() == b'jpeg'
