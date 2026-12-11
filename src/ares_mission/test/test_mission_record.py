import json
import os
import sys
from datetime import datetime

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from ares_mission.mission_record import make_mission_id, save_record  # noqa: E402


def test_mission_id_format():
    assert make_mission_id(datetime(2026, 12, 11, 14, 30, 0)) == 'ares_20261211_143000'


def test_save_record_writes_utf8_json(tmp_path):
    rec = {'mission_id': 'ares_x', 'end_reason': 'TIMEOUT', 'note': '요구조자'}
    path = save_record(rec, str(tmp_path))
    assert os.path.basename(path) == 'mission_ares_x.json'
    with open(path, encoding='utf-8') as f:
        assert json.load(f) == rec
    assert not os.path.exists(path + '.tmp')
