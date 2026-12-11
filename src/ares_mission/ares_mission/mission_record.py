"""1·11. 임무 ID 생성과 결과 저장 (ROS 없음)."""

import json
import os
from datetime import datetime

DEFAULT_LOG_DIR = os.path.join('~', 'ares_logs')


def make_mission_id(when=None):
    """예: ares_20261211_143000"""
    when = when or datetime.now()
    return when.strftime('ares_%Y%m%d_%H%M%S')


def save_record(record, directory=DEFAULT_LOG_DIR):
    """결과를 <directory>/mission_<임무ID>.json 으로 저장하고 경로를 돌려준다. 같은 이름이 있으면 덮어쓴다."""
    directory = os.path.expanduser(directory)
    os.makedirs(directory, exist_ok=True)
    path = os.path.join(directory, f"mission_{record['mission_id']}.json")
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(record, f, ensure_ascii=False, indent=2)
    os.replace(tmp, path)   # 쓰다 끊겨도 반쪽 파일이 남지 않게
    return path
