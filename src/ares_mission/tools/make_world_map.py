"""시험용 '실제 세계' 지도 만들기: test_hospital 에 지도에는 없는 잔해를 더한다.

경로 계획기는 /map(test_hospital)만 알고, 가짜 LiDAR(fake_lidar)는 이 지도를 '실제 세계'로 본다.
그래서 로봇이 가 봐야 잔해를 알게 되는 상황(README 의 슬래브·I빔 문제)을 노트북에서 재현할 수 있다.

    python3 src/ares_mission/tools/make_world_map.py
    → src/ares_mission/maps/test_hospital_world.{yaml,pgm}
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', '..')
sys.path.insert(0, os.path.join(SRC, 'ares_planning'))
from ares_planning.grid_map import OCCUPIED, GridMap  # noqa: E402

BASE = os.path.join(SRC, 'ares_planning', 'maps', 'test_hospital.yaml')
OUT = os.path.join(HERE, '..', 'maps', 'test_hospital_world.yaml')

# (이름, x0, y0, x1, y1) [m] — 지도에 없는 잔해
DEBRIS = [
    ('복도 잔해 (아래쪽 절반 막음)', -5.5, -1.25, -4.5, 0.0),
    ('병실 B 가운데 무너진 슬래브', -1.0, 3.0, 1.0, 4.0),
    ('대기실 문 안쪽 잔해', 9.0, 2.6, 11.0, 3.2),
]


def main():
    g = GridMap.load(BASE)
    for _name, x0, y0, x1, y1 in DEBRIS:
        r0, c0 = g.world_to_cell(x0, y0)
        r1, c1 = g.world_to_cell(x1, y1)
        g.cells[min(r0, r1):max(r0, r1) + 1, min(c0, c1):max(c0, c1) + 1] = OCCUPIED
    g.save(OUT)
    print(f'저장: {os.path.abspath(OUT)}')
    for d in DEBRIS:
        print(f'  {d[0]}: x {d[1]}~{d[3]}, y {d[2]}~{d[4]}')


if __name__ == '__main__':
    main()
