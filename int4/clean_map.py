"""지도에서 외톨이 벽 점 (붙어 있는 칸이 5 개 미만) 을 빈칸으로. 걸을 때 라이다가 낮은 잔해를 스친 점이 하나씩 남는데, 점마다 0.28 m 씩 부풀려져 넓은 통로가 막힌다.
움직일 때는 실시간 센서 (DWA, Nav2 장애물 층) 가 실제 물체를 따로 피한다."""
import array, cv2, numpy as np


def clean(m, small=5):
    a = np.array(m.data, np.int8).reshape(m.info.height, m.info.width); _n, L, S, _c = cv2.connectedComponentsWithStats((a >= 90).astype(np.uint8), connectivity=8); tiny = S[:, 4] < small; tiny[0] = False
    a[tiny[L]] = 0; m.data = array.array("b", a.tobytes()); return m
