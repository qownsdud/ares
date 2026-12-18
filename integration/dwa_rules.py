"""DWA 컨트롤러 (isaac_sim/scripts/go2_local_controller.py) 의 판단 규칙 중 ROS 없이 시험할 것."""
import math

import numpy as np


def turn_stop(best_theta, obs_xy, deg=60.0, front=0.45, half=0.25):
    """--dwa-turn-stop (E44): 고른 방향이 deg 넘게 틀어지고 몸 앞 front [m] 안 (옆으로 half 안) 에 장애물 점이 있으면 True = 전진 0, 회전만.
    큰 회전 중에도 앞으로 걸어 머리 (몸 중심에서 0.34 m 앞) 가 앞의 선반에 쓸려 들어가던 것 (E43) 을 막는다.
    obs_xy: (N, 2) 몸 기준 x (앞), y (왼쪽) — 라이다 · 깊이 · 깊이 기억 · step_cells 를 합친 것."""
    if abs(float(best_theta)) <= math.radians(deg):
        return False
    p = np.asarray(obs_xy, np.float32).reshape(-1, 2)
    if p.shape[0] == 0:
        return False
    return bool(np.any((p[:, 0] > 0.0) & (p[:, 0] < front) & (np.abs(p[:, 1]) < half)))
