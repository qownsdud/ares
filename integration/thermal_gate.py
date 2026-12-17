"""YOLO 사람 후보를 열화상 온도로 거른다 (ROS 없이 쓰는 계산만).

열화상은 팀의 합성 열화상 (rl_locomotion/thermal_bridge/go2_thermal_ros.py → isaacsim/scripts/go2_thermal_ros.py, run.py --thermal-source) 의
/robot1/camera/thermal/temperature (32FC1, 도, RGB 와 같은 시각 · 같은 화소) 를 쓴다.
그 온도 순서: 사람 29.9 ~ 34 < 불꽃과 먼 배경 40 < 불꽃 주변 표면 40 ~ 140 < 불꽃 180 ~ 1000 (docs/열화상_통합실행.md)

판정: YOLO 박스 안쪽 (가장자리 20 % 뺌) 화소 중 사람 온도 [t_min, t_max] 인 화소의 비율이 min_ratio 이상이면 사람.
배경 (40 도) · 불꽃 주변 (40 도 넘음) 은 범위 밖이라, 화재 현장 배경이 뜨거워도 사람 몸만 센다.
"""
import numpy as np

T_MIN, T_MAX, MIN_RATIO = 29.0, 36.0, 0.10


def box_person_ratio(temp, box, image_w, image_h, t_min=T_MIN, t_max=T_MAX, margin=0.2):
    """RGB 화소 좌표 박스 (x0, y0, x1, y1) → 안쪽 화소 중 사람 온도 비율과 그 화소들의 중앙 온도. 박스가 화면 밖이면 (None, None)"""
    th, tw = temp.shape
    x0, y0, x1, y1 = box
    sx, sy = tw / float(image_w), th / float(image_h)
    bw, bh = x1 - x0, y1 - y0
    a0, a1 = int(max(0, (x0 + margin * bw) * sx)), int(min(tw, (x1 - margin * bw) * sx))
    b0, b1 = int(max(0, (y0 + margin * bh) * sy)), int(min(th, (y1 - margin * bh) * sy))
    if a1 <= a0 or b1 <= b0:
        return None, None
    patch = temp[b0:b1, a0:a1]
    body = np.isfinite(patch) & (patch >= t_min) & (patch <= t_max)
    return float(body.mean()), (float(np.median(patch[body])) if body.any() else None)


def is_person(ratio, min_ratio=MIN_RATIO):
    return ratio is not None and ratio >= min_ratio


def nearest(frames, t, tol=0.2):
    """[(시각, 영상)] 중 t 에 가장 가까운 것 (tol 초 안), 없으면 None"""
    best = min(frames, key=lambda f: abs(f[0] - t), default=None)
    return best[1] if best is not None and abs(best[0] - t) <= tol else None
