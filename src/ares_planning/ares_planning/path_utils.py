"""경로 다듬기 · 일정 간격 다시 찍기 (ROS 없이 테스트 가능한 순수 파이썬).

A* 결과는 칸 중심을 잇는 지그재그라서
  1) simplify: 장애물을 지나지 않는 한 중간 점을 건너뛰어 직선으로 만들고
  2) resample: ares_control 이 기대하는 0.1 m 간격 점으로 다시 찍는다.
"""
import math


def path_length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def simplify(points, grid):
    """line-of-sight 단순화: points[i] 에서 장애물 없이 직선으로 갈 수 있는 가장 먼 점으로 건너뛴다.

    grid: GridMap (segment_free 로 부풀린 장애물까지 검사). 첫 점과 마지막 점은 항상 남는다.
    """
    pts = [tuple(p) for p in points]
    if len(pts) <= 2:
        return pts
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not grid.segment_free(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def resample(points, step=0.1):
    """경로를 따라가며 바로 앞 점과의 직선 거리가 step 인 점을 차례로 찍는다.

    꺾이는 곳에서도 이웃 점 사이 거리가 정확히 step 이다 (마지막 한 칸만 step 이하).
    첫 점과 마지막 점은 원래 점 그대로.
    """
    if step <= 0:
        raise ValueError("step 은 양수여야 합니다")
    pts = [(float(x), float(y)) for x, y in points]
    # 같은 점이 이어지면 하나로
    dedup = [pts[0]] if pts else []
    for p in pts[1:]:
        if math.hypot(p[0] - dedup[-1][0], p[1] - dedup[-1][1]) > 1e-9:
            dedup.append(p)
    if len(dedup) < 2:
        return dedup
    out = [dedup[0]]
    cur = dedup[0]
    seg = 0                       # 지금 점이 있는 구간 [seg, seg+1]
    t0 = 0.0                      # 그 구간에서의 위치 (0~1)
    s2 = step * step
    while True:
        found = False
        while seg < len(dedup) - 1:
            ax, ay = dedup[seg]
            bx, by = dedup[seg + 1]
            if (bx - cur[0]) ** 2 + (by - cur[1]) ** 2 < s2:
                seg += 1          # 이 구간 끝도 원 안: 다음 구간으로
                t0 = 0.0
                continue
            # |A + t(B-A) - cur| = step 의 큰 근 (원 안 → 밖으로 나가는 점)
            dx, dy = bx - ax, by - ay
            fx, fy = ax - cur[0], ay - cur[1]
            a = dx * dx + dy * dy
            b = 2.0 * (fx * dx + fy * dy)
            c = fx * fx + fy * fy - s2
            disc = max(0.0, b * b - 4.0 * a * c)
            t = (-b + math.sqrt(disc)) / (2.0 * a)
            t = min(1.0, max(t0, t))
            cur = (ax + dx * t, ay + dy * t)
            t0 = t
            out.append(cur)
            found = True
            break
        if not found:
            break
    end = dedup[-1]
    if math.hypot(end[0] - out[-1][0], end[1] - out[-1][1]) > 1e-9:
        out.append(end)
    return out


def remaining_length(points, x, y):
    """로봇 (x, y) 에서 경로 끝까지 남은 길이: 가장 가까운 구간에 투영한 점부터 끝까지."""
    if not points:
        return 0.0
    if len(points) == 1:
        return math.hypot(points[0][0] - x, points[0][1] - y)
    best = None
    for k in range(len(points) - 1):
        ax, ay = points[k]
        bx, by = points[k + 1]
        dx, dy = bx - ax, by - ay
        a = dx * dx + dy * dy
        t = 0.0 if a < 1e-12 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / a))
        px, py = ax + dx * t, ay + dy * t
        d = math.hypot(px - x, py - y)
        if best is None or d < best[0]:
            best = (d, k, (px, py))
    _, k, (px, py) = best
    return math.hypot(points[k + 1][0] - px, points[k + 1][1] - py) + path_length(points[k + 1:])
